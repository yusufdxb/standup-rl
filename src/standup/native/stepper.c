/* Batched MuJoCo stepper with the servo law of backend_cpu.py / backend_gpu.py.
 *
 * World state and per-world physical parameters live in flat arrays owned by Python; each OpenMP thread has one
 * mjModel and one mjData that are loaded with a world, stepped DECIM times and read back. The arithmetic follows
 * CpuBackend.control_step line by line, so results are bit-identical to it (tests/test_native_backend.py).
 * The backlash dead-time model is the one in backend_gpu.py servo_kernel (off when beta = 0). */
#include <math.h>
#include <string.h>
#ifdef _OPENMP
#include <omp.h>
#else /* compiler without OpenMP (Apple clang): one thread */
static int omp_get_thread_num(void) { return 0; }
#endif
#include <mujoco/mujoco.h>

#define NQ 9
#define NV 8
#define NP 43 /* mass 3, ipos 9, inertia 9, iquat 12, subtreemass 3, damping 2, armature 2, friction 2, floor 1 */

static double clip(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void load_params(mjModel* m, const double* p, int floor_geom) {
  memcpy(m->body_mass + 1, p, 3 * sizeof(double));
  memcpy(m->body_ipos + 3, p + 3, 9 * sizeof(double));
  memcpy(m->body_inertia + 3, p + 12, 9 * sizeof(double));
  memcpy(m->body_iquat + 4, p + 21, 12 * sizeof(double));
  memcpy(m->body_subtreemass + 1, p + 33, 3 * sizeof(double));
  memcpy(m->dof_damping + 6, p + 36, 2 * sizeof(double));
  memcpy(m->dof_armature + 6, p + 38, 2 * sizeof(double));
  memcpy(m->dof_frictionloss + 6, p + 40, 2 * sizeof(double));
  m->geom_friction[3 * floor_geom] = p[42];
}

void su_control_step(int n, int decim, int nthread, mjModel** models, mjData** datas, const int* gcls, int floor_geom,
                     int nsens, double* qpos, double* qvel, double* warm, double* sens, const double* params,
                     const double* cmd /* n,3,2 */, const int* lat, const double* servo /* n,2,4 */,
                     const double* xf /* n,6 */, const double* beta /* n,2 */, double* mside, double* tau2, double* sat,
                     double* flags, double* mind) {
#pragma omp parallel for schedule(static) num_threads(nthread)
  for (int i = 0; i < n; i++) {
    int th = omp_get_thread_num();
    mjModel* m = models[th];
    mjData* d = datas[th];
    load_params(m, params + (size_t)NP * i, floor_geom);
    mj_resetData(m, d);
    memcpy(d->qpos, qpos + (size_t)NQ * i, NQ * sizeof(double));
    memcpy(d->qvel, qvel + (size_t)NV * i, NV * sizeof(double));
    memcpy(d->qacc_warmstart, warm + (size_t)NV * i, NV * sizeof(double));
    memcpy(d->xfrc_applied + 6, xf + 6 * i, 6 * sizeof(double));
    const double *c = cmd + 6 * i, *sv = servo + 8 * i;
    double *t2 = tau2 + 2 * i, *sa = sat + 2 * i, *fl = flags + 4 * i;
    t2[0] = t2[1] = sa[0] = sa[1] = 0;
    fl[0] = fl[1] = fl[2] = fl[3] = 0;
    mind[i] = 1.0;
    for (int s = 0; s < decim; s++) {
      int k = s >= lat[i] ? 0 : (s + decim >= lat[i] ? 1 : 2);
      for (int j = 0; j < 2; j++) {
        double tp = sv[4 * j], b = sv[4 * j + 1], kp = sv[4 * j + 2], db = sv[4 * j + 3];
        double v = d->qvel[6 + j], e = c[2 * k + j] - d->qpos[7 + j];
        e = fabs(e) <= db ? 0.0 : e - (e > 0 ? 1.0 : -1.0) * db;
        double duty = clip(kp * e, -1.0, 1.0);
        double tau = clip(tp * duty - b * v, -tp, tp), applied = tau;
        double be = beta[2 * i + j];
        if (be > 0) {
          double dirn = tau > 0 ? 1.0 : (tau < 0 ? -1.0 : 0.0), *ms = mside + 2 * i + j;
          if (dirn != 0 && *ms * dirn >= be - 1e-7) {
            *ms = dirn * be;
          } else {
            applied = 0.0;
            if (dirn != 0) *ms = clip(*ms + dirn * fmax(fabs(tau) / tp, 0.05) * (tp / b) * m->opt.timestep, -be, be);
          }
        }
        d->ctrl[j] = applied + b * v;
        t2[j] += tau * tau;
        sa[j] += fabs(tau) >= 0.999 * tp;
      }
      mj_step(m, d);
      for (int q = 0; q < d->ncon; q++) {
        const mjContact* con = d->contact + q;
        if (con->dist > 0) continue;
        int a = gcls[con->geom[0]], bb = gcls[con->geom[1]];
        if (a < 0 || bb < 0) continue;
        if (a == 0 || bb == 0) {
          fl[a + bb - 1] = 1.0;
        } else {
          fl[3] = 1.0;
          if (con->dist < mind[i]) mind[i] = con->dist;
        }
      }
    }
    for (int j = 0; j < 2; j++) { t2[j] /= decim; sa[j] /= decim; }
    memcpy(qpos + (size_t)NQ * i, d->qpos, NQ * sizeof(double));
    memcpy(qvel + (size_t)NV * i, d->qvel, NV * sizeof(double));
    memcpy(warm + (size_t)NV * i, d->qacc_warmstart, NV * sizeof(double));
    memcpy(sens + (size_t)nsens * i, d->sensordata, nsens * sizeof(double));
  }
}

/* Height of the lowest collision geometry above the floor plane for worlds idx[0..k). */
void su_lowest_z(int k, const int* idx, int nthread, mjModel** models, mjData** datas, const int* gcls, int floor_geom,
                 const double* qpos, double* out) {
#pragma omp parallel for schedule(static) num_threads(nthread)
  for (int a = 0; a < k; a++) {
    int th = omp_get_thread_num();
    mjModel* m = models[th];
    mjData* d = datas[th];
    memcpy(d->qpos, qpos + (size_t)NQ * idx[a], NQ * sizeof(double));
    mj_kinematics(m, d);
    double best = 1e9, fromto[6];
    for (int g = 0; g < m->ngeom; g++) {
      if (gcls[g] <= 0) continue;
      double z = mj_geomDistance(m, d, g, floor_geom, 1.0, fromto) + d->geom_xpos[3 * floor_geom + 2];
      if (z < best) best = z;
    }
    out[a] = best;
  }
}
