// Real-time control task. It is the only owner of the safety supervisor, the
// active policy and the servo outputs; other tasks talk to it through a
// command queue. It runs at the highest application priority and does not
// depend on Wi-Fi.
#include <algorithm>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include <LittleFS.h>

#include "app.h"

uint32_t micros32() { return (uint32_t)esp_timer_get_time(); }

namespace {

struct Req {
  Cmd cmd;
  int i;
  float f;
  void* ptr;
  void** out_ptr;
  CmdResult* res;
  TaskHandle_t caller;
};

QueueHandle_t cmdq;
TaskHandle_t h_task;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
Telemetry tele;  // guarded by mux
sc::Readiness ready_snapshot;  // guarded by mux
volatile bool estop_req = false;
volatile bool busy_flag = false;
volatile uint32_t last_hb_ms = 0;
// Heartbeat age at now_ms. A heartbeat can land after this tick sampled now_ms (the task blocks on the
// I2C read and the network task runs), making last_hb_ms newer than now_ms: that is age 0, not a
// wrapped ~4.29e9 ms (the cause of the spurious COMM disarms seen in CALIB, 2026-12-10).
static inline uint32_t hb_age_ms(uint32_t now_ms) {
  const int32_t d = (int32_t)(now_ms - last_hb_ms);
  return d > 0 ? (uint32_t)d : 0u;
}
uint32_t boot_faults = 0;

ImuDriver* imu = nullptr;
ServoDriver* servo = nullptr;
sc::Policy* policy = nullptr;
bool policy_selftest_ok = false;
float policy_selftest_err = 0;
int policy_selftest_n = 0;
sc::Safety safety;
sc::ImuHealth health;
sc::Attitude att;
sc::LoopStats stats;
sc::JointLimit lim[2];
float q_cmd[2] = {0, 0};
float a_prev[2] = {0, 0};
sc::ObsHistory hist;
bool hist_reset_pending = false;
float jog_us[2] = {0, 0}, jog_goal[2] = {0, 0};
float infer_max = 0, infer_last = 0;
sc::LatencyStats infer_stats;
sc::OutputStage out_stage;
sc::SlewMonitor slew;
sc::SelfRight selfright;
sc::JointLimit shadow_lim[2];   // limits used in SHADOW (calibrated, or nominal if uncalibrated)
sc::ServoCal shadow_cal[2];
bool shadow_nominal = false;
char pol_id[9] = "", pol_name[25] = "";
sc::ImuReplay replay;          // owned by the control task (installed via Cmd::SET_REPLAY)
float* replay_data = nullptr;  // RAM copy of /sim/replay.f32
const sc::ImuCal kIdentityCal; // replay samples are already chassis frame
float period_avg_us = 0;
uint32_t prev_t0 = 0;
bool sim_mode = false;

// IMU calibration accumulator
int cal_n = 0, cal_target = 0;
double cal_g[3], cal_a[3], cal_g2[3];

// RAM recording
#pragma pack(push, 1)
struct LogRec {
  uint32_t t_us;
  uint8_t state, flags;  // flags: 1 obs_valid, 2 imu_healthy, 4 sim
  uint16_t exec_us, infer_us;
  uint16_t faults;
  float acc[3], gyro[3], roll, pitch, act[2], q_cmd[2];
  int32_t replay_idx;  // IMU replay sample index, -1 if none
};
#pragma pack(pop)
static_assert(sizeof(LogRec) == 64, "log record size");
LogRec* rec_buf = nullptr;
volatile uint32_t rec_n = 0, rec_cap = 0;
volatile bool rec_on = false;

bool servos_calibrated() {
  for (int i = 0; i < 2; ++i) {
    const auto& l = g_cfg.limit[i];
    if (!g_cfg.servo_calibrated[i] || !(fabsf(g_cfg.servo[i].us_per_rad) > 1) || !(l.max_rad > l.min_rad) ||
        !(l.max_rate > 0))
      return false;
  }
  return true;
}

sc::Readiness readiness() {
  sc::Readiness r;
  r.servo_physical = servo && servo->physical();
  r.imu_physical = imu && imu->physical();
  r.imu_healthy = imu && health.healthy();
  r.imu_calibrated = g_cfg.imu_calibrated && (!imu || !strcmp(g_cfg.imu_cal_source, imu->name()));
  r.servos_calibrated = servos_calibrated();
  r.gpio_configured = g_cfg.servo_pin[0] >= 0 && g_cfg.servo_pin[1] >= 0;
  r.hw_checklist_ack = g_cfg.hw_checklist_ack;
  r.policy_loaded = policy != nullptr;
  r.policy_selftest_ok = policy && policy_selftest_ok;
  r.policy_validated = policy && g_policy_validated;
  r.busy = busy_flag;
  return r;
}

void load_limits() {
  for (int i = 0; i < 2; ++i) lim[i] = g_cfg.limit[i];
}

void outputs_off() {
  out_stage.release();
  if (servo) servo->disable();
}

// Every servo pulse goes through sc::OutputStage, which refuses writes in
// SHADOW (and while DISARMED unless a fault HOLD is active) and checks each
// pulse against its bounds. This sink is the only caller of write_us().
struct ServoSink : sc::PwmSink {
  void write_us(int i, float us) override {
    if (servo) servo->write_us(i, us);
  }
} servo_sink;

// Latch faults and apply the configured fault response (limp or hold).
void latch(uint32_t f) {
  safety.fault(f);
  if (!out_stage.on_fault(f, servo && servo->enabled())) outputs_off();
}

void go_disarmed() {
  outputs_off();
  safety.disarm();
}

void apply_runtime_config() {
  out_stage.response = strcmp(g_cfg.fault_response, "hold") ? sc::FaultResponse::LIMP : sc::FaultResponse::HOLD;
}

// Shadow uses the calibrated limits and pulse map when available; otherwise
// nominal values (contract travel +-kCmdLimit, no extra rate limit, 1500 us
// neutral, 1000..2000 us over +-90 deg). Nothing is driven in either case.
void prepare_shadow() {
  shadow_nominal = false;
  const float dt = 1.0f / g_cfg.control_hz;
  for (int i = 0; i < 2; ++i) {
    const auto& l = g_cfg.limit[i];
    bool cal_ok = g_cfg.servo_calibrated[i] && fabsf(g_cfg.servo[i].us_per_rad) > 1 && l.max_rad > l.min_rad && l.max_rate > 0;
    if (cal_ok) {
      shadow_lim[i] = l;
      shadow_cal[i] = g_cfg.servo[i];
    } else {
      shadow_nominal = true;
      shadow_lim[i] = sc::nominal_limit(dt);
      shadow_cal[i] = sc::nominal_servo_cal();
    }
    q_cmd[i] = constrain(g_cfg.hold_pose[i], shadow_lim[i].min_rad, shadow_lim[i].max_rad);
  }
}

void handle(Req& r) {
  CmdResult& out = *r.res;
  out.ok = true;
  out.msg[0] = 0;
  sc::Readiness rd = readiness();
  switch (r.cmd) {
    case Cmd::ARM:
      if (!servo) { out.ok = false; snprintf(out.msg, sizeof out.msg, "no servo backend"); break; }
      out.ok = safety.arm(rd, out.msg, sizeof out.msg);
      if (out.ok) {
        // Start from the hold pose (no position feedback exists to start elsewhere).
        for (int i = 0; i < 2; ++i) q_cmd[i] = constrain(g_cfg.hold_pose[i], lim[i].min_rad, lim[i].max_rad);
        a_prev[0] = a_prev[1] = 0;
        last_hb_ms = millis();
        slew.reset();
        out_stage.reset_written();
        servo->enable();
      }
      break;
    case Cmd::ARM_CALIB:
      if (!servo) { out.ok = false; snprintf(out.msg, sizeof out.msg, "no servo backend"); break; }
      out.ok = safety.arm_calib(rd, out.msg, sizeof out.msg);
      if (out.ok) {
        for (int i = 0; i < 2; ++i) jog_us[i] = jog_goal[i] = g_cfg.servo[i].neutral_us;
        last_hb_ms = millis();
        out_stage.reset_written();
        servo->enable();
      }
      break;
    case Cmd::START:
      out.ok = safety.start(rd, out.msg, sizeof out.msg);
      if (out.ok) {  // episode start
        a_prev[0] = a_prev[1] = 0;
        infer_max = 0;
        infer_stats.reset();
        hist_reset_pending = true;
        selfright.start(g_cfg.selfright);
        if (imu && !imu->physical()) replay.begin();  // no-op without a loaded replay
      }
      break;
    case Cmd::START_SHADOW:
      out.ok = safety.start_shadow(rd, out.msg, sizeof out.msg);
      if (out.ok) {
        outputs_off();  // pins stay high-impedance for the whole shadow session
        prepare_shadow();
        a_prev[0] = a_prev[1] = 0;
        infer_max = 0;
        infer_stats.reset();
        hist_reset_pending = true;
        slew.reset();
        if (imu && !imu->physical()) replay.begin();  // sample 0 is read on this same tick
        snprintf(out.msg, sizeof out.msg, "shadow inference (%s limits, outputs not driven)",
                 shadow_nominal ? "nominal" : "calibrated");
      }
      break;
    case Cmd::STOP: safety.stop(); break;
    case Cmd::DISARM: go_disarmed(); break;
    case Cmd::CLEAR_FAULTS: {
      if (out_stage.holding()) { out.ok = false; snprintf(out.msg, sizeof out.msg, "fault hold active: DISARM first"); break; }
      uint32_t active = 0;
      if (!imu || !health.healthy()) active |= sc::F_IMU;
      out.ok = safety.clear_faults(active);
      if (!out.ok) snprintf(out.msg, sizeof out.msg, "cause still active (IMU)");
      break;
    }
    case Cmd::JOG:
      if (safety.state() != sc::State::CALIB) { out.ok = false; snprintf(out.msg, sizeof out.msg, "not in CALIB"); break; }
      if (r.i < 0 || r.i > 1) { out.ok = false; snprintf(out.msg, sizeof out.msg, "bad servo index"); break; }
      jog_goal[r.i] = constrain(r.f, (float)g_cfg.calib_min_us, (float)g_cfg.calib_max_us);
      snprintf(out.msg, sizeof out.msg, "goal %.0f us", jog_goal[r.i]);
      break;
    case Cmd::SET_POLICY:
      if (safety.armed()) { out.ok = false; snprintf(out.msg, sizeof out.msg, "disarm first"); break; }
      if (r.out_ptr) *r.out_ptr = policy;
      policy = (sc::Policy*)r.ptr;
      policy_selftest_err = policy ? policy->selftest(&policy_selftest_n) : 0;
      policy_selftest_ok = policy && policy_selftest_n > 0 && policy_selftest_err < 1e-4f;
      pol_id[0] = pol_name[0] = 0;
      if (policy) {
        strlcpy(pol_id, policy->sha(), sizeof pol_id);
        memcpy(pol_name, policy->hdr().name, 24);
        pol_name[24] = 0;
      }
      snprintf(out.msg, sizeof out.msg, "selftest n=%d max_err=%.3g", policy_selftest_n, policy_selftest_err);
      break;
    case Cmd::APPLY_CONFIG:
      if (safety.armed()) { out.ok = false; snprintf(out.msg, sizeof out.msg, "disarm first"); break; }
      load_limits();
      apply_runtime_config();
      health.configure(g_cfg.imu_timeout_ms, g_cfg.imu_frozen_n);
      break;
    case Cmd::CALIB_IMU:
      if (safety.armed() || !imu) { out.ok = false; snprintf(out.msg, sizeof out.msg, "needs IMU and DISARMED"); break; }
      cal_n = 0;
      cal_target = r.i > 0 ? r.i : 200;
      memset(cal_g, 0, sizeof cal_g); memset(cal_a, 0, sizeof cal_a); memset(cal_g2, 0, sizeof cal_g2);
      break;
    case Cmd::SET_REPLAY:
      if (safety.armed() || out_stage.holding()) { out.ok = false; snprintf(out.msg, sizeof out.msg, "disarm first"); break; }
      if (r.ptr && (!imu || imu->physical())) { out.ok = false; snprintf(out.msg, sizeof out.msg, "replay needs imu_backend=mock"); break; }
      if (r.out_ptr) *r.out_ptr = (void*)replay_data;
      replay_data = (float*)r.ptr;
      replay.attach(replay_data, replay_data ? (uint32_t)r.i : 0);
      snprintf(out.msg, sizeof out.msg, "replay %u samples", (unsigned)replay.size());
      break;
    case Cmd::RESET_STATS:
      stats.reset(1000000u / g_cfg.control_hz);
      infer_max = 0;
      infer_stats.reset();
      break;
  }
  ready_snapshot = readiness();
}

void finish_imu_cal() {
  // Robot must be still and level (chassis Z up). Gyro bias = mean; accel
  // bias = mean minus [0,0,g] mapped back into the sensor frame.
  double var = 0;
  float gb[3], am[3];
  for (int i = 0; i < 3; ++i) {
    gb[i] = cal_g[i] / cal_n;
    am[i] = cal_a[i] / cal_n;
    var += cal_g2[i] / cal_n - (double)gb[i] * gb[i];
  }
  cal_target = 0;
  if (var > 1e-3) {  // (rad/s)^2: moving during calibration
    Serial.printf("[imu] calibration rejected: gyro variance %.2e (robot moving?)\n", var);
    return;
  }
  // gravity in body frame is +Z; sensor-frame gravity = M^T * [0,0,g]
  const int8_t* M = g_cfg.imu.axis_map;
  float gs[3];
  for (int k = 0; k < 3; ++k) gs[k] = M[3 * 2 + k] * sc::kGravity;
  for (int i = 0; i < 3; ++i) {
    g_cfg.imu.gyro_bias[i] = gb[i];
    g_cfg.imu.acc_bias[i] = am[i] - gs[i];
  }
  g_cfg.imu_calibrated = true;
  strlcpy(g_cfg.imu_cal_source, imu->name(), sizeof g_cfg.imu_cal_source);
  Serial.printf("[imu] calibrated (%s): gyro_bias %.4f %.4f %.4f rad/s\n", imu->name(), gb[0], gb[1], gb[2]);
}

void record(const Telemetry& t) {
  if (!rec_on || !rec_buf) return;
  // Ring buffer: a long (continuous) session keeps the most recent rec_cap records.
  LogRec& r = rec_buf[rec_n % rec_cap];
  r.t_us = micros32();
  r.state = (uint8_t)t.state;
  r.flags = (t.obs_valid ? 1 : 0) | (t.imu_healthy ? 2 : 0) | (t.sim ? 4 : 0);
  r.exec_us = (uint16_t)min<float>(t.exec_avg_us, 65535.f);
  r.infer_us = (uint16_t)min<float>(infer_last, 65535.f);
  r.faults = (uint16_t)t.faults;
  memcpy(r.acc, t.acc, 12);
  memcpy(r.gyro, t.gyro, 12);
  r.roll = t.roll;
  r.pitch = t.pitch;
  memcpy(r.act, t.act, 8);
  memcpy(r.q_cmd, t.q_cmd, 8);
  r.replay_idx = t.replay_idx;
  rec_n = rec_n + 1;
}

void task(void*) {
  esp_task_wdt_add(nullptr);
  uint32_t period_us = 1000000u / g_cfg.control_hz;
  stats.reset(period_us);
  TickType_t period_ticks = pdMS_TO_TICKS(1000 / g_cfg.control_hz);
  TickType_t wake = xTaskGetTickCount();
  float acc[3] = {0, 0, 0}, gyro[3] = {0, 0, 0}, frame[sc::kFrame], obs[sc::kObsDim], act[2] = {0, 0};
  bool obs_ok = false;
  uint32_t seq = 0;
  for (;;) {
    vTaskDelayUntil(&wake, period_ticks);
    const uint32_t t0 = micros32();
    stats.on_start(t0);
    if (prev_t0) period_avg_us = period_avg_us ? 0.98f * period_avg_us + 0.02f * (t0 - prev_t0) : (t0 - prev_t0);
    prev_t0 = t0;
    esp_task_wdt_reset();
    const uint32_t now_ms = millis();
    const float dt = period_us * 1e-6f;

    Req r;
    while (xQueueReceive(cmdq, &r, 0) == pdTRUE) {
      handle(r);
      if (r.caller) xTaskNotifyGive(r.caller);
    }
    if (estop_req) {
      estop_req = false;
      if (safety.armed() || out_stage.holding()) safety.fault(sc::F_ESTOP);
      outputs_off();  // e-stop is always limp
    }

    // Test hooks, mock IMU only: stall this task (watchdog test) or overrun (deadline test).
    if (imu && !imu->physical()) {
      MockFault mf = mock_imu_fault();
      if (mf == MockFault::HANG) for (;;) {}
      if (mf == MockFault::SLOW && safety.armed()) { uint32_t b = micros32(); while (micros32() - b < period_us + period_us / 5) {} }
    }

    // 1. Sense
    sc::ImuSample s{};
    bool got = imu && imu->read(s);
    if (!got) s.ok = false;
    // IMU replay replaces this tick's single mock read (injected mock faults take precedence).
    // Sample k is used on the k-th tick after SHADOW/RUNNING starts.
    int32_t replay_idx = -1;
    bool from_replay = false;
    if (replay.active() && imu && !imu->physical() && mock_imu_fault() == MockFault::NONE && replay.next(s)) {
      got = from_replay = true;
      replay_idx = replay.done() ? -1 : replay.index();
    }
    float acc_raw[3] = {NAN, NAN, NAN}, gyro_raw[3] = {NAN, NAN, NAN};
    if (imu && s.ok) { memcpy(acc_raw, s.acc, 12); memcpy(gyro_raw, s.gyro, 12); }
    bool imu_ok = imu && health.update(s, now_ms);
    if (imu && s.ok) {
      sc::imu_to_body(s, from_replay ? kIdentityCal : g_cfg.imu, acc, gyro);
      att.update(acc, gyro, dt);
      if (cal_target) {
        for (int i = 0; i < 3; ++i) {
          cal_g[i] += s.gyro[i]; cal_a[i] += s.acc[i]; cal_g2[i] += (double)s.gyro[i] * s.gyro[i];
        }
        if (++cal_n >= cal_target) finish_imu_cal();
      }
    }
    // End of replay: stop cleanly instead of feeding a held (frozen) sample.
    if (replay.active() && replay.done()) {
      if (safety.state() == sc::State::SHADOW) safety.stop();
      else if (safety.armed()) go_disarmed();
      replay.end();
    }
    if (replay.active() && safety.state() != sc::State::SHADOW && safety.state() != sc::State::RUNNING) replay.end();
    // Frame holds the command applied during the previous tick (env.py semantics).
    obs_ok = sc::make_frame(acc, gyro, q_cmd, frame) && imu_ok;
    if (obs_ok) {
      if (hist_reset_pending) { hist.reset(frame); hist_reset_pending = false; }
      else hist.push(frame);
    }
    hist.obs(obs);

    // 2. Supervise
    // SHADOW drives nothing: the tilt limit and the comm-loss watchdog (both
    // protect actuation) do not apply; IMU/OBS/POLICY/DEADLINE faults do.
    if (safety.armed()) {
      const sc::State st = safety.state();
      const bool shadow = st == sc::State::SHADOW;
      if (!imu_ok && st != sc::State::CALIB) latch(sc::F_IMU);
      else if (!obs_ok && (st == sc::State::RUNNING || shadow)) latch(sc::F_OBS);
      if (g_cfg.tilt_limit_deg > 0 && st != sc::State::CALIB && !shadow && safety.armed()) {
        const float lim_rad = g_cfg.tilt_limit_deg * (float)M_PI / 180.f;
        if (fabsf(att.roll) > lim_rad || fabsf(att.pitch) > lim_rad) latch(sc::F_TILT);
      }
      if (!shadow && safety.armed() && strcmp(g_cfg.comm_loss_action, "ignore") &&
          hb_age_ms(now_ms) > g_cfg.comm_timeout_ms) {
        if (!strcmp(g_cfg.comm_loss_action, "hold") && safety.state() == sc::State::RUNNING) safety.stop();
        else if (strcmp(g_cfg.comm_loss_action, "hold")) latch(sc::F_COMM);
      }
      if (!safety.armed() && !out_stage.holding()) outputs_off();
    }
    // Invariant: outputs are never attached in SHADOW.
    if (safety.state() == sc::State::SHADOW && servo && servo->enabled()) {
      servo->disable();
      safety.fault(sc::F_CONFIG);
    }

    // 3. Decide + act
    float us[2] = {NAN, NAN};
    const bool shadow = safety.state() == sc::State::SHADOW;
    switch (safety.state()) {
      case sc::State::SHADOW:   // identical pipeline; outputs never driven
      case sc::State::RUNNING: {
        const uint32_t ti = micros32();
        bool ok = policy && policy->infer(obs, act);
        infer_last = (float)(micros32() - ti);
        if (infer_last > infer_max) infer_max = infer_last;
        infer_stats.add(infer_last);
        if (!ok) { latch(sc::F_POLICY); break; }
        // prev_cmd for the next frame is this processed target, as in RUNNING.
        if (!shadow && selfright.standing() && g_cfg.selfright.neutral_rate > 0) {
          // STANDING: return both joints to neutral at neutral_rate; the policy keeps running on the
          // same observation history and takes over again on the tick after a fall is confirmed.
          sc::JointLimit nl[2] = {lim[0], lim[1]};
          for (auto& l : nl) l.max_rate = min(l.max_rate, g_cfg.selfright.neutral_rate);
          static const float kNeutral[2] = {0, 0};
          sc::move_toward(kNeutral, nl, dt, q_cmd);
        } else {
          sc::process_action(act, policy->act_scale(), policy->act_offset(), shadow ? shadow_lim : lim, dt, q_cmd);
        }
        a_prev[0] = act[0]; a_prev[1] = act[1];
        if (!shadow && selfright.update_tilt(sc::SelfRight::tilt_from_acc(acc), gyro, dt)) latch(sc::F_SELFRIGHT);
        break;
      }
      case sc::State::ARMED_HOLD:
        sc::move_toward(g_cfg.hold_pose, lim, dt, q_cmd);
        act[0] = act[1] = 0;
        break;
      case sc::State::CALIB:
        for (int i = 0; i < 2; ++i) {
          float step = g_cfg.calib_rate_us_s * dt;
          jog_us[i] += constrain(jog_goal[i] - jog_us[i], -step, step);
          us[i] = constrain(jog_us[i], (float)g_cfg.calib_min_us, (float)g_cfg.calib_max_us);
        }
        break;
      case sc::State::DISARMED:
        act[0] = act[1] = 0;
        break;
    }
    const sc::State st = safety.state();
    if (st == sc::State::RUNNING || st == sc::State::ARMED_HOLD || st == sc::State::SHADOW) {
      for (int i = 0; i < 2; ++i) us[i] = sc::rad_to_us(q_cmd[i], st == sc::State::SHADOW ? shadow_cal[i] : g_cfg.servo[i]);
      if (!slew.check(q_cmd, st == sc::State::SHADOW ? shadow_lim : lim, dt)) latch(sc::F_SLEW);
    }
    if (servo && servo->enabled() && (sc::state_drives_pwm(safety.state()) || out_stage.holding())) {
      float lo[2], hi[2];
      for (int i = 0; i < 2; ++i) {
        const bool cal = safety.state() == sc::State::CALIB;
        lo[i] = cal ? (float)g_cfg.calib_min_us : g_cfg.servo[i].min_us;
        hi[i] = cal ? (float)g_cfg.calib_max_us : g_cfg.servo[i].max_us;
      }
      uint32_t pf = out_stage.write(safety.state(), us, lo, hi, &servo_sink);
      if (pf) latch(pf);
    }

    // 4. Publish
    const uint32_t exec = micros32() - t0;
    bool over = stats.on_end(exec);
    if (over && safety.armed() && stats.consec_overruns >= g_cfg.deadline_miss_limit) latch(sc::F_DEADLINE);
    Telemetry t;
    t.seq = ++seq;
    t.t_ms = now_ms;
    t.state = safety.state();
    t.faults = safety.faults();
    t.imu_healthy = imu_ok;
    t.imu_reason = imu ? health.reason() : "no IMU backend";
    t.obs_valid = obs_ok;
    t.sim = sim_mode;
    for (int i = 0; i < 3; ++i) t.acc[i] = acc[i] / sc::kG;  // telemetry/log in g
    memcpy(t.gyro, gyro, 12);
    t.roll = att.roll;
    t.pitch = att.pitch;
    memcpy(t.act, act, 8);
    memcpy(t.q_cmd, q_cmd, 8);
    memcpy(t.us_cmd, us, 8);
    t.meas_avail = false;
    t.q_meas[0] = t.q_meas[1] = NAN;
    if (servo)
      for (int i = 0; i < 2; ++i) t.meas_avail |= servo->measured(i, t.q_meas[i]);
    t.loop_hz = period_avg_us > 0 ? 1e6f / period_avg_us : 0;
    t.jitter_rms_us = stats.jitter_rms_us;
    t.jitter_max_us = stats.jitter_max_us;
    t.exec_avg_us = stats.exec_avg_us;
    t.exec_max_us = stats.exec_max_us;
    t.overruns = stats.overruns;
    t.iterations = stats.n;
    t.infer_us = infer_last;
    t.infer_max_us = infer_max;
    t.imu_errors = health.errors();
    t.comm_age_ms = hb_age_ms(now_ms);
    t.imu_cal_progress = cal_target ? (uint8_t)(100 * cal_n / cal_target) : 0;
    const bool running = t.state == sc::State::RUNNING;
    t.mode = sc::derive_mode(t.state, t.faults, cal_target > 0, running && selfright.standing());
    t.holding = out_stage.holding();
    t.pwm_enabled = servo && servo->enabled();
    memcpy(t.acc_raw, acc_raw, 12);
    memcpy(t.gyro_raw, gyro_raw, 12);
    t.infer_mean_us = infer_stats.mean();
    t.sr_standing = selfright.standing();
    t.sr_attempt = selfright.attempt();
    t.sr_failures = selfright.failures();
    t.sr_t_state = selfright.time_in_state();
    t.sr_last = selfright.last_result();
    t.shadow_refused = out_stage.shadow_refused();
    t.shadow_nominal = shadow_nominal;
    memcpy(t.pol_id, pol_id, sizeof pol_id);
    memcpy(t.pol_name, pol_name, sizeof pol_name);
    t.replay_idx = replay_idx;
    t.replay_n = replay.size();
    t.replay_done = replay.done();
    record(t);
    sc::Readiness rd = readiness();
    portENTER_CRITICAL(&mux);
    tele = t;
    ready_snapshot = rd;
    portEXIT_CRITICAL(&mux);
  }
}

}  // namespace

volatile bool g_policy_validated = false;

void control_start() {
  String st;
  imu = make_imu(st);
  Serial.printf("[hw] IMU: %s\n", st.c_str());
  servo = make_servo(st);
  Serial.printf("[hw] servos: %s\n", st.c_str());
  sim_mode = (imu && !imu->physical()) || (servo && !servo->physical());
  // Defense in depth (config_patch already forbids this): never pair physical
  // servos with a simulated IMU.
  if (servo && servo->physical() && !(imu && imu->physical())) {
    Serial.println("[hw] physical servos without physical IMU: servo backend disabled");
    delete servo;
    servo = nullptr;
    boot_faults |= sc::F_CONFIG;
  }
  if (servo) servo->disable();
  health.configure(g_cfg.imu_timeout_ms, g_cfg.imu_frozen_n);
  load_limits();
  apply_runtime_config();
  for (int i = 0; i < 2; ++i) q_cmd[i] = constrain(g_cfg.hold_pose[i], lim[i].min_rad, lim[i].max_rad);
  esp_reset_reason_t rr = esp_reset_reason();
  if (rr == ESP_RST_PANIC || rr == ESP_RST_INT_WDT || rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT ||
      rr == ESP_RST_BROWNOUT)
    boot_faults |= sc::F_RESET;
  if (boot_faults) safety.fault(boot_faults);
  ready_snapshot = readiness();
  cmdq = xQueueCreate(8, sizeof(Req));
  // Task watchdog: 2 s, panic -> reboot (robot always boots DISARMED).
  esp_task_wdt_config_t wdt = {.timeout_ms = 2000, .idle_core_mask = 0, .trigger_panic = true};
  if (esp_task_wdt_reconfigure(&wdt) != ESP_OK) esp_task_wdt_init(&wdt);
  xTaskCreate(task, "control", 6144, nullptr, configMAX_PRIORITIES - 1, &h_task);
}

CmdResult control_cmd(Cmd c, int i, float f, void* ptr, void** out_ptr) {
  CmdResult res{false, "control task busy"};
  Req r{c, i, f, ptr, out_ptr, &res, xTaskGetCurrentTaskHandle()};
  ulTaskNotifyTake(pdTRUE, 0);
  if (xQueueSend(cmdq, &r, pdMS_TO_TICKS(100)) != pdTRUE) return res;
  if (!ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000))) {
    // Do not return: res lives on this stack and the control task will write it.
    while (!ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000))) {}
  }
  return res;
}

void control_estop() { estop_req = true; }
static volatile uint32_t max_hb_gap_ms = 0;
void control_heartbeat() {
  uint32_t now = millis();
  if (control_armed() && now - last_hb_ms > max_hb_gap_ms) max_hb_gap_ms = now - last_hb_ms;
  last_hb_ms = now;
}
uint32_t control_max_hb_gap() { return max_hb_gap_ms; }
void control_set_busy(bool b) { busy_flag = b; }
uint32_t control_boot_faults() { return boot_faults; }

Telemetry control_telemetry() {
  portENTER_CRITICAL(&mux);
  Telemetry t = tele;
  portEXIT_CRITICAL(&mux);
  return t;
}

sc::Readiness control_readiness() {
  portENTER_CRITICAL(&mux);
  sc::Readiness r = ready_snapshot;
  portEXIT_CRITICAL(&mux);
  return r;
}

// "Armed" for refusal purposes (OTA, config, uploads): any non-DISARMED state,
// including SHADOW, or a fault HOLD that still drives the servos.
bool control_armed() {
  Telemetry t = control_telemetry();
  return t.state != sc::State::DISARMED || t.holding;
}

float control_policy_selftest(int* n) {
  *n = policy_selftest_n;
  return policy_selftest_err;
}

bool control_policy_info(String& j) {
  sc::Policy* p = policy;  // read-only snapshot; swaps happen only while disarmed
  if (!p) { j = "{\"loaded\":false}"; return false; }
  const auto& h = p->hdr();
  char name[25];
  memcpy(name, h.name, 24);
  name[24] = 0;
  String dims;
  for (int i = 0; i <= h.n_layers; ++i) dims += (i ? "," : "") + String(p->dims()[i]);
  char buf[640];
  snprintf(buf, sizeof buf,
           "{\"loaded\":true,\"name\":\"%s\",\"version\":%u,\"sha256\":\"%s\",\"contract_id\":%u,"
           "\"dims\":[%s],\"hidden_act\":%u,\"output_act\":%u,\"control_hz\":%u,\"params\":%u,\"bytes\":%u,"
           "\"created_unix\":%u,\"selftest_n\":%d,\"selftest_max_err\":%.3g,\"selftest_ok\":%s,\"validated\":%s,"
           "\"act_scale\":[%.4f,%.4f],\"act_offset\":[%.4f,%.4f]}",
           name, (unsigned)h.policy_version, p->sha(), (unsigned)h.contract_id, dims.c_str(), h.hidden_act,
           h.output_act, h.control_hz, (unsigned)p->param_count(), (unsigned)p->size(), (unsigned)h.created_unix,
           policy_selftest_n, policy_selftest_err, policy_selftest_ok ? "true" : "false",
           g_policy_validated ? "true" : "false", p->act_scale()[0], p->act_scale()[1], p->act_offset()[0],
           p->act_offset()[1]);
  j = buf;
  return true;
}

// ------------------------------------------------------------- recording
bool rec_start(String& err) {
  if (rec_on) { err = "already recording"; return false; }
  free(rec_buf);
  rec_buf = nullptr;
  uint32_t cap = (uint32_t)g_cfg.record_kb * 1024 / sizeof(LogRec);
  LogRec* b = (LogRec*)malloc(cap * sizeof(LogRec));
  if (!b) { err = "not enough RAM for record buffer"; return false; }
  rec_n = 0;
  rec_cap = cap;
  rec_buf = b;
  rec_on = true;
  return true;
}

bool rec_stop(String& name) {
  rec_on = false;
  vTaskDelay(pdMS_TO_TICKS(30));  // let the control task finish a write
  if (!rec_buf) return false;
  uint32_t n = rec_n;
  if (n > rec_cap) {  // wrapped: rotate so the oldest kept record comes first
    std::rotate(rec_buf, rec_buf + n % rec_cap, rec_buf + rec_cap);
    n = rec_cap;
  }
  bool ok = n > 0 && log_save((const uint8_t*)rec_buf, n * sizeof(LogRec), name);
  free(rec_buf);
  rec_buf = nullptr;
  return ok;
}

bool rec_active() { return rec_on; }
uint32_t rec_count() { return rec_n; }
uint32_t rec_capacity() { return rec_cap; }

// ------------------------------------------------------------- IMU replay
bool replay_install(const char* path, String& msg) {
  File f = LittleFS.open(path, "r");
  if (!f) { msg = "cannot open replay file"; return false; }
  size_t len = f.size();
  char why[96];
  if (len == 0 || len % sc::kReplaySampleBytes || len > sc::kReplayMaxBytes) {
    f.close();
    msg = "replay size must be a non-zero multiple of 24 bytes, at most 65536";
    return false;
  }
  float* buf = (float*)malloc(len);
  if (!buf) { f.close(); msg = "not enough RAM for replay"; return false; }
  size_t got = f.read((uint8_t*)buf, len);
  f.close();
  if (got != len || !sc::replay_validate((const uint8_t*)buf, len, why, sizeof why)) {
    free(buf);
    msg = got != len ? "short read" : why;
    return false;
  }
  void* old = nullptr;
  CmdResult r = control_cmd(Cmd::SET_REPLAY, (int)(len / sc::kReplaySampleBytes), 0, buf, &old);
  if (!r.ok) { free(buf); msg = r.msg; return false; }
  free(old);
  msg = r.msg;
  return true;
}

bool replay_clear(String& msg) {
  void* old = nullptr;
  CmdResult r = control_cmd(Cmd::SET_REPLAY, 0, 0, nullptr, &old);
  if (r.ok) free(old);
  msg = r.msg;
  return r.ok;
}

// Minimum free stack of the control task since it started (ESP-IDF reports bytes).
uint32_t control_stack_free() { return h_task ? (uint32_t)uxTaskGetStackHighWaterMark(h_task) : 0; }
