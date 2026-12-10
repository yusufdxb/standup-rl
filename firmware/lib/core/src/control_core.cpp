#include "control_core.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

namespace sc {

const char* state_name(State s) {
  switch (s) {
    case State::DISARMED: return "DISARMED";
    case State::ARMED_HOLD: return "ARMED_HOLD";
    case State::RUNNING: return "RUNNING";
    case State::CALIB: return "CALIB";
    case State::SHADOW: return "SHADOW";
  }
  return "?";
}

const char* mode_name(Mode m) {
  switch (m) {
    case Mode::DISARMED: return "DISARMED";
    case Mode::SENSOR_CALIBRATION: return "SENSOR_CALIBRATION";
    case Mode::SERVO_CALIBRATION: return "SERVO_CALIBRATION";
    case Mode::SHADOW_INFERENCE: return "SHADOW_INFERENCE";
    case Mode::ARMED: return "ARMED";
    case Mode::SELF_RIGHTING: return "SELF_RIGHTING";
    case Mode::STANDING: return "STANDING";
    case Mode::FAULT: return "FAULT";
  }
  return "?";
}

Mode derive_mode(State s, uint32_t faults, bool imu_cal_active, bool standing) {
  switch (s) {
    case State::CALIB: return Mode::SERVO_CALIBRATION;
    case State::SHADOW: return Mode::SHADOW_INFERENCE;
    case State::ARMED_HOLD: return Mode::ARMED;
    case State::RUNNING: return standing ? Mode::STANDING : Mode::SELF_RIGHTING;
    case State::DISARMED: break;
  }
  if (imu_cal_active) return Mode::SENSOR_CALIBRATION;
  return faults ? Mode::FAULT : Mode::DISARMED;
}

void fault_names(uint32_t f, char* out, size_t len) {
  static const char* names[kFaultCount] = {"IMU",    "OBS",   "DEADLINE",  "COMM",  "TILT",  "RESET",
                                           "POLICY", "CONFIG", "ESTOP", "SELFRIGHT", "PULSE", "SLEW"};
  out[0] = 0;
  size_t used = 0;
  for (int i = 0; i < kFaultCount; ++i)
    if (f & (1u << i)) used += snprintf(out + used, used < len ? len - used : 0, "%s%s", used ? "," : "", names[i]);
}

#define REFUSE(...)                    \
  do {                                 \
    snprintf(why, n, __VA_ARGS__);     \
    return false;                      \
  } while (0)

bool Safety::common(const Readiness& r, char* why, size_t n) {
  if (faults_) {
    char f[96];
    fault_names(faults_, f, sizeof f);
    REFUSE("faults latched: %s (clear first)", f);
  }
  if (r.busy) REFUSE("OTA or policy upload in progress");
  if (r.servo_physical) {
    if (!r.gpio_configured) REFUSE("servo GPIOs not configured");
    if (!r.hw_checklist_ack) REFUSE("hardware checklist not acknowledged");
  }
  return true;
}

bool Safety::arm(const Readiness& r, char* why, size_t n) {
  if (state_ != State::DISARMED) REFUSE("already armed (%s)", state_name(state_));
  if (!common(r, why, n)) return false;
  if (!r.imu_healthy) REFUSE("IMU not healthy");
  if (r.servo_physical) {
    if (!r.imu_physical) REFUSE("physical servos require a physical IMU");
    if (!r.imu_calibrated) REFUSE("IMU not calibrated");
    if (!r.servos_calibrated) REFUSE("servos not calibrated");
  }
  state_ = State::ARMED_HOLD;
  return true;
}

bool Safety::arm_calib(const Readiness& r, char* why, size_t n) {
  if (state_ != State::DISARMED) REFUSE("already armed (%s)", state_name(state_));
  if (!common(r, why, n)) return false;
  state_ = State::CALIB;
  return true;
}

bool Safety::start(const Readiness& r, char* why, size_t n) {
  if (state_ != State::ARMED_HOLD) REFUSE("must be ARMED_HOLD to start (is %s)", state_name(state_));
  if (faults_) REFUSE("faults latched");
  if (!r.policy_loaded) REFUSE("no policy loaded");
  if (!r.policy_selftest_ok) REFUSE("policy self-test failed");
  if (r.servo_physical && !r.policy_validated) REFUSE("policy not validated for physical actuators");
  if (!r.imu_healthy) REFUSE("IMU not healthy");
  state_ = State::RUNNING;
  return true;
}

bool Safety::start_shadow(const Readiness& r, char* why, size_t n) {
  if (state_ != State::DISARMED) REFUSE("must be DISARMED to start shadow (is %s)", state_name(state_));
  if (faults_) {
    char f[96];
    fault_names(faults_, f, sizeof f);
    REFUSE("faults latched: %s (clear first)", f);
  }
  if (r.busy) REFUSE("OTA or policy upload in progress");
  if (!r.policy_loaded) REFUSE("no policy loaded");
  if (!r.policy_selftest_ok) REFUSE("policy self-test failed");
  if (!r.imu_healthy) REFUSE("IMU not healthy");
  state_ = State::SHADOW;
  return true;
}

void Safety::stop() {
  if (state_ == State::RUNNING) state_ = State::ARMED_HOLD;
  else if (state_ == State::SHADOW) state_ = State::DISARMED;
}

bool Safety::clear_faults(uint32_t still_active) {
  faults_ &= still_active;
  return faults_ == 0;
}

void imu_to_body(const ImuSample& s, const ImuCal& c, float acc[3], float gyro[3]) {
  float a[3], g[3];
  for (int i = 0; i < 3; ++i) {
    a[i] = s.acc[i] - c.acc_bias[i];
    g[i] = s.gyro[i] - c.gyro_bias[i];
  }
  // Angular rate is a pseudovector: under an improper map (det M = -1, a reflection used when the robot is
  // assembled as the mirror image of the model) it maps as det(M) * M * g, while acceleration maps as M * a.
  const int8_t* M = c.axis_map;
  const int det = M[0] * (M[4] * M[8] - M[5] * M[7]) - M[1] * (M[3] * M[8] - M[5] * M[6]) +
                  M[2] * (M[3] * M[7] - M[4] * M[6]);
  const float gs = det < 0 ? -1.f : 1.f;
  for (int r = 0; r < 3; ++r) {
    float sa = 0, sg = 0;
    for (int k = 0; k < 3; ++k) {
      sa += M[3 * r + k] * a[k];
      sg += M[3 * r + k] * g[k];
    }
    acc[r] = sa;
    gyro[r] = gs * sg;
  }
}

bool ImuHealth::update(const ImuSample& s, uint32_t now_ms) {
  if (s.ok) {
    float v[6] = {s.acc[0], s.acc[1], s.acc[2], s.gyro[0], s.gyro[1], s.gyro[2]};
    bool finite = true;
    for (float x : v) finite &= isfinite(x);
    if (!finite) {
      ++errors_;
      reason_ = "non-finite sample";
    } else {
      bool same = seen_ && memcmp(v, last_, sizeof v) == 0;
      same_ = same ? same_ + 1 : 0;
      memcpy(last_, v, sizeof v);
      seen_ = true;
      last_ok_ms_ = now_ms;
      if (frozen_n_ && same_ >= frozen_n_) {
        healthy_ = false;
        reason_ = "frozen (identical samples)";
        return false;
      }
    }
  } else {
    ++errors_;
    reason_ = "read error";
  }
  if (!seen_ || (uint32_t)(now_ms - last_ok_ms_) > timeout_ms_) {
    healthy_ = false;
    if (seen_) reason_ = "stale (timeout)";
    return false;
  }
  if (s.ok && seen_ && last_ok_ms_ == now_ms) reason_ = "ok";
  healthy_ = true;
  return true;
}

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

bool make_frame(const float acc[3], const float gyro[3], const float q_cmd[kActDim], float f[kFrame]) {
  bool ok = true;
  for (int i = 0; i < 3; ++i) {
    ok &= isfinite(acc[i]) && fabsf(acc[i]) <= kMaxAccMps2;
    ok &= isfinite(gyro[i]) && fabsf(gyro[i]) <= kMaxGyroRadS;
    f[F_ACC + i] = clampf(acc[i], -kAccRange, kAccRange) * kAccScale;
    f[F_GYR + i] = clampf(gyro[i], -kGyroRange, kGyroRange) * kGyroScale;
  }
  for (int i = 0; i < kActDim; ++i) {
    ok &= isfinite(q_cmd[i]);
    f[F_CMD + i] = q_cmd[i] / kCmdLimit;
  }
  return ok;
}

void ObsHistory::reset(const float f[kFrame]) {
  for (int k = 0; k < kHist; ++k) memcpy(h[k], f, sizeof(float) * kFrame);
  init = true;
}

void ObsHistory::push(const float f[kFrame]) {
  if (!init) return reset(f);
  memmove(h[1], h[0], sizeof(float) * kFrame * (kHist - 1));
  memcpy(h[0], f, sizeof(float) * kFrame);
}

void ObsHistory::obs(float out[kObsDim]) const { memcpy(out, h, sizeof(float) * kObsDim); }

void Attitude::update(const float a[3], const float g[3], float dt, float alpha) {
  float ar = atan2f(a[1], a[2]);
  float ap = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2]));
  if (!init || !isfinite(roll) || !isfinite(pitch)) {
    roll = ar;
    pitch = ap;
    init = true;
    return;
  }
  roll = alpha * (roll + g[0] * dt) + (1 - alpha) * ar;
  pitch = alpha * (pitch + g[1] * dt) + (1 - alpha) * ap;
}

void move_toward(const float goal[kActDim], const JointLimit lim[kActDim], float dt, float q[kActDim]) {
  for (int i = 0; i < kActDim; ++i) {
    float g = clampf(goal[i], lim[i].min_rad, lim[i].max_rad);
    if (!isfinite(g)) g = q[i];
    float step = lim[i].max_rate * dt;
    float d = clampf(g - q[i], -step, step);
    q[i] = clampf(q[i] + d, lim[i].min_rad, lim[i].max_rad);
  }
}

void process_action(const float a[kActDim], const float scale[kActDim], const float offset[kActDim],
                    const JointLimit lim[kActDim], float dt, float q[kActDim]) {
  float goal[kActDim];
  for (int i = 0; i < kActDim; ++i) {
    float ai = isfinite(a[i]) ? clampf(a[i], -1.f, 1.f) : NAN;
    goal[i] = isfinite(ai) ? offset[i] + scale[i] * ai : q[i];
  }
  move_toward(goal, lim, dt, q);
}

float rad_to_us(float q, const ServoCal& c) {
  float us = c.neutral_us + c.dir * c.us_per_rad * q;
  if (!isfinite(us)) us = c.neutral_us;
  return clampf(us, c.min_us, c.max_us);
}

bool pulse_ok(float us, float lo, float hi) {
  if (!isfinite(us) || !isfinite(lo) || !isfinite(hi)) return false;
  if (lo < 500) lo = 500;
  if (hi > 2500) hi = 2500;
  return us >= lo && us <= hi;
}

bool SlewMonitor::check(const float q[kActDim], const JointLimit lim[kActDim], float dt) {
  bool ok = true;
  if (have)
    for (int i = 0; i < kActDim; ++i) ok &= isfinite(q[i]) && fabsf(q[i] - prev[i]) <= lim[i].max_rate * dt + 1e-4f;
  if (!ok) return false;
  for (int i = 0; i < kActDim; ++i) prev[i] = q[i];
  have = true;
  return true;
}

const char* fault_response_name(FaultResponse r) { return r == FaultResponse::HOLD ? "hold" : "limp"; }

uint32_t OutputStage::write(State s, const float us[kActDim], const float lo[kActDim], const float hi[kActDim],
                            PwmSink* sink) {
  if (!sink) return 0;
  if (s == State::SHADOW) {  // hard invariant: shadow never reaches the PWM driver
    ++shadow_refused_;
    return 0;
  }
  if (s == State::DISARMED) {
    if (!holding_ || !have_written_) return 0;
    for (int i = 0; i < kActDim; ++i) sink->write_us(i, last_[i]);  // frozen, already guarded
    ++writes_;
    return 0;
  }
  if (!state_drives_pwm(s)) return 0;
  for (int i = 0; i < kActDim; ++i)
    if (!pulse_ok(us[i], lo[i], hi[i])) return F_PULSE;
  for (int i = 0; i < kActDim; ++i) {
    sink->write_us(i, us[i]);
    last_[i] = us[i];
  }
  have_written_ = true;
  ++writes_;
  return 0;
}

bool OutputStage::on_fault(uint32_t f, bool outputs_enabled) {
  const bool force_limp = f & (F_ESTOP | F_COMM);
  holding_ = !force_limp && response == FaultResponse::HOLD && outputs_enabled && have_written_;
  return holding_;
}

const char* sr_result_name(SrResult r) {
  switch (r) {
    case SrResult::NONE: return "none";
    case SrResult::STOOD: return "stood";
    case SrResult::TIMEOUT: return "timeout";
  }
  return "?";
}

float SelfRight::tilt_rad(float roll, float pitch) {
  float c = cosf(roll) * cosf(pitch);  // body Z . world Z
  return acosf(clampf(c, -1.f, 1.f));
}

void SelfRight::start(const SelfRightCfg& c) {
  c_ = c;
  standing_ = false;
  attempt_ = 1;
  failures_ = 0;
  t_state_ = t_ok_ = t_attempt_ = t_fall_ = 0;
  last_ = SrResult::NONE;
}

float SelfRight::tilt_from_acc(const float a[3]) {
  const float n = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  if (!isfinite(n) || n < 0.2f) return NAN;
  return acosf(clampf(a[2] / n, -1.f, 1.f));
}

bool SelfRight::update(float roll, float pitch, const float g[3], float dt) {
  const float tilt = (isfinite(roll) && isfinite(pitch)) ? tilt_rad(roll, pitch) : NAN;
  return update_tilt(tilt, g, dt);
}

bool SelfRight::update_tilt(float tilt, const float g[3], float dt) {
  t_state_ += dt;
  const float gn = sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
  const bool ok = isfinite(tilt) && isfinite(gn) && tilt < c_.upright_deg * 3.14159265f / 180.f && gn < c_.still_rad_s;
  if (standing_) {
    // A fall is sustained tilt, not motion: rotation while upright (a push, the joints
    // returning to neutral) and brief accelerometer spikes do not end STANDING.
    const bool tilted = !(isfinite(tilt) && tilt < c_.upright_deg * 3.14159265f / 180.f);
    t_fall_ = tilted ? t_fall_ + dt : 0;
    if (t_fall_ < c_.fall_confirm_s - 0.5f * dt) return false;
    standing_ = false;  // left STANDING: a new attempt starts
    ++attempt_;
    t_state_ = t_ok_ = t_attempt_ = t_fall_ = 0;
    return false;
  }
  t_attempt_ += dt;
  t_ok_ = ok ? t_ok_ + dt : 0;
  if (t_ok_ >= c_.standing_hold_s - 0.5f * dt) {
    standing_ = true;
    failures_ = 0;
    last_ = SrResult::STOOD;
    t_state_ = 0;
    return false;
  }
  if (t_attempt_ >= c_.attempt_timeout_s - 0.5f * dt) {
    ++failures_;
    last_ = SrResult::TIMEOUT;
    if (failures_ >= c_.max_attempts) return true;
    ++attempt_;
    t_attempt_ = t_ok_ = t_state_ = 0;
  }
  return false;
}

JointLimit nominal_limit(float dt) {
  JointLimit l;
  l.min_rad = -kCmdLimit;
  l.max_rad = kCmdLimit;
  l.max_rate = 2 * kCmdLimit / dt;  // step >= full travel: no slew limit
  return l;
}

ServoCal nominal_servo_cal() {
  ServoCal c;
  c.us_per_rad = 500.0f / kCmdLimit;
  return c;
}

bool replay_validate(const uint8_t* data, size_t len, char* why, size_t n) {
  if (!data || len == 0) REFUSE("empty replay");
  if (len % kReplaySampleBytes) REFUSE("size %u is not a multiple of %u bytes", (unsigned)len, (unsigned)kReplaySampleBytes);
  if (len > kReplayMaxBytes) REFUSE("size %u exceeds %u bytes", (unsigned)len, (unsigned)kReplayMaxBytes);
  for (size_t k = 0; k < len / sizeof(float); ++k) {
    float v;
    memcpy(&v, data + 4 * k, 4);
    const float lim = (k % 6) < 3 ? kMaxAccMps2 : kMaxGyroRadS;
    if (!isfinite(v) || fabsf(v) > lim) REFUSE("sample %u value %u not finite or implausible", (unsigned)(k / 6), (unsigned)(k % 6));
  }
  return true;
}

bool ImuReplay::next(ImuSample& s) {
  if (!active_ || !loaded()) return false;
  uint32_t k = cursor_;
  if (k >= n_) {
    k = n_ - 1;
    done_ = true;
  } else {
    ++cursor_;
  }
  const float* d = data_ + 6 * k;
  for (int i = 0; i < 3; ++i) {
    s.acc[i] = d[i];
    s.gyro[i] = d[3 + i];
  }
  s.temp_c = 25.f;
  s.ok = true;
  idx_ = (int32_t)k;
  return true;
}

void LoopStats::on_start(uint32_t t) {
  if (have_last) {
    int32_t dt = (int32_t)(t - last_start_us);
    int32_t j = dt - (int32_t)period_us;
    int32_t aj = j < 0 ? -j : j;
    if (aj > jitter_max_us) jitter_max_us = aj;
    jitter_rms_us = sqrtf(0.99f * jitter_rms_us * jitter_rms_us + 0.01f * (float)j * j);
  }
  have_last = true;
  last_start_us = t;
}

bool LoopStats::on_end(uint32_t exec) {
  ++n;
  if (exec > exec_max_us) exec_max_us = exec;
  exec_avg_us = n == 1 ? exec : 0.99f * exec_avg_us + 0.01f * exec;
  bool over = exec > period_us;
  if (over) {
    ++overruns;
    ++consec_overruns;
  } else {
    consec_overruns = 0;
  }
  return over;
}

}  // namespace sc
