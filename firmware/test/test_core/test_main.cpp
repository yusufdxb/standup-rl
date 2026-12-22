// Host unit tests for lib/core: pio test -e native
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unity.h>

#include "checksum.h"
#include "contract.h"
#include "control_core.h"
#include "fixture_policy.h"
#include "fixture_replay.h"
#include "policy.h"

using namespace sc;

void setUp() {}
void tearDown() {}

static uint8_t* copy_fixture(size_t* len) {
  *len = sizeof kFixturePolicy;
  uint8_t* b = (uint8_t*)malloc(*len);
  memcpy(b, kFixturePolicy, *len);
  return b;
}

static void fix_crc(uint8_t* b, size_t len) {
  uint32_t c = crc32(b, len - 4);
  memcpy(b + len - 4, &c, 4);
}

// ---------------------------------------------------------------- checksums
void test_crc_sha_known_vectors() {
  TEST_ASSERT_EQUAL_HEX32(0xCBF43926, crc32((const uint8_t*)"123456789", 9));
  char h[65];
  sha256_hex((const uint8_t*)"abc", 3, h);
  TEST_ASSERT_EQUAL_STRING("ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad", h);
}

// ---------------------------------------------------------------- policy
void test_policy_loads_and_selftest_matches_python() {
  size_t n;
  Policy p;
  char err[96] = "";
  uint8_t* raw = copy_fixture(&n);  // before the call: argument evaluation order is unspecified
  TEST_ASSERT_TRUE_MESSAGE(p.load(raw, n, kContractId, kObsDim, kActDim, err, sizeof err), err);
  int nt;
  float e = p.selftest(&nt);
  TEST_ASSERT_EQUAL(8, nt);
  TEST_ASSERT_TRUE(e < 1e-5f);
}

void test_policy_rejects_corruption() {
  size_t n;
  char err[96];
  uint8_t* b = copy_fixture(&n);
  b[200] ^= 0x40;  // weight bit flip, CRC not updated
  TEST_ASSERT_FALSE(Policy::check(b, n, kContractId, kObsDim, kActDim, err, sizeof err));
  TEST_ASSERT_NOT_NULL(strstr(err, "CRC"));
  free(b);
}

void test_policy_rejects_wrong_contract_and_dims() {
  size_t n;
  char err[96];
  uint8_t* b = copy_fixture(&n);
  TEST_ASSERT_FALSE(Policy::check(b, n, kContractId + 1, kObsDim, kActDim, err, sizeof err));
  TEST_ASSERT_NOT_NULL(strstr(err, "contract"));
  TEST_ASSERT_FALSE(Policy::check(b, n, kContractId, kObsDim + 1, kActDim, err, sizeof err));
  free(b);
}

void test_policy_rejects_truncation_and_nan() {
  size_t n;
  char err[96];
  uint8_t* b = copy_fixture(&n);
  TEST_ASSERT_FALSE(Policy::check(b, n - 8, kContractId, kObsDim, kActDim, err, sizeof err));
  float nan = NAN;
  memcpy(b + 120, &nan, 4);  // inside obs normalization / weights
  fix_crc(b, n);
  TEST_ASSERT_FALSE(Policy::check(b, n, kContractId, kObsDim, kActDim, err, sizeof err));
  TEST_ASSERT_NOT_NULL(strstr(err, "non-finite"));
  free(b);
}

void test_policy_rejects_bad_magic_and_zero_std() {
  size_t n;
  char err[96];
  uint8_t* b = copy_fixture(&n);
  b[0] = 'X';
  TEST_ASSERT_FALSE(Policy::check(b, n, 0, 0, 0, err, sizeof err));
  free(b);
  b = copy_fixture(&n);
  // obs_std starts after header (64) + dims (4 entries -> 8 bytes) + mean (4 * kObsDim)
  float z = 0;
  memcpy(b + 64 + 8 + 4 * kObsDim, &z, 4);
  fix_crc(b, n);
  TEST_ASSERT_FALSE(Policy::check(b, n, 0, 0, 0, err, sizeof err));
  free(b);
}

void test_policy_output_clipped_and_finite() {
  size_t n;
  Policy p;
  char err[96];
  uint8_t* raw = copy_fixture(&n);  // before the call: argument evaluation order is unspecified
  TEST_ASSERT_TRUE(p.load(raw, n, kContractId, kObsDim, kActDim, err, sizeof err));
  float obs[kObsDim], out[kActDim];
  for (int i = 0; i < kObsDim; ++i) obs[i] = 1e6f;  // clipped by obs_clip
  TEST_ASSERT_TRUE(p.infer(obs, out));
  for (float v : out) TEST_ASSERT_TRUE(v >= -1.f && v <= 1.f);
}

// ---------------------------------------------------------------- safety
static Readiness mock_ready() {
  Readiness r;
  r.imu_healthy = true;
  r.policy_loaded = r.policy_selftest_ok = true;
  return r;
}

void test_boot_is_disarmed() {
  Safety s;
  TEST_ASSERT_EQUAL(State::DISARMED, s.state());
  TEST_ASSERT_FALSE(s.armed());
}

void test_mock_arm_start_stop_disarm() {
  Safety s;
  char why[96];
  Readiness r = mock_ready();
  TEST_ASSERT_FALSE(s.start(r, why, sizeof why));  // must arm first
  TEST_ASSERT_TRUE(s.arm(r, why, sizeof why));
  TEST_ASSERT_TRUE(s.start(r, why, sizeof why));
  TEST_ASSERT_EQUAL(State::RUNNING, s.state());
  s.stop();
  TEST_ASSERT_EQUAL(State::ARMED_HOLD, s.state());
  s.disarm();
  TEST_ASSERT_EQUAL(State::DISARMED, s.state());
}

void test_physical_arm_requires_everything() {
  Safety s;
  char why[96];
  Readiness r = mock_ready();
  r.servo_physical = true;
  TEST_ASSERT_FALSE(s.arm(r, why, sizeof why));  // GPIO
  r.gpio_configured = true;
  TEST_ASSERT_FALSE(s.arm(r, why, sizeof why));  // checklist
  r.hw_checklist_ack = true;
  TEST_ASSERT_FALSE(s.arm(r, why, sizeof why));  // mock IMU
  TEST_ASSERT_NOT_NULL(strstr(why, "physical IMU"));
  r.imu_physical = true;
  TEST_ASSERT_FALSE(s.arm(r, why, sizeof why));  // IMU calibration
  r.imu_calibrated = true;
  TEST_ASSERT_FALSE(s.arm(r, why, sizeof why));  // servo calibration
  r.servos_calibrated = true;
  TEST_ASSERT_TRUE(s.arm(r, why, sizeof why));
  TEST_ASSERT_FALSE(s.start(r, why, sizeof why));  // unvalidated policy
  TEST_ASSERT_NOT_NULL(strstr(why, "validated"));
  r.policy_validated = true;
  TEST_ASSERT_TRUE(s.start(r, why, sizeof why));
}

void test_fault_disarms_and_blocks_rearm() {
  Safety s;
  char why[96];
  Readiness r = mock_ready();
  TEST_ASSERT_TRUE(s.arm(r, why, sizeof why));
  s.fault(F_COMM);
  TEST_ASSERT_EQUAL(State::DISARMED, s.state());
  TEST_ASSERT_FALSE(s.arm(r, why, sizeof why));
  TEST_ASSERT_NOT_NULL(strstr(why, "COMM"));
  TEST_ASSERT_FALSE(s.clear_faults(F_COMM));  // cause still active
  TEST_ASSERT_TRUE(s.clear_faults(0));
  TEST_ASSERT_TRUE(s.arm(r, why, sizeof why));
}

void test_busy_and_unhealthy_imu_block_arm() {
  Safety s;
  char why[96];
  Readiness r = mock_ready();
  r.busy = true;
  TEST_ASSERT_FALSE(s.arm(r, why, sizeof why));
  r.busy = false;
  r.imu_healthy = false;
  TEST_ASSERT_FALSE(s.arm(r, why, sizeof why));
}

// ---------------------------------------------------------------- IMU / obs
void test_imu_health_timeout_frozen_nan() {
  ImuHealth h;
  h.configure(50, 5);
  ImuSample s{{0, 0, 9.8f}, {0, 0, 0}, 25, true};
  TEST_ASSERT_TRUE(h.update(s, 0));
  ImuSample bad = s;
  bad.ok = false;
  TEST_ASSERT_TRUE(h.update(bad, 40));    // within timeout
  TEST_ASSERT_FALSE(h.update(bad, 100));  // stale
  for (int i = 0; i < 6; ++i) h.update(s, 100 + i);  // identical samples
  TEST_ASSERT_FALSE(h.healthy());
  ImuHealth h2;
  h2.configure(50, 0);
  ImuSample n = s;
  n.gyro[0] = NAN;
  TEST_ASSERT_FALSE(h2.update(n, 0));
}

void test_frame_layout_scaling_and_rejects_bad() {
  float acc[3] = {0.f, 2 * kG, 9 * kG}, gyr[3] = {0.8f, -40.f, 0.f}, q[2] = {kCmdLimit / 2, -kCmdLimit};
  float f[kFrame];
  TEST_ASSERT_FALSE(make_frame(acc, gyr, q, f));  // gyro beyond 2000 dps is implausible
  gyr[1] = -30.f;
  TEST_ASSERT_TRUE(make_frame(acc, gyr, q, f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 2.f, f[F_ACC + 1]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 4.f, f[F_ACC + 2]);           // clamped to +-4 g like the sim
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.1f, f[F_GYR + 0]);          // /8
  TEST_ASSERT_FLOAT_WITHIN(1e-5, -kGyroRange / 8, f[F_GYR + 1]);  // clamped to 1000 dps
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.5f, f[F_CMD + 0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -1.f, f[F_CMD + 1]);
  acc[0] = NAN;
  TEST_ASSERT_FALSE(make_frame(acc, gyr, q, f));
}

void test_history_newest_first_and_reset_fills() {
  ObsHistory h;
  float f[kFrame], o[kObsDim];
  for (int i = 0; i < kFrame; ++i) f[i] = 1;
  h.reset(f);
  h.obs(o);
  for (float v : o) TEST_ASSERT_EQUAL_FLOAT(1.f, v);
  for (int i = 0; i < kFrame; ++i) f[i] = 2;
  h.push(f);
  for (int i = 0; i < kFrame; ++i) f[i] = 3;
  h.push(f);
  h.obs(o);
  TEST_ASSERT_EQUAL_FLOAT(3.f, o[0]);
  TEST_ASSERT_EQUAL_FLOAT(2.f, o[kFrame]);
  TEST_ASSERT_EQUAL_FLOAT(1.f, o[2 * kFrame]);
}

void test_imu_axis_map_and_bias() {
  ImuCal c;
  int8_t M[9] = {0, 1, 0, -1, 0, 0, 0, 0, 1};  // body x = sensor y, body y = -sensor x
  memcpy(c.axis_map, M, 9);
  c.gyro_bias[0] = 0.1f;
  ImuSample s{{1, 2, kGravity}, {0.1f, 0.3f, 0}, 25, true};
  float a[3], g[3];
  imu_to_body(s, c, a, g);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 2.f, a[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -1.f, a[1]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, kGravity, a[2]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.3f, g[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.0f, g[1]);
}

void test_imu_improper_axis_map_reflects_gyro_as_pseudovector() {
  // Robot built as the y-mirror of the model: M = P_y * R (det -1). Acc maps as M a, gyro as -M g.
  ImuCal c;
  int8_t M[9] = {0, -1, 0, -1, 0, 0, 0, 0, 1};
  memcpy(c.axis_map, M, 9);
  ImuSample s{{1, 2, 3}, {0.1f, 0.2f, 0.3f}, 25, true};
  float a[3], g[3];
  imu_to_body(s, c, a, g);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -2.f, a[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -1.f, a[1]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 3.f, a[2]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.2f, g[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.1f, g[1]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -0.3f, g[2]);
}

// ---------------------------------------------------------------- actions
void test_action_scale_clamp_rate_limit() {
  JointLimit lim[2] = {{-0.5f, 0.5f, 2.0f}, {-1.f, 1.f, 1.0f}};
  float scale[2] = {1.f, 1.f}, off[2] = {0, 0}, q[2] = {0, 0};
  float a[2] = {1.f, -1.f};
  process_action(a, scale, off, lim, 0.02f, q);  // rate: 0.04 and 0.02 per step
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.04f, q[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -0.02f, q[1]);
  for (int i = 0; i < 200; ++i) process_action(a, scale, off, lim, 0.02f, q);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.5f, q[0]);   // clamped to joint limit
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -1.f, q[1]);
  float bad[2] = {NAN, 5.f};
  process_action(bad, scale, off, lim, 0.02f, q);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.5f, q[0]);   // NaN holds
  TEST_ASSERT_TRUE(q[1] <= 1.f);
}

void test_zero_limits_freeze_joint() {
  JointLimit lim[2];  // defaults: no travel, no rate
  float scale[2] = {1, 1}, off[2] = {0, 0}, q[2] = {0, 0}, a[2] = {1, 1};
  for (int i = 0; i < 10; ++i) process_action(a, scale, off, lim, 0.02f, q);
  TEST_ASSERT_EQUAL_FLOAT(0.f, q[0]);
  TEST_ASSERT_EQUAL_FLOAT(0.f, q[1]);
}

void test_rad_to_us_clamped() {
  ServoCal c;
  c.us_per_rad = 600;
  c.dir = -1;
  TEST_ASSERT_EQUAL_FLOAT(1440.f, rad_to_us(0.1f, c));
  TEST_ASSERT_EQUAL_FLOAT(1000.f, rad_to_us(10.f, c));
  TEST_ASSERT_EQUAL_FLOAT(1500.f, rad_to_us(NAN, c));
}

void test_loop_stats() {
  LoopStats s;
  s.reset(20000);
  s.on_start(0);
  s.on_end(100);
  s.on_start(20500);
  TEST_ASSERT_EQUAL(500, s.jitter_max_us);
  TEST_ASSERT_TRUE(s.on_end(25000));
  TEST_ASSERT_EQUAL(1u, s.consec_overruns);
}

// ---------------------------------------------------------------- pipeline
void test_full_pipeline_obs_infer_action() {
  size_t n;
  Policy p;
  char err[96];
  uint8_t* raw = copy_fixture(&n);  // before the call: argument evaluation order is unspecified
  TEST_ASSERT_TRUE(p.load(raw, n, kContractId, kObsDim, kActDim, err, sizeof err));
  JointLimit lim[2] = {{-0.6f, 0.6f, 3.f}, {-0.6f, 0.6f, 3.f}};
  float q[2] = {0, 0}, f[kFrame], obs[kObsDim], act[2];
  ImuCal cal;
  ObsHistory h;
  for (int k = 0; k < 500; ++k) {
    float t = k * 0.02f;
    ImuSample s{{-sinf(0.2f * t) * kG, 0.1f, cosf(0.2f * t) * kG}, {0.01f, 0.2f * cosf(t), 0}, 25, true};
    float acc[3], gyr[3];
    imu_to_body(s, cal, acc, gyr);
    TEST_ASSERT_TRUE(make_frame(acc, gyr, q, f));
    if (k == 0) h.reset(f); else h.push(f);
    h.obs(obs);
    TEST_ASSERT_TRUE(p.infer(obs, act));
    process_action(act, p.act_scale(), p.act_offset(), lim, 0.02f, q);
    for (int i = 0; i < 2; ++i) TEST_ASSERT_TRUE(q[i] >= -0.6f && q[i] <= 0.6f);
  }
}

// ---------------------------------------------------------------- modes
void test_mode_derivation() {
  TEST_ASSERT_EQUAL(Mode::DISARMED, derive_mode(State::DISARMED, 0, false, false));
  TEST_ASSERT_EQUAL(Mode::FAULT, derive_mode(State::DISARMED, F_IMU, false, false));
  TEST_ASSERT_EQUAL(Mode::SENSOR_CALIBRATION, derive_mode(State::DISARMED, 0, true, false));
  TEST_ASSERT_EQUAL(Mode::SERVO_CALIBRATION, derive_mode(State::CALIB, 0, false, false));
  TEST_ASSERT_EQUAL(Mode::SHADOW_INFERENCE, derive_mode(State::SHADOW, 0, false, false));
  TEST_ASSERT_EQUAL(Mode::ARMED, derive_mode(State::ARMED_HOLD, 0, false, false));
  TEST_ASSERT_EQUAL(Mode::SELF_RIGHTING, derive_mode(State::RUNNING, 0, false, false));
  TEST_ASSERT_EQUAL(Mode::STANDING, derive_mode(State::RUNNING, 0, false, true));
  TEST_ASSERT_EQUAL_STRING("SHADOW_INFERENCE", mode_name(Mode::SHADOW_INFERENCE));
  TEST_ASSERT_EQUAL_STRING("SHADOW", state_name(State::SHADOW));
  char f[128];
  fault_names(F_SELFRIGHT | F_PULSE | F_SLEW, f, sizeof f);
  TEST_ASSERT_EQUAL_STRING("SELFRIGHT,PULSE,SLEW", f);
}

// ---------------------------------------------------------------- shadow
struct FakePwm : PwmSink {
  int n = 0;
  float us[2] = {0, 0};
  void write_us(int i, float v) override { ++n; us[i] = v; }
};

void test_shadow_transitions_and_refusals() {
  Safety s;
  char why[96];
  Readiness r = mock_ready();
  r.policy_loaded = false;
  TEST_ASSERT_FALSE(s.start_shadow(r, why, sizeof why));
  TEST_ASSERT_NOT_NULL(strstr(why, "policy"));
  r.policy_loaded = true;
  r.policy_selftest_ok = false;
  TEST_ASSERT_FALSE(s.start_shadow(r, why, sizeof why));
  r.policy_selftest_ok = true;
  // physical IMU, physical servos present but uncalibrated, no checklist: shadow still allowed
  r.imu_physical = r.servo_physical = true;
  TEST_ASSERT_TRUE_MESSAGE(s.start_shadow(r, why, sizeof why), why);
  TEST_ASSERT_EQUAL(State::SHADOW, s.state());
  TEST_ASSERT_FALSE(s.arm(r, why, sizeof why));    // cannot arm from shadow
  TEST_ASSERT_FALSE(s.start(r, why, sizeof why));  // cannot run from shadow
  s.stop();
  TEST_ASSERT_EQUAL(State::DISARMED, s.state());
  TEST_ASSERT_TRUE(s.start_shadow(r, why, sizeof why));
  s.fault(F_OBS);
  TEST_ASSERT_EQUAL(State::DISARMED, s.state());
  TEST_ASSERT_FALSE(s.start_shadow(r, why, sizeof why));  // fault latched
  TEST_ASSERT_TRUE(s.clear_faults(0));
  r.imu_healthy = false;
  TEST_ASSERT_FALSE(s.start_shadow(r, why, sizeof why));
}

void test_shadow_never_drives_pwm() {
  size_t n;
  Policy p;
  char err[96];
  uint8_t* raw = copy_fixture(&n);  // before the call: argument evaluation order is unspecified
  TEST_ASSERT_TRUE(p.load(raw, n, kContractId, kObsDim, kActDim, err, sizeof err));
  FakePwm pwm;
  OutputStage out;
  out.response = FaultResponse::HOLD;
  JointLimit lim[2] = {{-kCmdLimit, kCmdLimit, 10.f}, {-kCmdLimit, kCmdLimit, 10.f}};
  ServoCal cal;
  cal.us_per_rad = 318.3f;
  float q[2] = {0, 0}, f[kFrame], obs[kObsDim], act[2], us[2];
  const float lo[2] = {1000, 1000}, hi[2] = {2000, 2000};
  ObsHistory h;
  SlewMonitor slew;
  for (int k = 0; k < 200; ++k) {
    float acc[3] = {-sinf(0.05f * k) * kG, 0.2f, cosf(0.05f * k) * kG}, gyr[3] = {0.1f, 0.3f, 0};
    TEST_ASSERT_TRUE(make_frame(acc, gyr, q, f));
    if (k == 0) h.reset(f); else h.push(f);
    h.obs(obs);
    TEST_ASSERT_TRUE(p.infer(obs, act));
    process_action(act, p.act_scale(), p.act_offset(), lim, 0.02f, q);
    TEST_ASSERT_TRUE(slew.check(q, lim, 0.02f));
    for (int i = 0; i < 2; ++i) us[i] = rad_to_us(q[i], cal);
    TEST_ASSERT_EQUAL_UINT32(0, out.write(State::SHADOW, us, lo, hi, &pwm));
  }
  TEST_ASSERT_EQUAL(0, pwm.n);
  TEST_ASSERT_EQUAL_UINT32(200, out.shadow_refused());
  TEST_ASSERT_FALSE(state_drives_pwm(State::SHADOW));
  // A fault while in shadow never starts a hold: nothing was ever written.
  TEST_ASSERT_FALSE(out.on_fault(F_IMU, true));
  TEST_ASSERT_EQUAL_UINT32(0, out.write(State::DISARMED, us, lo, hi, &pwm));
  TEST_ASSERT_EQUAL(0, pwm.n);
}

// ---------------------------------------------------------------- self-righting
static const float kStill[3] = {0, 0, 0};

void test_selfright_reaches_standing_and_leaves() {
  SelfRight sr;
  SelfRightCfg c;
  sr.start(c);
  TEST_ASSERT_FALSE(sr.standing());
  TEST_ASSERT_EQUAL(1, sr.attempt());
  const float dt = 0.02f;
  for (int k = 0; k < 100; ++k) TEST_ASSERT_FALSE(sr.update(1.2f, 0, kStill, dt));  // lying, 2 s
  TEST_ASSERT_FALSE(sr.standing());
  // upright but moving: not standing
  const float fast[3] = {0, 0.8f, 0};
  for (int k = 0; k < 100; ++k) sr.update(0.05f, 0, fast, dt);
  TEST_ASSERT_FALSE(sr.standing());
  // upright and still for 0.98 s: not yet; at 1.0 s: STANDING
  for (int k = 0; k < 49; ++k) sr.update(0.05f, 0.05f, kStill, dt);
  TEST_ASSERT_FALSE(sr.standing());
  sr.update(0.05f, 0.05f, kStill, dt);
  TEST_ASSERT_TRUE(sr.standing());
  TEST_ASSERT_EQUAL(SrResult::STOOD, sr.last_result());
  TEST_ASSERT_EQUAL(0, sr.failures());
  // rotating while upright (a push, joints returning to neutral) is not a fall
  const float spin[3] = {3, 0, 0};
  for (int k = 0; k < 100; ++k) sr.update(0.05f, 0, spin, dt);
  TEST_ASSERT_TRUE(sr.standing());
  // a brief tilt spike (< fall_confirm_s) is not a fall
  for (int k = 0; k < 3; ++k) sr.update(0.6f, 0, kStill, dt);
  sr.update(0.05f, 0, kStill, dt);
  TEST_ASSERT_TRUE(sr.standing());
  // knocked over: tilt sustained 0.1 s -> back to SELF_RIGHTING, attempt 2
  for (int k = 0; k < 4; ++k) sr.update(0.6f, 0, kStill, dt);
  TEST_ASSERT_TRUE(sr.standing());
  sr.update(0.6f, 0, kStill, dt);
  TEST_ASSERT_FALSE(sr.standing());
  TEST_ASSERT_EQUAL(2, sr.attempt());
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0, sr.time_in_state());
}

void test_selfright_tilt_from_acc_and_update_tilt() {
  const float up[3] = {0, 0, 1}, side[3] = {1, 0, 0}, l4[3] = {-0.857f, -0.029f, -0.521f}, zero[3] = {0, 0, 0};
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0, SelfRight::tilt_from_acc(up));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 3.14159265f / 2, SelfRight::tilt_from_acc(side));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 121.4f * 3.14159265f / 180, SelfRight::tilt_from_acc(l4));
  TEST_ASSERT_TRUE(isnan(SelfRight::tilt_from_acc(zero)));
  SelfRight sr;
  SelfRightCfg c;
  sr.start(c);
  const float still[3] = {0, 0, 0}, dt = 0.02f;
  for (int k = 0; k < 49; ++k) sr.update_tilt(0.02f, still, dt);
  TEST_ASSERT_FALSE(sr.standing());
  sr.update_tilt(0.02f, still, dt);
  TEST_ASSERT_TRUE(sr.standing());                 // 1 s upright and still
  for (int k = 0; k < 4; ++k) sr.update_tilt(NAN, still, dt);  // invalid tilt counts as tilted
  TEST_ASSERT_TRUE(sr.standing());                 // not yet: fall_confirm_s 0.1 s
  sr.update_tilt(NAN, still, dt);
  TEST_ASSERT_FALSE(sr.standing());
  TEST_ASSERT_EQUAL_UINT16(2, sr.attempt());       // leaving STANDING opens the next attempt
}

void test_selfright_fault_after_max_failures() {
  SelfRight sr;
  SelfRightCfg c;  // 8 s timeout, 3 attempts
  sr.start(c);
  const float dt = 0.02f;
  bool fault = false;
  int k = 0;
  for (; k < 2000 && !fault; ++k) fault = sr.update(1.5f, 0, kStill, dt);
  TEST_ASSERT_TRUE(fault);
  TEST_ASSERT_EQUAL(3, sr.failures());
  TEST_ASSERT_EQUAL(SrResult::TIMEOUT, sr.last_result());
  TEST_ASSERT_INT_WITHIN(2, 1200, k);  // 3 x 8 s at 50 Hz
  // A success resets the consecutive failure count.
  sr.start(c);
  for (int j = 0; j < 400; ++j) TEST_ASSERT_FALSE(sr.update(1.5f, 0, kStill, dt));  // fail 1
  TEST_ASSERT_EQUAL(1, sr.failures());
  for (int j = 0; j < 50; ++j) sr.update(0, 0, kStill, dt);
  TEST_ASSERT_TRUE(sr.standing());
  TEST_ASSERT_EQUAL(0, sr.failures());
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 20 * 3.14159265f / 180, SelfRight::tilt_rad(20 * 3.14159265f / 180, 0));
}

// ---------------------------------------------------------------- fault response
void test_fault_response_limp_vs_hold() {
  const float lo[2] = {1000, 1000}, hi[2] = {2000, 2000};
  const float us1[2] = {1400, 1600}, us2[2] = {1450, 1550};
  for (int mode = 0; mode < 2; ++mode) {
    FakePwm pwm;
    OutputStage out;
    out.response = mode ? FaultResponse::HOLD : FaultResponse::LIMP;
    TEST_ASSERT_EQUAL_UINT32(0, out.write(State::RUNNING, us1, lo, hi, &pwm));
    TEST_ASSERT_EQUAL_UINT32(0, out.write(State::RUNNING, us2, lo, hi, &pwm));
    TEST_ASSERT_EQUAL(4, pwm.n);
    bool keep = out.on_fault(F_IMU, true);
    TEST_ASSERT_EQUAL(mode == 1, keep);
    TEST_ASSERT_EQUAL(mode == 1, out.holding());
    // After the fault the state is DISARMED; new targets are ignored.
    const float us3[2] = {1900, 1100};
    out.write(State::DISARMED, us3, lo, hi, &pwm);
    if (mode == 1) {
      TEST_ASSERT_EQUAL(6, pwm.n);  // last pulses re-written, frozen
      TEST_ASSERT_EQUAL_FLOAT(1450, pwm.us[0]);
      TEST_ASSERT_EQUAL_FLOAT(1550, pwm.us[1]);
      out.release();  // operator DISARM
      out.write(State::DISARMED, us3, lo, hi, &pwm);
      TEST_ASSERT_EQUAL(6, pwm.n);
    } else {
      TEST_ASSERT_EQUAL(4, pwm.n);
    }
  }
  // E-stop and comm loss are always limp; outputs already disabled -> limp.
  FakePwm pwm;
  OutputStage out;
  out.response = FaultResponse::HOLD;
  out.write(State::ARMED_HOLD, us1, lo, hi, &pwm);
  TEST_ASSERT_FALSE(out.on_fault(F_ESTOP, true));
  TEST_ASSERT_FALSE(out.on_fault(F_COMM, true));
  TEST_ASSERT_FALSE(out.on_fault(F_IMU, false));
  TEST_ASSERT_TRUE(out.on_fault(F_SELFRIGHT, true));
  TEST_ASSERT_EQUAL_STRING("hold", fault_response_name(FaultResponse::HOLD));
}

// ---------------------------------------------------------------- pulse guard
void test_pulse_guard() {
  TEST_ASSERT_TRUE(pulse_ok(1500, 1000, 2000));
  TEST_ASSERT_TRUE(pulse_ok(1000, 1000, 2000));
  TEST_ASSERT_FALSE(pulse_ok(999.9f, 1000, 2000));
  TEST_ASSERT_FALSE(pulse_ok(2000.1f, 1000, 2000));
  TEST_ASSERT_FALSE(pulse_ok(NAN, 1000, 2000));
  TEST_ASSERT_FALSE(pulse_ok(INFINITY, 1000, 2000));
  TEST_ASSERT_FALSE(pulse_ok(450, 400, 2600));   // absolute 500..2500
  TEST_ASSERT_FALSE(pulse_ok(2550, 400, 2600));
  TEST_ASSERT_TRUE(pulse_ok(2500, 400, 2600));
  FakePwm pwm;
  OutputStage out;
  const float lo[2] = {1000, 1000}, hi[2] = {2000, 2000};
  const float good[2] = {1500, 1500}, bad[2] = {1500, NAN}, wide[2] = {2100, 1500};
  TEST_ASSERT_EQUAL_UINT32(0, out.write(State::RUNNING, good, lo, hi, &pwm));
  TEST_ASSERT_EQUAL_UINT32(F_PULSE, out.write(State::RUNNING, bad, lo, hi, &pwm));
  TEST_ASSERT_EQUAL_UINT32(F_PULSE, out.write(State::CALIB, wide, lo, hi, &pwm));
  TEST_ASSERT_EQUAL(2, pwm.n);  // neither channel of a bad pair was written
  TEST_ASSERT_EQUAL_FLOAT(1500, out.last_written()[1]);
}

// ---------------------------------------------------------------- slew invariant
void test_slew_invariant() {
  JointLimit lim[2] = {{-1, 1, 2.f}, {-1, 1, 2.f}};
  SlewMonitor m;
  float q[2] = {0, 0}, a[2] = {1, -1};
  const float scale[2] = {1, 1}, off[2] = {0, 0};
  TEST_ASSERT_TRUE(m.check(q, lim, 0.02f));
  for (int k = 0; k < 100; ++k) {  // rate-limited targets always pass
    process_action(a, scale, off, lim, 0.02f, q);
    TEST_ASSERT_TRUE(m.check(q, lim, 0.02f));
  }
  float jump[2] = {q[0] - 0.05f, q[1]};  // 0.05 > 2*0.02 + 1e-4
  TEST_ASSERT_FALSE(m.check(jump, lim, 0.02f));
  float edge[2] = {q[0] - 0.04f, q[1]};
  TEST_ASSERT_TRUE(m.check(edge, lim, 0.02f));
  float nan2[2] = {NAN, 0};
  TEST_ASSERT_FALSE(m.check(nan2, lim, 0.02f));
  m.reset();
  TEST_ASSERT_TRUE(m.check(jump, lim, 0.02f));  // first sample after reset has no reference
}

void test_latency_stats() {
  LatencyStats l;
  l.add(100); l.add(300); l.add(200);
  TEST_ASSERT_EQUAL_FLOAT(200, l.last);
  TEST_ASSERT_EQUAL_FLOAT(300, l.max);
  TEST_ASSERT_EQUAL_FLOAT(200, l.mean());
}

// ---------------------------------------------------------------- replay
void test_replay_buffer_and_validation() {
  float d[3 * 6];
  for (int k = 0; k < 18; ++k) d[k] = 0.1f * k;
  char why[96];
  TEST_ASSERT_TRUE(replay_validate((const uint8_t*)d, sizeof d, why, sizeof why));
  TEST_ASSERT_FALSE(replay_validate((const uint8_t*)d, sizeof d - 4, why, sizeof why));
  TEST_ASSERT_NOT_NULL(strstr(why, "multiple"));
  TEST_ASSERT_FALSE(replay_validate((const uint8_t*)d, 0, why, sizeof why));
  TEST_ASSERT_FALSE(replay_validate((const uint8_t*)d, kReplayMaxBytes + 24, why, sizeof why));
  float bad[6] = {0, 0, NAN, 0, 0, 0};
  TEST_ASSERT_FALSE(replay_validate((const uint8_t*)bad, sizeof bad, why, sizeof why));
  float big[6] = {0, 0, 20 * kG, 0, 0, 0};
  TEST_ASSERT_FALSE(replay_validate((const uint8_t*)big, sizeof big, why, sizeof why));

  ImuReplay r;
  ImuSample s{};
  TEST_ASSERT_FALSE(r.loaded());
  r.begin();
  TEST_ASSERT_FALSE(r.next(s));  // nothing attached
  r.attach(d, 3);
  TEST_ASSERT_FALSE(r.next(s));  // attached but not started
  r.begin();
  for (int k = 0; k < 3; ++k) {
    TEST_ASSERT_TRUE(r.next(s));
    TEST_ASSERT_EQUAL(k, r.index());
    TEST_ASSERT_FALSE(r.done());
    TEST_ASSERT_EQUAL_FLOAT(d[6 * k], s.acc[0]);
    TEST_ASSERT_EQUAL_FLOAT(d[6 * k + 5], s.gyro[2]);
    TEST_ASSERT_TRUE(s.ok);
  }
  TEST_ASSERT_TRUE(r.next(s));  // past the end: hold last, done
  TEST_ASSERT_TRUE(r.done());
  TEST_ASSERT_EQUAL(2, r.index());
  TEST_ASSERT_EQUAL_FLOAT(d[12], s.acc[0]);
  r.begin();  // restart from sample 0
  TEST_ASSERT_TRUE(r.next(s));
  TEST_ASSERT_EQUAL(0, r.index());
  TEST_ASSERT_FALSE(r.done());
  r.end();
  TEST_ASSERT_FALSE(r.next(s));
  TEST_ASSERT_EQUAL(-1, r.index());
}

// Recorded MuJoCo episode (robust_s1, firmware float32 math) through the firmware
// core exactly as control.cpp runs SHADOW with nominal limits.
void test_replay_pipeline_matches_recording() {
  char why[96];
  TEST_ASSERT_TRUE_MESSAGE(replay_validate((const uint8_t*)kReplayImu, sizeof kReplayImu, why, sizeof why), why);
  uint8_t* b = (uint8_t*)malloc(sizeof kReplayPolicy);
  memcpy(b, kReplayPolicy, sizeof kReplayPolicy);
  Policy p;
  char err[96] = "";
  TEST_ASSERT_TRUE_MESSAGE(p.load(b, sizeof kReplayPolicy, kContractId, kObsDim, kActDim, err, sizeof err), err);
  int nt;
  TEST_ASSERT_TRUE(p.selftest(&nt) < 1e-4f);
  const float dt = 0.02f;
  JointLimit lim[2] = {nominal_limit(dt), nominal_limit(dt)};
  ServoCal cal = nominal_servo_cal();
  ImuCal ident;  // replay samples are already in the chassis frame
  ImuReplay rp;
  rp.attach(kReplayImu, kReplaySteps);
  rp.begin();
  ImuHealth health;
  health.configure(50, 50);
  ObsHistory h;
  float q[2] = {0, 0}, f[kFrame], obs[kObsDim], act[2];  // start target 0 (hold pose)
  float max_obs = 0, max_act = 0, max_q = 0;
  for (int k = 0; k < kReplaySteps; ++k) {
    ImuSample s{};
    TEST_ASSERT_TRUE(rp.next(s));
    TEST_ASSERT_EQUAL(k, rp.index());
    TEST_ASSERT_TRUE(health.update(s, 20u * k));  // recording never looks frozen/stale
    float acc[3], gyr[3];
    imu_to_body(s, ident, acc, gyr);
    TEST_ASSERT_TRUE(make_frame(acc, gyr, q, f));
    if (k == 0) h.reset(f); else h.push(f);
    h.obs(obs);
    for (int i = 0; i < kObsDim; ++i) {
      float e = fabsf(obs[i] - kReplayObs[k * kObsDim + i]);
      if (e > max_obs) max_obs = e;
    }
    TEST_ASSERT_TRUE(p.infer(obs, act));
    process_action(act, p.act_scale(), p.act_offset(), lim, dt, q);
    for (int i = 0; i < 2; ++i) {
      float ea = fabsf(act[i] - kReplayAct[2 * k + i]), eq = fabsf(q[i] - kReplayQ[2 * k + i]);
      if (ea > max_act) max_act = ea;
      if (eq > max_q) max_q = eq;
      float us = rad_to_us(q[i], cal);
      TEST_ASSERT_TRUE(pulse_ok(us, cal.min_us, cal.max_us));
    }
    if (max_obs > 1e-5f || max_act > 1e-4f) {
      char m[96];
      snprintf(m, sizeof m, "step %d obs err %.3g act err %.3g", k, max_obs, max_act);
      TEST_FAIL_MESSAGE(m);
    }
  }
  TEST_ASSERT_TRUE(max_q < 2e-4f);
  printf("replay %d steps: max |obs| %.3g, max |act| %.3g, max |q| %.3g\n", kReplaySteps, max_obs, max_act, max_q);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_crc_sha_known_vectors);
  RUN_TEST(test_policy_loads_and_selftest_matches_python);
  RUN_TEST(test_policy_rejects_corruption);
  RUN_TEST(test_policy_rejects_wrong_contract_and_dims);
  RUN_TEST(test_policy_rejects_truncation_and_nan);
  RUN_TEST(test_policy_rejects_bad_magic_and_zero_std);
  RUN_TEST(test_policy_output_clipped_and_finite);
  RUN_TEST(test_boot_is_disarmed);
  RUN_TEST(test_mock_arm_start_stop_disarm);
  RUN_TEST(test_physical_arm_requires_everything);
  RUN_TEST(test_fault_disarms_and_blocks_rearm);
  RUN_TEST(test_busy_and_unhealthy_imu_block_arm);
  RUN_TEST(test_imu_health_timeout_frozen_nan);
  RUN_TEST(test_frame_layout_scaling_and_rejects_bad);
  RUN_TEST(test_history_newest_first_and_reset_fills);
  RUN_TEST(test_imu_axis_map_and_bias);
  RUN_TEST(test_imu_improper_axis_map_reflects_gyro_as_pseudovector);
  RUN_TEST(test_action_scale_clamp_rate_limit);
  RUN_TEST(test_zero_limits_freeze_joint);
  RUN_TEST(test_rad_to_us_clamped);
  RUN_TEST(test_loop_stats);
  RUN_TEST(test_full_pipeline_obs_infer_action);
  RUN_TEST(test_mode_derivation);
  RUN_TEST(test_shadow_transitions_and_refusals);
  RUN_TEST(test_shadow_never_drives_pwm);
  RUN_TEST(test_selfright_reaches_standing_and_leaves);
  RUN_TEST(test_selfright_tilt_from_acc_and_update_tilt);
  RUN_TEST(test_selfright_fault_after_max_failures);
  RUN_TEST(test_fault_response_limp_vs_hold);
  RUN_TEST(test_pulse_guard);
  RUN_TEST(test_slew_invariant);
  RUN_TEST(test_latency_stats);
  RUN_TEST(test_replay_buffer_and_validation);
  RUN_TEST(test_replay_pipeline_matches_recording);
  return UNITY_END();
}
