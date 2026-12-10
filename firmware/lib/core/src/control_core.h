// Hardware-independent control pieces: safety supervisor, IMU health,
// observation construction, attitude estimate and action processing.
// Compiled both for the ESP32-C3 and for host unit tests (pio test -e native).
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "contract.h"

namespace sc {

// ---------------------------------------------------------------- safety
// SHADOW: full sense -> policy -> action -> pulse pipeline with servo outputs
// never attached (pins stay high-impedance). Not an actuation state.
enum class State : uint8_t { DISARMED = 0, ARMED_HOLD = 1, RUNNING = 2, CALIB = 3, SHADOW = 4 };
const char* state_name(State s);

enum Fault : uint32_t {
  F_IMU = 1u << 0,          // IMU missing, stale, frozen or read errors
  F_OBS = 1u << 1,          // non-finite or implausible observation
  F_DEADLINE = 1u << 2,     // control loop missed deadlines repeatedly
  F_COMM = 1u << 3,         // operator heartbeat lost while armed
  F_TILT = 1u << 4,         // configured tilt limit exceeded
  F_RESET = 1u << 5,        // previous reset was a crash or watchdog
  F_POLICY = 1u << 6,       // policy produced non-finite output
  F_CONFIG = 1u << 7,       // inconsistent hardware configuration
  F_ESTOP = 1u << 8,        // emergency disarm requested
  F_SELFRIGHT = 1u << 9,    // max consecutive self-righting attempts failed
  F_PULSE = 1u << 10,       // pulse width non-finite or outside calibrated/absolute range
  F_SLEW = 1u << 11,        // written joint target jumped faster than max_rate allows
};
constexpr int kFaultCount = 12;
void fault_names(uint32_t faults, char* out, size_t len);

struct Readiness {
  bool servo_physical = false;   // servo backend drives real PWM outputs
  bool imu_physical = false;     // IMU backend is a real sensor
  bool imu_healthy = false;
  bool imu_calibrated = false;
  bool servos_calibrated = false;
  bool gpio_configured = false;
  bool hw_checklist_ack = false; // operator completed docs/HARDWARE_CHECKLIST.md
  bool policy_loaded = false;
  bool policy_selftest_ok = false;
  bool policy_validated = false; // operator marked this policy hash validated
  bool busy = false;             // OTA or policy upload in progress
};

class Safety {
 public:
  State state() const { return state_; }
  uint32_t faults() const { return faults_; }
  bool armed() const { return state_ != State::DISARMED; }
  // Each returns false and fills why on refusal.
  bool arm(const Readiness& r, char* why, size_t n);         // -> ARMED_HOLD
  bool arm_calib(const Readiness& r, char* why, size_t n);   // -> CALIB
  bool start(const Readiness& r, char* why, size_t n);       // ARMED_HOLD -> RUNNING
  // DISARMED -> SHADOW. Needs a loaded, self-tested policy and a healthy IMU;
  // needs no servo backend or calibration (nothing is driven).
  bool start_shadow(const Readiness& r, char* why, size_t n);
  void stop();                                               // RUNNING -> ARMED_HOLD, SHADOW -> DISARMED
  void disarm() { state_ = State::DISARMED; }
  void fault(uint32_t f) { faults_ |= f; state_ = State::DISARMED; }
  bool clear_faults(uint32_t still_active);  // refuses while a cause is active
 private:
  bool common(const Readiness& r, char* why, size_t n);
  State state_ = State::DISARMED;
  uint32_t faults_ = 0;
};

// Operating mode reported to the operator, derived from the state machine.
enum class Mode : uint8_t {
  DISARMED, SENSOR_CALIBRATION, SERVO_CALIBRATION, SHADOW_INFERENCE, ARMED, SELF_RIGHTING, STANDING, FAULT
};
const char* mode_name(Mode m);
// standing: self-righting supervisor reports STANDING (only used in RUNNING).
Mode derive_mode(State s, uint32_t faults, bool imu_cal_active, bool standing);

// States in which the servo outputs may be driven (enabled and written).
// SHADOW and DISARMED never drive (a DISARMED hold after a fault is separate).
inline bool state_drives_pwm(State s) {
  return s == State::ARMED_HOLD || s == State::RUNNING || s == State::CALIB;
}

// ------------------------------------------------------------- IMU / obs
struct ImuSample {
  float acc[3];   // m/s^2, sensor frame
  float gyro[3];  // rad/s, sensor frame
  float temp_c;
  bool ok;        // driver read succeeded
};

struct ImuCal {
  float gyro_bias[3] = {0, 0, 0};   // rad/s, sensor frame
  float acc_bias[3] = {0, 0, 0};    // m/s^2, sensor frame
  int8_t axis_map[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};  // body = M * sensor, entries -1/0/1
};

// Applies bias and mounting rotation. Outputs m/s^2 and rad/s in the chassis frame.
void imu_to_body(const ImuSample& s, const ImuCal& c, float acc[3], float gyro[3]);

class ImuHealth {
 public:
  // timeout_ms: max time without a good sample. frozen_n: identical raw
  // samples in a row treated as a stuck sensor (0 disables).
  void configure(uint32_t timeout_ms, uint32_t frozen_n) { timeout_ms_ = timeout_ms; frozen_n_ = frozen_n; }
  // Returns true while healthy.
  bool update(const ImuSample& s, uint32_t now_ms);
  bool healthy() const { return healthy_; }
  uint32_t errors() const { return errors_; }
  const char* reason() const { return reason_; }
  void reset() { *this = ImuHealth(); }
 private:
  uint32_t timeout_ms_ = 50, frozen_n_ = 50;
  uint32_t last_ok_ms_ = 0, same_ = 0, errors_ = 0;
  float last_[6] = {0};
  bool seen_ = false, healthy_ = false;
  const char* reason_ = "no data";
};

// Builds one observation frame (see contract.h). Returns false if any input
// is non-finite or physically implausible (then it must not reach the policy).
bool make_frame(const float acc[3], const float gyro[3], const float q_cmd[kActDim], float f[kFrame]);

// Observation history, newest frame first (matches env.py obs_hist).
struct ObsHistory {
  float h[kHist][kFrame] = {};
  bool init = false;
  void reset(const float f[kFrame]);   // fill every slot (episode start)
  void push(const float f[kFrame]);
  void obs(float out[kObsDim]) const;
};

struct Attitude {
  float roll = 0, pitch = 0;  // rad, chassis frame (roll about X, pitch about Y)
  bool init = false;
  void update(const float acc[3], const float gyro[3], float dt, float alpha = 0.98f);
};

// --------------------------------------------------------------- actions
struct JointLimit {
  float min_rad = 0, max_rad = 0;   // calibrated travel (rad, MJCF zero)
  float max_rate = 0;               // rad/s; 0 => joint frozen
};

// a: normalized action. q (in/out): last target, updated with clamping and
// rate limiting. Non-finite actions hold the previous target.
void process_action(const float a[kActDim], const float scale[kActDim], const float offset[kActDim],
                    const JointLimit lim[kActDim], float dt, float q[kActDim]);
// Rate-limited move of q toward goal within limits (hold / calibration).
void move_toward(const float goal[kActDim], const JointLimit lim[kActDim], float dt, float q[kActDim]);

struct ServoCal {
  float neutral_us = 1500;   // pulse at q = 0 rad
  float us_per_rad = 0;      // 0 => uncalibrated
  int8_t dir = 1;
  float min_us = 1000, max_us = 2000;  // absolute pulse clamp
};
// Returns pulse width in microseconds, clamped to [min_us, max_us].
float rad_to_us(float q, const ServoCal& c);

// ---------------------------------------------------- output safety stage
// Pulse is finite and inside [lo, hi] intersected with the absolute 500..2500 us.
bool pulse_ok(float us, float lo, float hi);

// Defensive invariant on written joint targets: |q - q_prev| <= max_rate*dt + 1e-4.
struct SlewMonitor {
  float prev[kActDim] = {0, 0};
  bool have = false;
  void reset() { have = false; }
  // Returns false (and keeps the old reference) on a violation.
  bool check(const float q[kActDim], const JointLimit lim[kActDim], float dt);
};

enum class FaultResponse : uint8_t { LIMP = 0, HOLD = 1 };
const char* fault_response_name(FaultResponse r);

// Destination of pulse writes (the ESP32 servo driver or a test fake).
class PwmSink {
 public:
  virtual ~PwmSink() = default;
  virtual void write_us(int i, float us) = 0;
};

// The only path from the control loop to servo pulses. Enforces:
//  - nothing is written in SHADOW or DISARMED (except a post-fault HOLD of the
//    last good pulses); a write attempted in SHADOW is counted and refused;
//  - each pulse passes pulse_ok() against its bounds, otherwise nothing is
//    written and F_PULSE is returned;
//  - fault response: LIMP detaches, HOLD keeps the last written pulses frozen.
class OutputStage {
 public:
  FaultResponse response = FaultResponse::LIMP;
  // Writes us[] if the state allows it. lo/hi: per-servo pulse bounds.
  // Returns fault bits to latch (0 or F_PULSE).
  uint32_t write(State s, const float us[kActDim], const float lo[kActDim], const float hi[kActDim], PwmSink* sink);
  // Call after latching faults f. Returns true if outputs must stay enabled
  // (HOLD); false means the caller detaches PWM (LIMP). ESTOP and COMM are
  // always LIMP (operator stop / comm-loss has its own option).
  bool on_fault(uint32_t f, bool outputs_enabled);
  void release() { holding_ = false; }   // explicit DISARM ends a hold
  void reset_written() { have_written_ = false; }
  bool holding() const { return holding_; }
  const float* last_written() const { return last_; }
  uint32_t shadow_refused() const { return shadow_refused_; }
  uint32_t writes() const { return writes_; }
 private:
  float last_[kActDim] = {0, 0};
  bool have_written_ = false, holding_ = false;
  uint32_t shadow_refused_ = 0, writes_ = 0;
};

// ----------------------------------------------- self-righting supervisor
struct SelfRightCfg {
  float upright_deg = 15;       // tilt below this counts as upright
  float still_rad_s = 0.5f;     // |gyro| below this counts as still
  float standing_hold_s = 1.0f; // upright+still this long -> STANDING
  float attempt_timeout_s = 8;  // attempt fails if not STANDING within this
  uint8_t max_attempts = 3;     // consecutive failures -> F_SELFRIGHT
  float fall_confirm_s = 0.1f;  // STANDING ends after tilt >= upright_deg this long (gyro alone is not a fall)
  float neutral_rate = 0;       // rad/s; >0: while STANDING both joints return to q=0 at this rate, policy resumes on a fall
};
enum class SrResult : uint8_t { NONE = 0, STOOD = 1, TIMEOUT = 2 };
const char* sr_result_name(SrResult r);

class SelfRight {
 public:
  void start(const SelfRightCfg& c);   // RUNNING entry: attempt 1 begins
  // Returns true when F_SELFRIGHT must latch. roll/pitch rad, gyro rad/s.
  bool update(float roll, float pitch, const float gyro[3], float dt);
  // Same, with the tilt (rad) given directly. The firmware passes the gravity-vector
  // tilt (tilt_from_acc): the roll/pitch complementary filter lags ~1 s after a fast stand.
  bool update_tilt(float tilt, const float gyro[3], float dt);
  static float tilt_from_acc(const float acc[3]);  // angle between body +Z and measured up; NAN if |acc| ~ 0
  bool standing() const { return standing_; }
  uint16_t attempt() const { return attempt_; }       // current attempt number (1-based)
  uint16_t failures() const { return failures_; }     // consecutive failed attempts
  float time_in_state() const { return t_state_; }
  SrResult last_result() const { return last_; }
  static float tilt_rad(float roll, float pitch);
 private:
  SelfRightCfg c_;
  bool standing_ = false;
  uint16_t attempt_ = 0, failures_ = 0;
  float t_state_ = 0, t_ok_ = 0, t_attempt_ = 0, t_fall_ = 0;
  SrResult last_ = SrResult::NONE;
};

// Nominal joint limit and pulse map used by SHADOW when a servo is not
// calibrated. Equals the training semantics: travel +-kCmdLimit, no slew
// limit (one tick may cross the whole travel), 1500 us +- 500 us over +-90 deg.
JointLimit nominal_limit(float dt);
ServoCal nominal_servo_cal();

// ----------------------------------------------------------- IMU replay
// Recorded chassis-frame IMU stream: little-endian float32, T x 6
// (acc m/s^2 x3, gyro rad/s x3), exactly what the policy saw in simulation.
constexpr size_t kReplaySampleBytes = 6 * sizeof(float);
constexpr size_t kReplayMaxBytes = 64 * 1024;
// Size is a non-zero multiple of 24 bytes and at most kReplayMaxBytes; every
// value is finite and inside the sensor plausibility limits.
bool replay_validate(const uint8_t* data, size_t len, char* why, size_t n);

class ImuReplay {
 public:
  void attach(const float* data, uint32_t n) { data_ = data; n_ = data ? n : 0; end(); }
  bool loaded() const { return data_ && n_ > 0; }
  uint32_t size() const { return n_; }
  void begin() { cursor_ = 0; active_ = loaded(); done_ = false; idx_ = -1; }
  void end() { active_ = false; idx_ = -1; }
  bool active() const { return active_; }
  bool done() const { return done_; }
  int32_t index() const { return idx_; }   // sample delivered on the last next(), -1 if none
  // Sample k on the k-th call after begin(); past the end holds the last
  // sample and sets done(). Returns false if not active.
  bool next(ImuSample& s);
 private:
  const float* data_ = nullptr;
  uint32_t n_ = 0, cursor_ = 0;
  int32_t idx_ = -1;
  bool active_ = false, done_ = false;
};

// Running mean/max of a latency in microseconds (O(1)).
struct LatencyStats {
  float last = 0, max = 0;
  double sum = 0;
  uint32_t n = 0;
  void add(float us) { last = us; if (us > max) max = us; sum += us; ++n; }
  float mean() const { return n ? (float)(sum / n) : 0; }
  void reset() { *this = LatencyStats(); }
};

// ------------------------------------------------------- timing stats
struct LoopStats {
  uint32_t period_us = 20000;
  uint32_t n = 0, overruns = 0, consec_overruns = 0;
  int32_t jitter_max_us = 0;      // max |actual period - nominal| since reset
  float jitter_rms_us = 0;        // exponential RMS
  uint32_t exec_max_us = 0;
  float exec_avg_us = 0;
  uint32_t last_start_us = 0;
  bool have_last = false;
  // Call at loop start with the start time and after work with exec time.
  void on_start(uint32_t t_us);
  // Returns true if this iteration overran its deadline (exec > period).
  bool on_end(uint32_t exec_us);
  void reset(uint32_t period) { *this = LoopStats(); period_us = period; }
};

}  // namespace sc
