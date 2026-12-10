// Shared declarations for the ESP32-C3 application layer.
#pragma once
#include <Arduino.h>

#include "contract.h"
#include "control_core.h"
#include "policy.h"

#ifndef FW_VERSION
#define FW_VERSION "0.0.0-unknown"
#endif
#define FW_SEMVER "0.1.0"

// ----------------------------------------------------------------- config
struct Config {
  // Hardware selection. Changing a backend or pin requires a reboot.
  char imu_backend[12] = "none";    // none | mock | mpu6050
  char servo_backend[12] = "none";  // none | mock | pwm
  int8_t i2c_sda = -1, i2c_scl = -1;
  uint8_t imu_addr = 0x68;
  uint32_t i2c_hz = 400000;
  int8_t servo_pin[2] = {-1, -1};
  uint16_t pwm_hz = 50;
  int8_t servo_vsense_pin = -1;     // optional ADC pin for servo rail voltage (unassigned)
  // Servo calibration and joint limits (rad in MJCF joint frame, zero = CAD pose)
  sc::ServoCal servo[2];
  bool servo_calibrated[2] = {false, false};
  sc::JointLimit limit[2];          // defaults: zero travel, zero rate
  float hold_pose[2] = {0, 0};
  uint16_t calib_min_us = 1300, calib_max_us = 1700;
  float calib_rate_us_s = 200;
  // IMU calibration
  sc::ImuCal imu;
  bool imu_calibrated = false;
  char imu_cal_source[12] = "";
  uint16_t imu_timeout_ms = 50;
  uint16_t imu_frozen_n = 50;
  // Control and safety
  uint16_t control_hz = 50;
  uint8_t deadline_miss_limit = 5;
  uint16_t comm_timeout_ms = 1000;
  char comm_loss_action[8] = "disarm";  // disarm | hold | ignore
  float tilt_limit_deg = 0;             // 0 = disabled
  char fault_response[6] = "limp";      // limp (detach PWM) | hold (freeze last pulses); not for COMM/ESTOP
  sc::SelfRightCfg selfright;           // self-righting supervision in RUNNING
  bool hw_checklist_ack = false;
  // Misc
  uint16_t record_kb = 64;              // RAM recording buffer
  uint16_t telemetry_hz = 20;
  char hostname[24] = "standup";
};

extern Config g_cfg;
bool config_load();
bool config_save();
// Applies a JSON patch. Returns false with reason on invalid values.
bool config_patch(const char* json, String& err, bool& needs_reboot);
String config_json(bool include_cal = true);
bool pin_usable(int pin, String& why);
// Reset reason history (NVS namespace "boot"): last 8 boots, newest first.
void boot_history_record(int reason);
uint32_t control_stack_free();  // bytes, control task high-water mark
String boot_history_json();

// Secrets (NVS namespace "sec"): API/OTA token and AP password.
String secret_token();
String secret_ap_pass();
void secret_regenerate(bool token, bool ap);
bool wifi_creds(String& ssid, String& pass);
void wifi_set_creds(const String& ssid, const String& pass);
void wifi_clear_creds();

// -------------------------------------------------------------- hardware
class ImuDriver {
 public:
  virtual ~ImuDriver() = default;
  virtual bool begin() = 0;
  virtual bool read(sc::ImuSample& s) = 0;
  virtual bool physical() const = 0;
  virtual const char* name() const = 0;
};
class ServoDriver {
 public:
  virtual ~ServoDriver() = default;
  virtual void enable() = 0;              // start pulses (called on arm)
  virtual void disable() = 0;             // stop pulses, outputs high-Z
  virtual void write_us(int i, float us) = 0;
  virtual bool measured(int i, float& q) { return false; }  // no feedback hardware
  virtual bool physical() const = 0;
  virtual bool enabled() const = 0;
  virtual const char* name() const = 0;
};
ImuDriver* make_imu(String& status);
ServoDriver* make_servo(String& status);

enum class MockFault : uint8_t { NONE, FREEZE, NAN_, DROPOUT, SATURATE, HANG, SLOW };
void mock_imu_inject(MockFault f);
MockFault mock_imu_fault();

// ---------------------------------------------------------------- control
struct Telemetry {
  uint32_t seq, t_ms;
  sc::State state;
  uint32_t faults;
  bool imu_healthy, obs_valid, sim;
  const char* imu_reason;
  float acc[3], gyro[3], roll, pitch;
  float act[2], q_cmd[2], us_cmd[2], q_meas[2];  // q_meas NaN = unavailable
  bool meas_avail;
  float loop_hz, jitter_rms_us, exec_avg_us;
  int32_t jitter_max_us;
  uint32_t exec_max_us, overruns, iterations;
  float infer_us, infer_max_us;
  uint32_t imu_errors;
  uint32_t comm_age_ms;
  uint8_t imu_cal_progress;  // 0..100 while calibrating
  sc::Mode mode;
  bool holding;              // fault response HOLD active (pulses frozen, still driven)
  bool pwm_enabled;          // servo outputs attached
  float acc_raw[3], gyro_raw[3];  // sensor frame before bias / axis map (m/s^2, rad/s)
  float infer_mean_us;
  bool sr_standing;
  uint16_t sr_attempt, sr_failures;
  float sr_t_state;
  sc::SrResult sr_last;
  uint32_t shadow_refused;   // writes refused in SHADOW (must stay 0 in normal operation)
  bool shadow_nominal;       // shadow uses nominal limits/pulse map (servo uncalibrated)
  char pol_id[9];            // first 8 hex chars of the active policy SHA-256
  char pol_name[25];
  int32_t replay_idx;        // IMU replay sample used this tick, -1 if none
  uint32_t replay_n;         // samples in the loaded replay (0 = none)
  bool replay_done;          // replay ran past its last sample (holds it)
};

enum class Cmd : uint8_t {
  ARM, ARM_CALIB, START, STOP, DISARM, CLEAR_FAULTS, JOG, SET_POLICY, APPLY_CONFIG,
  CALIB_IMU, RESET_STATS, START_SHADOW, SET_REPLAY
};

struct CmdResult {
  bool ok;
  char msg[96];
};

void control_start();
// Blocking request to the control task (timeout 500 ms).
CmdResult control_cmd(Cmd c, int i = 0, float f = 0, void* ptr = nullptr, void** out_ptr = nullptr);
void control_estop();                // flag checked every control tick
void control_heartbeat();            // operator liveness
uint32_t control_max_hb_gap();       // diagnostics: longest heartbeat gap while armed (ms)
void control_set_busy(bool busy);    // OTA / upload in progress
Telemetry control_telemetry();
sc::Readiness control_readiness();
bool control_policy_info(String& json);
bool control_armed();
uint32_t control_boot_faults();
extern volatile bool g_policy_validated;  // active policy hash is in validated list
float control_policy_selftest(int* n);

// IMU replay (mock IMU only): validates and installs a T x 6 float32 stream from
// LittleFS (/sim/replay.f32) into RAM; empty path clears it.
bool replay_install(const char* path, String& msg);
bool replay_clear(String& msg);

// Recording (RAM buffer while running, saved to flash after stop)
bool rec_start(String& err);
bool rec_stop(String& name);
bool rec_active();
uint32_t rec_count();
uint32_t rec_capacity();

// ---------------------------------------------------------------- storage
bool storage_begin();
bool policy_load_boot(sc::Policy*& out, String& msg);
bool policy_install(const char* staged_path, String& msg);   // staged -> active, active -> previous
bool policy_rollback(String& msg);
bool policy_mark_validated(const char* sha);
bool policy_is_validated(const char* sha);
String policy_files_json();
bool log_save(const uint8_t* data, size_t len, String& name);
String logs_json();
size_t fs_free();

// ---------------------------------------------------------------- network
void net_begin();
void net_loop();
String net_status_json();
String status_json();

// ---------------------------------------------------------------- console
void console_loop();

// ---------------------------------------------------------------- benchmark
String bench_run(int iters);

uint32_t micros32();
