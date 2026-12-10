// Persistent configuration (NVS via Preferences, stored as one JSON blob) and secrets.
#include <ArduinoJson.h>
#include <Preferences.h>
#include <esp_random.h>

#include "app.h"

Config g_cfg;

static void to_json(const Config& c, JsonDocument& d, bool cal) {
  d["imu_backend"] = c.imu_backend;
  d["servo_backend"] = c.servo_backend;
  d["i2c_sda"] = c.i2c_sda;
  d["i2c_scl"] = c.i2c_scl;
  d["imu_addr"] = c.imu_addr;
  d["i2c_hz"] = c.i2c_hz;
  d["pwm_hz"] = c.pwm_hz;
  d["servo_vsense_pin"] = c.servo_vsense_pin;
  for (int i = 0; i < 2; ++i) {
    JsonObject s = d["servo"][i].to<JsonObject>();
    s["pin"] = c.servo_pin[i];
    s["neutral_us"] = c.servo[i].neutral_us;
    s["us_per_rad"] = c.servo[i].us_per_rad;
    s["dir"] = c.servo[i].dir;
    s["min_us"] = c.servo[i].min_us;
    s["max_us"] = c.servo[i].max_us;
    s["calibrated"] = c.servo_calibrated[i];
    s["min_rad"] = c.limit[i].min_rad;
    s["max_rad"] = c.limit[i].max_rad;
    s["max_rate"] = c.limit[i].max_rate;
    s["hold_rad"] = c.hold_pose[i];
  }
  d["calib_min_us"] = c.calib_min_us;
  d["calib_max_us"] = c.calib_max_us;
  d["calib_rate_us_s"] = c.calib_rate_us_s;
  if (cal) {
    JsonObject m = d["imu"].to<JsonObject>();
    for (int i = 0; i < 3; ++i) {
      m["gyro_bias"][i] = c.imu.gyro_bias[i];
      m["acc_bias"][i] = c.imu.acc_bias[i];
    }
    for (int i = 0; i < 9; ++i) m["axis_map"][i] = c.imu.axis_map[i];
    m["calibrated"] = c.imu_calibrated;
    m["source"] = c.imu_cal_source;
  }
  d["imu_timeout_ms"] = c.imu_timeout_ms;
  d["imu_frozen_n"] = c.imu_frozen_n;
  d["control_hz"] = c.control_hz;
  d["deadline_miss_limit"] = c.deadline_miss_limit;
  d["comm_timeout_ms"] = c.comm_timeout_ms;
  d["comm_loss_action"] = c.comm_loss_action;
  d["tilt_limit_deg"] = c.tilt_limit_deg;
  d["fault_response"] = c.fault_response;
  JsonObject sr = d["selfright"].to<JsonObject>();
  sr["upright_deg"] = c.selfright.upright_deg;
  sr["still_rad_s"] = c.selfright.still_rad_s;
  sr["standing_hold_s"] = c.selfright.standing_hold_s;
  sr["attempt_timeout_s"] = c.selfright.attempt_timeout_s;
  sr["max_attempts"] = c.selfright.max_attempts;
  sr["fall_confirm_s"] = c.selfright.fall_confirm_s;
  sr["neutral_rate"] = c.selfright.neutral_rate;
  d["hw_checklist_ack"] = c.hw_checklist_ack;
  d["record_kb"] = c.record_kb;
  d["telemetry_hz"] = c.telemetry_hz;
  d["hostname"] = c.hostname;
}

bool pin_usable(int pin, String& why) {
  if (pin == -1) return true;
  // ESP32-C3 with in-package flash: GPIO11-17 flash/VDD_SPI, 18/19 USB D-/D+.
  if (pin < 0 || pin > 21) { why = "pin out of range"; return false; }
  if (pin >= 11 && pin <= 17) { why = "GPIO11-17 are reserved for in-package flash"; return false; }
  if (pin == 18 || pin == 19) { why = "GPIO18/19 are the USB console (recovery path)"; return false; }
  return true;
}

#define STRCPY(dst, src) strlcpy(dst, src, sizeof(dst))

// Applies JSON (full or partial) onto c. Strict validation.
static bool from_json(Config& c, JsonVariantConst d, String& err, bool& reboot) {
  auto str_in = [&](const char* key, char* dst, size_t n, std::initializer_list<const char*> allowed) -> bool {
    if (!d[key].is<const char*>()) return true;
    const char* v = d[key];
    for (auto a : allowed)
      if (!strcmp(v, a)) {
        if (strcmp(dst, v)) reboot = true;
        strlcpy(dst, v, n);
        return true;
      }
    err = String(key) + ": invalid value";
    return false;
  };
  if (!str_in("imu_backend", c.imu_backend, sizeof c.imu_backend, {"none", "mock", "mpu6050"})) return false;
  if (!str_in("servo_backend", c.servo_backend, sizeof c.servo_backend, {"none", "mock", "pwm"})) return false;
  bool r2 = reboot;
  if (!str_in("comm_loss_action", c.comm_loss_action, sizeof c.comm_loss_action, {"disarm", "hold", "ignore"}))
    return false;
  if (!str_in("fault_response", c.fault_response, sizeof c.fault_response, {"limp", "hold"})) return false;
  reboot = r2;
  auto pin = [&](const char* key, int8_t& dst, JsonVariantConst src) -> bool {
    if (!src[key].is<int>()) return true;
    int p = src[key];
    String why;
    if (!pin_usable(p, why)) { err = String(key) + ": " + why; return false; }
    if (p != dst) reboot = true;
    dst = p;
    return true;
  };
  if (!pin("i2c_sda", c.i2c_sda, d) || !pin("i2c_scl", c.i2c_scl, d) || !pin("servo_vsense_pin", c.servo_vsense_pin, d))
    return false;
  if (d["imu_addr"].is<int>()) { c.imu_addr = d["imu_addr"]; reboot = true; }
  if (d["i2c_hz"].is<uint32_t>()) { c.i2c_hz = constrain((uint32_t)d["i2c_hz"], 10000u, 1000000u); reboot = true; }
  if (d["pwm_hz"].is<int>()) { c.pwm_hz = constrain((int)d["pwm_hz"], 40, 400); reboot = true; }
  JsonArrayConst sv = d["servo"];
  for (int i = 0; i < 2 && i < (int)sv.size(); ++i) {
    JsonVariantConst s = sv[i];
    if (!pin("pin", c.servo_pin[i], s)) return false;
    if (s["neutral_us"].is<float>()) c.servo[i].neutral_us = s["neutral_us"];
    if (s["us_per_rad"].is<float>()) c.servo[i].us_per_rad = s["us_per_rad"];
    if (s["dir"].is<int>()) c.servo[i].dir = (int)s["dir"] < 0 ? -1 : 1;
    if (s["min_us"].is<float>()) c.servo[i].min_us = s["min_us"];
    if (s["max_us"].is<float>()) c.servo[i].max_us = s["max_us"];
    if (s["calibrated"].is<bool>()) c.servo_calibrated[i] = s["calibrated"];
    if (s["min_rad"].is<float>()) c.limit[i].min_rad = s["min_rad"];
    if (s["max_rad"].is<float>()) c.limit[i].max_rad = s["max_rad"];
    if (s["max_rate"].is<float>()) c.limit[i].max_rate = s["max_rate"];
    if (s["hold_rad"].is<float>()) c.hold_pose[i] = s["hold_rad"];
    const auto& sc_ = c.servo[i];
    const auto& l = c.limit[i];
    if (!(sc_.min_us >= 500 && sc_.max_us <= 2500 && sc_.min_us < sc_.max_us)) {
      err = "servo min_us/max_us must satisfy 500 <= min < max <= 2500";
      return false;
    }
    if (!(l.min_rad <= l.max_rad && l.max_rate >= 0 && l.max_rate <= 20 && fabsf(l.min_rad) <= 3.2f &&
          fabsf(l.max_rad) <= 3.2f)) {
      err = "joint limits invalid (min<=max, |q|<=3.2 rad, 0<=max_rate<=20 rad/s)";
      return false;
    }
    if (c.servo_calibrated[i] && !(fabsf(sc_.us_per_rad) > 1 && l.max_rad > l.min_rad && l.max_rate > 0)) {
      err = "calibrated servo needs us_per_rad, min_rad<max_rad and max_rate>0";
      return false;
    }
  }
  if (d["calib_min_us"].is<int>()) c.calib_min_us = constrain((int)d["calib_min_us"], 500, 2500);
  if (d["calib_max_us"].is<int>()) c.calib_max_us = constrain((int)d["calib_max_us"], 500, 2500);
  if (d["calib_rate_us_s"].is<float>()) c.calib_rate_us_s = constrain((float)d["calib_rate_us_s"], 10.f, 2000.f);
  if (c.calib_min_us >= c.calib_max_us) { err = "calib_min_us must be < calib_max_us"; return false; }
  JsonVariantConst m = d["imu"];
  if (!m.isNull()) {
    for (int i = 0; i < 3; ++i) {
      if (m["gyro_bias"][i].is<float>()) c.imu.gyro_bias[i] = m["gyro_bias"][i];
      if (m["acc_bias"][i].is<float>()) c.imu.acc_bias[i] = m["acc_bias"][i];
    }
    if (m["axis_map"].is<JsonArrayConst>()) {
      JsonArrayConst a = m["axis_map"];
      if (a.size() != 9) { err = "axis_map needs 9 entries"; return false; }
      int8_t M[9];
      for (int i = 0; i < 9; ++i) {
        int v = a[i];
        if (v < -1 || v > 1) { err = "axis_map entries must be -1, 0 or 1"; return false; }
        M[i] = v;
      }
      // must be a signed permutation (rotation or reflection of axes)
      for (int r = 0; r < 3; ++r) {
        int nz = 0, cz = 0;
        for (int k = 0; k < 3; ++k) { nz += M[3 * r + k] != 0; cz += M[3 * k + r] != 0; }
        if (nz != 1 || cz != 1) { err = "axis_map must be a signed permutation matrix"; return false; }
      }
      memcpy(c.imu.axis_map, M, 9);
    }
    if (m["calibrated"].is<bool>()) c.imu_calibrated = m["calibrated"];
    if (m["source"].is<const char*>()) STRCPY(c.imu_cal_source, m["source"].as<const char*>());
  }
  if (d["imu_timeout_ms"].is<int>()) c.imu_timeout_ms = constrain((int)d["imu_timeout_ms"], 10, 1000);
  if (d["imu_frozen_n"].is<int>()) c.imu_frozen_n = constrain((int)d["imu_frozen_n"], 0, 10000);
  if (d["control_hz"].is<int>()) {
    int hz = d["control_hz"];
    if (hz != 25 && hz != 50 && hz != 100 && hz != 200) { err = "control_hz must be 25, 50, 100 or 200"; return false; }
    if (hz != c.control_hz) reboot = true;  // period is fixed when the control task starts
    c.control_hz = hz;
  }
  if (d["deadline_miss_limit"].is<int>()) c.deadline_miss_limit = constrain((int)d["deadline_miss_limit"], 1, 100);
  if (d["comm_timeout_ms"].is<int>()) c.comm_timeout_ms = constrain((int)d["comm_timeout_ms"], 100, 60000);
  if (d["tilt_limit_deg"].is<float>()) c.tilt_limit_deg = constrain((float)d["tilt_limit_deg"], 0.f, 180.f);
  JsonVariantConst sr = d["selfright"];
  if (!sr.isNull()) {
    auto& r = c.selfright;
    auto num = [&](const char* key, float& dst, float lo, float hi) -> bool {
      if (sr[key].isNull()) return true;
      if (!sr[key].is<float>()) { err = String("selfright.") + key + ": number expected"; return false; }
      float v = sr[key];
      if (!(v >= lo && v <= hi)) { err = String("selfright.") + key + ": out of range"; return false; }
      dst = v;
      return true;
    };
    if (!num("upright_deg", r.upright_deg, 1, 90) || !num("still_rad_s", r.still_rad_s, 0.01f, 10) ||
        !num("standing_hold_s", r.standing_hold_s, 0.1f, 10) || !num("attempt_timeout_s", r.attempt_timeout_s, 1, 120) ||
        !num("fall_confirm_s", r.fall_confirm_s, 0.02f, 1) || !num("neutral_rate", r.neutral_rate, 0, 10))
      return false;
    if (!sr["max_attempts"].isNull()) {
      int v = sr["max_attempts"] | 0;
      if (!sr["max_attempts"].is<int>() || v < 1 || v > 20) { err = "selfright.max_attempts: 1..20"; return false; }
      r.max_attempts = v;
    }
    if (!(r.standing_hold_s < r.attempt_timeout_s)) {
      err = "selfright.standing_hold_s must be < attempt_timeout_s";
      return false;
    }
  }
  if (d["hw_checklist_ack"].is<bool>()) c.hw_checklist_ack = d["hw_checklist_ack"];
  if (d["record_kb"].is<int>()) c.record_kb = constrain((int)d["record_kb"], 4, 128);
  if (d["telemetry_hz"].is<int>()) c.telemetry_hz = constrain((int)d["telemetry_hz"], 1, 50);
  if (d["hostname"].is<const char*>()) {
    const char* h = d["hostname"];
    if (strlen(h) < 1 || strlen(h) >= sizeof c.hostname) { err = "hostname length"; return false; }
    for (const char* p = h; *p; ++p)
      if (!isalnum((unsigned char)*p) && *p != '-') { err = "hostname: letters, digits, '-'"; return false; }
    if (strcmp(h, c.hostname)) reboot = true;
    STRCPY(c.hostname, h);
  }
  // Cross-field rule: physical servos never run on a simulated IMU.
  if (!strcmp(c.servo_backend, "pwm") && strcmp(c.imu_backend, "mpu6050")) {
    err = "servo_backend=pwm requires imu_backend=mpu6050 (mock IMU cannot drive physical actuators)";
    return false;
  }
  // Pins must be distinct.
  int8_t pins[5] = {c.i2c_sda, c.i2c_scl, c.servo_pin[0], c.servo_pin[1], c.servo_vsense_pin};
  for (int a = 0; a < 5; ++a)
    for (int b = a + 1; b < 5; ++b)
      if (pins[a] >= 0 && pins[a] == pins[b]) { err = "GPIO assigned twice"; return false; }
  return true;
}

String config_json(bool cal) {
  JsonDocument d;
  to_json(g_cfg, d, cal);
  String s;
  serializeJson(d, s);
  return s;
}

bool config_load() {
  Preferences p;
  p.begin("cfg", false);
  String s = p.getString("json", "");
  p.end();
  if (s.isEmpty()) return false;
  JsonDocument d;
  if (deserializeJson(d, s)) return false;
  Config c;
  String err;
  bool rb;
  if (!from_json(c, d.as<JsonVariantConst>(), err, rb)) {
    Serial.printf("[cfg] stored config rejected: %s; using defaults\n", err.c_str());
    return false;
  }
  g_cfg = c;
  return true;
}

bool config_save() {
  Preferences p;
  p.begin("cfg", false);
  bool ok = p.putString("json", config_json(true)) > 0;
  p.end();
  return ok;
}

bool config_patch(const char* json, String& err, bool& reboot) {
  JsonDocument d;
  if (deserializeJson(d, json)) { err = "invalid JSON"; return false; }
  Config c = g_cfg;
  reboot = false;
  if (!from_json(c, d.as<JsonVariantConst>(), err, reboot)) return false;
  g_cfg = c;
  return config_save();
}

// ------------------------------------------------------ reset reason history
void boot_history_record(int reason) {
  Preferences p;
  if (!p.begin("boot", false)) return;
  uint8_t h[8] = {0};
  p.getBytes("rr", h, sizeof h);
  memmove(h + 1, h, sizeof h - 1);
  h[0] = (uint8_t)reason;
  p.putBytes("rr", h, sizeof h);
  p.putUInt("n", p.getUInt("n", 0) + 1);
  p.end();
}

String boot_history_json() {
  Preferences p;
  uint8_t h[8] = {0};
  uint32_t n = 0;
  if (p.begin("boot", true)) {
    p.getBytes("rr", h, sizeof h);
    n = p.getUInt("n", 0);
    p.end();
  }
  String s = String("{\"boots\":") + n + ",\"reasons\":[";
  for (uint32_t i = 0; i < 8 && i < n; ++i) s += String(i ? "," : "") + h[i];
  return s + "]}";
}

// ---------------------------------------------------------------- secrets
static String rand_hex(int bytes) {
  String s;
  for (int i = 0; i < bytes; ++i) {
    char b[3];
    snprintf(b, 3, "%02x", (unsigned)(esp_random() & 0xFF));
    s += b;
  }
  return s;
}

static String secret_get(const char* key, int bytes) {
  Preferences p;
  p.begin("sec", false);
  String v = p.getString(key, "");
  if (v.isEmpty()) {
    v = rand_hex(bytes);
    p.putString(key, v);
  }
  p.end();
  return v;
}

String secret_token() { return secret_get("token", 16); }
String secret_ap_pass() { return secret_get("appass", 6); }

void secret_regenerate(bool token, bool ap) {
  Preferences p;
  p.begin("sec", false);
  if (token) p.remove("token");
  if (ap) p.remove("appass");
  p.end();
  secret_token();
  secret_ap_pass();
}

static String s_ssid, s_pass;
static bool s_loaded = false;

bool wifi_creds(String& ssid, String& pass) {
  if (!s_loaded) {
    Preferences p;
    if (p.begin("wifi", false)) {  // read-write so a missing namespace is created, not an error
      s_ssid = p.getString("ssid", "");
      s_pass = p.getString("pass", "");
      p.end();
    }
    s_loaded = true;
  }
  ssid = s_ssid;
  pass = s_pass;
  return !ssid.isEmpty();
}

void wifi_set_creds(const String& ssid, const String& pass) {
  Preferences p;
  p.begin("wifi", false);
  p.putString("ssid", ssid);
  p.putString("pass", pass);
  p.end();
  s_ssid = ssid;
  s_pass = pass;
  s_loaded = true;
}

void wifi_clear_creds() {
  Preferences p;
  p.begin("wifi", false);
  p.clear();
  p.end();
  s_ssid = s_pass = "";
}
