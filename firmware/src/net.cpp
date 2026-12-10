// Wi-Fi (STA with AP fallback), mDNS, HTTP API + dashboard, WebSocket
// telemetry, ArduinoOTA and HTTP OTA. Everything here runs in the Arduino
// loop task at low priority; the control task never waits on it.
#include <ArduinoOTA.h>
#include <ESPmDNS.h>
#include <LittleFS.h>
#include <Update.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <WiFi.h>
#include <esp_ota_ops.h>
#include <driver/gpio.h>

#include "app.h"

static String nd_json();

extern const uint8_t dash_start[] asm("_binary_web_index_html_gz_start");
extern const uint8_t dash_end[] asm("_binary_web_index_html_gz_end");

static WebServer http(80);
// Telemetry must never block the network loop: the library's write retries for up to 5 s while a
// client's TCP send buffer is full (a Wi-Fi hiccup on any one client), and heartbeats from every client
// wait behind it until comm-loss disarms the robot (measured: telemetry send blocked 1290 and 2344 ms).
// Telemetry is latest-value data, so a frame is skipped for a client whose socket is not writable now
// (lwIP reports writable only with more than TCP_SNDLOWAT free, larger than one telemetry frame).
#include <sys/select.h>
class WsServer : public WebSocketsServer {
 public:
  using WebSocketsServer::WebSocketsServer;
  uint32_t skipped = 0;
  void broadcast_droppable(String& payload) {
    for (uint8_t i = 0; i < WEBSOCKETS_SERVER_CLIENT_MAX; ++i) {
      WSclient_t& c = _clients[i];
      if (c.status != WSC_CONNECTED || !c.tcp) continue;
      const int fd = c.tcp->fd();
      if (fd < 0) continue;
      fd_set w; FD_ZERO(&w); FD_SET(fd, &w);
      timeval tv{0, 0};
      if (select(fd + 1, nullptr, &w, nullptr, &tv) <= 0) { ++skipped; continue; }
      sendTXT(i, payload);
    }
  }
};
static WsServer ws(81);
static bool ws_auth[WEBSOCKETS_SERVER_CLIENT_MAX] = {false};
static bool ap_on = false, sta_ever = false, mdns_on = false, ota_on = false;
static uint32_t sta_lost_ms = 0, last_sta_try = 0, last_tele = 0, reconnects = 0;
static String token;
static uint32_t arm_nonce = 0, arm_nonce_ms = 0;
static uint8_t arm_nonce_kind = 0;  // 1 arm, 2 calib
static bool upload_ok = false;
static String upload_msg;
static bool reboot_pending = false;
static uint32_t reboot_at = 0;

// ------------------------------------------------------------------ helpers
static bool via_ap() { return ap_on && http.client().localIP() == WiFi.softAPIP(); }

static bool authed() {
  if (http.header("X-Auth-Token") == token) {
    control_heartbeat();
    return true;
  }
  return false;
}

static void reply(int code, const String& json) {
  http.sendHeader("Cache-Control", "no-store");
  http.send(code, "application/json", json);
}

static String jstr(const String& s) {
  String o = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') o += '\\';
    if ((uint8_t)c < 0x20) continue;
    o += c;
  }
  return o + "\"";
}

static void result(const CmdResult& r) { reply(r.ok ? 200 : 409, String("{\"ok\":") + (r.ok ? "true" : "false") + ",\"msg\":" + jstr(r.msg) + "}"); }

static bool need_auth() {
  if (authed()) return true;
  reply(401, "{\"ok\":false,\"msg\":\"missing or wrong X-Auth-Token\"}");
  return false;
}

static bool need_disarmed() {
  if (!control_armed()) return true;
  reply(409, "{\"ok\":false,\"msg\":\"refused while armed\"}");
  return false;
}

static String app_desc(const esp_partition_t* p) {
  esp_app_desc_t d;
  if (!p || esp_ota_get_partition_description(p, &d) != ESP_OK) return "null";
  return String("{\"label\":\"") + p->label + "\",\"version\":" + jstr(d.version) + ",\"date\":\"" + d.date + " " +
         d.time + "\"}";
}

String net_status_json() {
  String ip = WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : "";
  String ssid;
  String pass;
  wifi_creds(ssid, pass);
  return String("{\"sta_connected\":") + (WiFi.status() == WL_CONNECTED ? "true" : "false") + ",\"ip\":\"" + ip +
         "\",\"ssid\":" + jstr(ssid) + ",\"rssi\":" + (WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0) +
         ",\"ap_active\":" + (ap_on ? "true" : "false") + ",\"ap_ip\":\"" + (ap_on ? WiFi.softAPIP().toString() : "") +
         "\",\"ap_ssid\":\"" + (ap_on ? WiFi.softAPSSID() : "") + "\",\"hostname\":\"" + g_cfg.hostname +
         ".local\",\"mdns\":" + (mdns_on ? "true" : "false") + ",\"reconnects\":" + reconnects +
         ",\"mac\":\"" + WiFi.macAddress() + "\"}";
}

// Calibration status per item (IMU, each servo's pulse map, travel, rate, hold pose).
static String calib_json() {
  auto b = [](bool v) { return v ? "true" : "false"; };
  String s = String("{\"imu\":{\"calibrated\":") + b(g_cfg.imu_calibrated) + ",\"source\":" +
             jstr(g_cfg.imu_cal_source) + "},\"servo\":[";
  for (int i = 0; i < 2; ++i) {
    const auto& c = g_cfg.servo[i];
    const auto& l = g_cfg.limit[i];
    bool hold_ok = g_cfg.hold_pose[i] >= l.min_rad && g_cfg.hold_pose[i] <= l.max_rad;
    s += String(i ? "," : "") + "{\"calibrated\":" + b(g_cfg.servo_calibrated[i]) + ",\"pulse_map\":" +
         b(fabsf(c.us_per_rad) > 1) + ",\"travel\":" + b(l.max_rad > l.min_rad) + ",\"rate\":" + b(l.max_rate > 0) +
         ",\"hold_in_travel\":" + b(hold_ok) + ",\"pin_set\":" + b(g_cfg.servo_pin[i] >= 0) + "}";
  }
  return s + "]}";
}

String status_json() {
  Telemetry t = control_telemetry();
  sc::Readiness r = control_readiness();
  char faults[96];
  sc::fault_names(t.faults, faults, sizeof faults);
  String pol;
  control_policy_info(pol);
  const esp_partition_t* run = esp_ota_get_running_partition();
  const esp_partition_t* other = esp_ota_get_next_update_partition(nullptr);
  auto b = [](bool v) { return v ? "true" : "false"; };
  String s = String("{\"fw\":{\"version\":\"") + FW_VERSION + "\",\"semver\":\"" FW_SEMVER "\",\"built\":\"" __DATE__
             " " __TIME__ "\",\"running\":" + app_desc(run) + ",\"other\":" + app_desc(other) +
             ",\"contract_id\":" + sc::kContractId + "},\"net\":" + net_status_json() + ",\"policy\":" + pol +
             ",\"state\":\"" + sc::state_name(t.state) + "\",\"mode\":\"" + sc::mode_name(t.mode) +
             "\",\"faults\":\"" + faults + "\",\"sim\":" + b(t.sim) + ",\"fault_response\":\"" +
             g_cfg.fault_response + "\",\"holding\":" + b(t.holding) + ",\"calibration\":" + calib_json() +
             ",\"hw\":{\"imu_backend\":\"" + g_cfg.imu_backend + "\",\"servo_backend\":\"" + g_cfg.servo_backend +
             "\",\"servo_physical\":" + b(r.servo_physical) + ",\"imu_physical\":" + b(r.imu_physical) +
             ",\"imu_healthy\":" + b(r.imu_healthy) + ",\"imu_reason\":" + jstr(t.imu_reason) +
             ",\"imu_calibrated\":" + b(r.imu_calibrated) + ",\"servos_calibrated\":" + b(r.servos_calibrated) +
             ",\"gpio_configured\":" + b(r.gpio_configured) + ",\"hw_checklist_ack\":" + b(r.hw_checklist_ack) +
             ",\"servo_feedback\":false,\"servo_power_sense\":" + b(g_cfg.servo_vsense_pin >= 0) +
             ",\"policy_loaded\":" + b(r.policy_loaded) + ",\"policy_selftest_ok\":" + b(r.policy_selftest_ok) +
             ",\"policy_validated\":" + b(r.policy_validated) + ",\"busy\":" + b(r.busy) +
             "},\"sys\":{\"uptime_s\":" + (millis() / 1000) + ",\"heap_free\":" + ESP.getFreeHeap() +
             ",\"heap_min\":" + ESP.getMinFreeHeap() + ",\"heap_max_block\":" + ESP.getMaxAllocHeap() +
             ",\"fs_free\":" + fs_free() + ",\"reset_reason\":" + (int)esp_reset_reason() +
             ",\"reset_history\":" + boot_history_json() +
             ",\"stack_free_control\":" + control_stack_free() +
             ",\"stack_free_loop\":" + (uint32_t)uxTaskGetStackHighWaterMark(nullptr) +
             ",\"chip\":\"" + ESP.getChipModel() + " rev" + ESP.getChipRevision() + "\",\"flash\":" +
             ESP.getFlashChipSize() + ",\"sketch\":" + ESP.getSketchSize() + ",\"sketch_space\":" +
             ESP.getFreeSketchSpace() + ",\"recording\":" + b(rec_active()) + ",\"rec_n\":" + rec_count() +
             ",\"rec_cap\":" + rec_capacity() + "}}";
  return s;
}

static String tele_json(const Telemetry& t) {
  char f[96];
  sc::fault_names(t.faults, f, sizeof f);
  auto num = [](float v) { return isfinite(v) ? String(v, 4) : String("null"); };
  static char buf[1400];  // loop task only (WS broadcast and HTTP handler)
  int n = snprintf(buf, sizeof buf,
           "{\"type\":\"t\",\"seq\":%u,\"t_ms\":%u,\"state\":\"%s\",\"faults\":\"%s\",\"sim\":%s,"
           "\"imu_ok\":%s,\"imu_reason\":\"%s\",\"obs_ok\":%s,\"acc\":[%s,%s,%s],\"gyro\":[%s,%s,%s],"
           "\"roll\":%s,\"pitch\":%s,\"act\":[%s,%s],\"q_cmd\":[%s,%s],\"us_cmd\":[%s,%s],\"q_meas\":null,"
           "\"loop_hz\":%.2f,\"jit_rms\":%.1f,\"jit_max\":%d,\"exec_avg\":%.0f,\"exec_max\":%u,\"overruns\":%u,"
           "\"iter\":%u,\"inf_us\":%.0f,\"inf_max\":%.0f,\"heap\":%u,\"heap_min\":%u,\"rssi\":%d,\"comm_age\":%u,"
           "\"imu_err\":%u,\"cal\":%u,\"rec\":%s,\"rec_n\":%u}",
           (unsigned)t.seq, (unsigned)t.t_ms, sc::state_name(t.state), f, t.sim ? "true" : "false",
           t.imu_healthy ? "true" : "false", t.imu_reason, t.obs_valid ? "true" : "false", num(t.acc[0]).c_str(),
           num(t.acc[1]).c_str(), num(t.acc[2]).c_str(), num(t.gyro[0]).c_str(), num(t.gyro[1]).c_str(),
           num(t.gyro[2]).c_str(), num(t.roll).c_str(), num(t.pitch).c_str(), num(t.act[0]).c_str(),
           num(t.act[1]).c_str(), num(t.q_cmd[0]).c_str(), num(t.q_cmd[1]).c_str(), num(t.us_cmd[0]).c_str(),
           num(t.us_cmd[1]).c_str(), t.loop_hz, t.jitter_rms_us, (int)t.jitter_max_us, t.exec_avg_us,
           (unsigned)t.exec_max_us, (unsigned)t.overruns, (unsigned)t.iterations, t.infer_us, t.infer_max_us,
           (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap(),
           WiFi.status() == WL_CONNECTED ? (int)WiFi.RSSI() : 0, (unsigned)t.comm_age_ms, (unsigned)t.imu_errors,
           t.imu_cal_progress, rec_active() ? "true" : "false", (unsigned)rec_count());
  if (n <= 0 || n >= (int)sizeof buf - 1) return buf;
  buf[n - 1] = 0;  // drop the closing brace and append the extended fields
  n -= 1;
  snprintf(buf + n, sizeof buf - n,
           ",\"mode\":\"%s\",\"holding\":%s,\"pwm_on\":%s,\"fault_response\":\"%s\","
           "\"acc_raw\":[%s,%s,%s],\"gyro_raw\":[%s,%s,%s],\"inf_mean\":%.0f,"
           "\"sr\":{\"standing\":%s,\"attempt\":%u,\"failures\":%u,\"max\":%u,\"t_state\":%.2f,\"last\":\"%s\"},"
           "\"shadow_refused\":%u,\"shadow_nominal\":%s,\"pol_id\":\"%s\",\"pol_name\":%s,"
           "\"replay_idx\":%d,\"replay_n\":%u,\"replay_done\":%s}",
           sc::mode_name(t.mode), t.holding ? "true" : "false", t.pwm_enabled ? "true" : "false", g_cfg.fault_response,
           num(t.acc_raw[0]).c_str(), num(t.acc_raw[1]).c_str(), num(t.acc_raw[2]).c_str(), num(t.gyro_raw[0]).c_str(),
           num(t.gyro_raw[1]).c_str(), num(t.gyro_raw[2]).c_str(), t.infer_mean_us, t.sr_standing ? "true" : "false",
           (unsigned)t.sr_attempt, (unsigned)t.sr_failures, (unsigned)g_cfg.selfright.max_attempts, t.sr_t_state,
           sc::sr_result_name(t.sr_last), (unsigned)t.shadow_refused, t.shadow_nominal ? "true" : "false", t.pol_id,
           jstr(t.pol_name).c_str(), (int)t.replay_idx, (unsigned)t.replay_n, t.replay_done ? "true" : "false");
  return buf;
}

// ------------------------------------------------------------------ uploads
static File up_file;

static void upload_policy() {
  HTTPUpload& u = http.upload();
  if (u.status == UPLOAD_FILE_START) {
    upload_ok = false;
    upload_msg = "";
    if (!authed()) { upload_msg = "unauthorized"; return; }
    if (control_armed()) { upload_msg = "refused while armed"; return; }
    control_set_busy(true);
    LittleFS.remove("/policy/staged.spol");
    up_file = LittleFS.open("/policy/staged.spol", "w");
    upload_ok = (bool)up_file;
    if (!upload_ok) upload_msg = "cannot open staging file";
  } else if (u.status == UPLOAD_FILE_WRITE && upload_ok) {
    if (up_file.size() + u.currentSize > sc::kMaxPolicyBytes) {
      upload_ok = false;
      upload_msg = "policy too large";
    } else if (up_file.write(u.buf, u.currentSize) != u.currentSize) {
      upload_ok = false;
      upload_msg = "write failed";
    }
  } else if (u.status == UPLOAD_FILE_END || u.status == UPLOAD_FILE_ABORTED) {
    if (up_file) up_file.close();
    if (u.status == UPLOAD_FILE_ABORTED) { upload_ok = false; upload_msg = "aborted"; }
  }
}

// IMU replay (mock IMU only): T x 6 float32 stream staged to LittleFS.
static void upload_replay() {
  HTTPUpload& u = http.upload();
  if (u.status == UPLOAD_FILE_START) {
    upload_ok = false;
    upload_msg = "";
    if (!authed()) { upload_msg = "unauthorized"; return; }
    if (control_armed()) { upload_msg = "refused while armed"; return; }
    if (strcmp(g_cfg.imu_backend, "mock")) { upload_msg = "only with imu_backend=mock"; return; }
    LittleFS.remove("/sim/replay.tmp");
    up_file = LittleFS.open("/sim/replay.tmp", "w");
    upload_ok = (bool)up_file;
    if (!upload_ok) upload_msg = "cannot open staging file";
  } else if (u.status == UPLOAD_FILE_WRITE && upload_ok) {
    if (up_file.size() + u.currentSize > sc::kReplayMaxBytes) {
      upload_ok = false;
      upload_msg = "replay larger than 65536 bytes";
    } else if (up_file.write(u.buf, u.currentSize) != u.currentSize) {
      upload_ok = false;
      upload_msg = "write failed";
    }
  } else if (u.status == UPLOAD_FILE_END || u.status == UPLOAD_FILE_ABORTED) {
    if (up_file) up_file.close();
    if (u.status == UPLOAD_FILE_ABORTED) { upload_ok = false; upload_msg = "aborted"; }
  }
}

static void upload_fw() {
  HTTPUpload& u = http.upload();
  if (u.status == UPLOAD_FILE_START) {
    upload_ok = false;
    upload_msg = "";
    if (!authed()) { upload_msg = "unauthorized"; return; }
    if (control_armed()) { upload_msg = "refused while armed"; return; }
    control_set_busy(true);
    String md5 = http.header("X-MD5");
    upload_ok = Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH);
    if (upload_ok && md5.length() == 32) Update.setMD5(md5.c_str());
    if (!upload_ok) upload_msg = Update.errorString();
  } else if (u.status == UPLOAD_FILE_WRITE && upload_ok) {
    if (control_armed() || Update.write(u.buf, u.currentSize) != u.currentSize) {
      upload_ok = false;
      upload_msg = control_armed() ? "armed during upload" : Update.errorString();
      Update.abort();
    }
  } else if (u.status == UPLOAD_FILE_END && upload_ok) {
    upload_ok = Update.end(true);
    upload_msg = upload_ok ? "ok, rebooting" : Update.errorString();
  } else if (u.status == UPLOAD_FILE_ABORTED) {
    Update.abort();
    upload_ok = false;
    upload_msg = "aborted";
  }
}

// ------------------------------------------------------------------- routes
static void routes() {
  const char* hdrs[] = {"X-Auth-Token", "X-MD5"};
  http.collectHeaders(hdrs, 2);

  http.on("/", HTTP_GET, [] {
    http.sendHeader("Content-Encoding", "gzip");
    http.sendHeader("Cache-Control", "no-cache");
    http.send_P(200, "text/html", (const char*)dash_start, (size_t)(dash_end - dash_start));
  });
  http.on("/api/status", HTTP_GET, [] { reply(200, status_json()); });
  http.on("/api/telemetry", HTTP_GET, [] { reply(200, tele_json(control_telemetry())); });
  http.on("/api/config", HTTP_GET, [] { reply(200, config_json(true)); });
  http.on("/api/config", HTTP_POST, [] {
    if (!need_auth() || !need_disarmed()) return;
    String err;
    bool reboot = false;
    if (!config_patch(http.arg("plain").c_str(), err, reboot)) return reply(400, "{\"ok\":false,\"msg\":" + jstr(err) + "}");
    CmdResult r = control_cmd(Cmd::APPLY_CONFIG);
    reply(r.ok ? 200 : 409, String("{\"ok\":") + (r.ok ? "true" : "false") + ",\"reboot_required\":" +
                                (reboot ? "true" : "false") + ",\"config\":" + config_json(true) + "}");
  });
  // Emergency disarm: no token on purpose (making things safer needs no secret).
  http.on("/api/disarm", HTTP_POST, [] {
    control_estop();
    result(control_cmd(Cmd::DISARM));
  });
  http.on("/api/heartbeat", HTTP_POST, [] {
    if (need_auth()) reply(200, "{\"ok\":true}");
  });
  // Two-step arming: request a nonce, then confirm within 5 s.
  auto arm_req = [](uint8_t kind) {
    if (!need_auth()) return;
    arm_nonce = esp_random() | 1;
    arm_nonce_ms = millis();
    arm_nonce_kind = kind;
    reply(200, String("{\"ok\":true,\"nonce\":") + arm_nonce + ",\"expires_ms\":5000,\"readiness\":" + status_json() + "}");
  };
  http.on("/api/arm", HTTP_POST, [arm_req] { arm_req(1); });
  http.on("/api/arm_calib", HTTP_POST, [arm_req] { arm_req(2); });
  http.on("/api/arm/confirm", HTTP_POST, [] {
    if (!need_auth()) return;
    uint32_t n = strtoul(http.arg("nonce").c_str(), nullptr, 10);
    if (!arm_nonce || n != arm_nonce || millis() - arm_nonce_ms > 5000) {
      arm_nonce = 0;
      return reply(409, "{\"ok\":false,\"msg\":\"nonce missing, wrong or expired\"}");
    }
    uint8_t kind = arm_nonce_kind;
    arm_nonce = 0;
    result(control_cmd(kind == 2 ? Cmd::ARM_CALIB : Cmd::ARM));
  });
  http.on("/api/start", HTTP_POST, [] { if (need_auth()) result(control_cmd(Cmd::START)); });
  // Shadow inference: full pipeline, servo outputs never driven. Single step (no nonce):
  // nothing is actuated. Stop or DISARM ends it.
  http.on("/api/shadow", HTTP_POST, [] { if (need_auth()) result(control_cmd(Cmd::START_SHADOW)); });
  http.on("/api/stop", HTTP_POST, [] { if (need_auth()) result(control_cmd(Cmd::STOP)); });
  http.on("/api/faults/clear", HTTP_POST, [] { if (need_auth()) result(control_cmd(Cmd::CLEAR_FAULTS)); });
  http.on("/api/stats/reset", HTTP_POST, [] { if (need_auth()) result(control_cmd(Cmd::RESET_STATS)); });
  http.on("/api/servo/jog", HTTP_POST, [] {
    if (need_auth()) result(control_cmd(Cmd::JOG, http.arg("servo").toInt(), http.arg("us").toFloat()));
  });
  http.on("/api/calib/imu", HTTP_POST, [] {
    if (!need_auth() || !need_disarmed()) return;
    CmdResult r = control_cmd(Cmd::CALIB_IMU, http.hasArg("samples") ? http.arg("samples").toInt() : 200);
    if (!r.ok) return result(r);
    // Wait for completion (bounded), then persist.
    uint32_t t0 = millis();
    while (control_telemetry().imu_cal_progress < 100 && control_telemetry().imu_cal_progress > 0 &&
           millis() - t0 < 15000)
      delay(20);
    delay(50);
    config_save();
    control_cmd(Cmd::APPLY_CONFIG);
    reply(200, String("{\"ok\":") + (g_cfg.imu_calibrated ? "true" : "false") + ",\"config\":" + config_json(true) + "}");
  });
  http.on("/api/policy", HTTP_GET, [] {
    String p;
    control_policy_info(p);
    reply(200, "{\"active\":" + p + ",\"files\":" + policy_files_json() + "}");
  });
  http.on("/api/policy", HTTP_POST,
          [] {
            control_set_busy(false);
            if (!upload_ok) return reply(upload_msg == "unauthorized" ? 401 : 400, "{\"ok\":false,\"msg\":" + jstr(upload_msg) + "}");
            String msg;
            bool ok = policy_install("/policy/staged.spol", msg);
            reply(ok ? 200 : 400, String("{\"ok\":") + (ok ? "true" : "false") + ",\"msg\":" + jstr(msg) + "}");
          },
          upload_policy);
  http.on("/api/policy/rollback", HTTP_POST, [] {
    if (!need_auth() || !need_disarmed()) return;
    String msg;
    bool ok = policy_rollback(msg);
    reply(ok ? 200 : 409, String("{\"ok\":") + (ok ? "true" : "false") + ",\"msg\":" + jstr(msg) + "}");
  });
  http.on("/api/policy/validate", HTTP_POST, [] {
    if (!need_auth() || !need_disarmed()) return;
    String p;
    if (!control_policy_info(p)) return reply(409, "{\"ok\":false,\"msg\":\"no policy\"}");
    String sha = http.arg("sha256");
    String want = p.substring(p.indexOf("\"sha256\":\"") + 10, p.indexOf("\"sha256\":\"") + 74);
    if (sha != want) return reply(409, "{\"ok\":false,\"msg\":\"sha256 must match the active policy\"}");
    int n;
    float e = control_policy_selftest(&n);
    if (!(n > 0 && e < 1e-4f)) return reply(409, "{\"ok\":false,\"msg\":\"self-test not passing\"}");
    bool ok = policy_mark_validated(sha.c_str());
    if (ok) g_policy_validated = true;
    control_cmd(Cmd::APPLY_CONFIG);
    reply(ok ? 200 : 500, String("{\"ok\":") + (ok ? "true" : "false") + "}");
  });
  http.on("/api/ota", HTTP_POST,
          [] {
            control_set_busy(false);
            reply(upload_ok ? 200 : 400, String("{\"ok\":") + (upload_ok ? "true" : "false") + ",\"msg\":" + jstr(upload_msg) + "}");
            if (upload_ok) { reboot_pending = true; reboot_at = millis() + 500; }
          },
          upload_fw);
  http.on("/api/ota/rollback", HTTP_POST, [] {
    if (!need_auth() || !need_disarmed()) return;
    const esp_partition_t* other = esp_ota_get_next_update_partition(nullptr);
    esp_app_desc_t d;
    if (!other || esp_ota_get_partition_description(other, &d) != ESP_OK)
      return reply(409, "{\"ok\":false,\"msg\":\"no valid firmware in the other slot\"}");
    esp_err_t e = esp_ota_set_boot_partition(other);
    if (e != ESP_OK) return reply(409, String("{\"ok\":false,\"msg\":\"set_boot_partition failed: ") + esp_err_to_name(e) + "\"}");
    reply(200, String("{\"ok\":true,\"msg\":\"booting ") + other->label + " (" + d.version + ")\"}");
    reboot_pending = true;
    reboot_at = millis() + 500;
  });
  http.on("/api/reboot", HTTP_POST, [] {
    if (!need_auth() || !need_disarmed()) return;
    reply(200, "{\"ok\":true}");
    reboot_pending = true;
    reboot_at = millis() + 300;
  });
  http.on("/api/record/start", HTTP_POST, [] {
    if (!need_auth()) return;
    String err;
    bool ok = rec_start(err);
    reply(ok ? 200 : 409, String("{\"ok\":") + (ok ? "true" : "false") + ",\"msg\":" + jstr(err) + ",\"capacity\":" + rec_capacity() + "}");
  });
  http.on("/api/record/stop", HTTP_POST, [] {
    if (!need_auth()) return;
    if (control_armed()) return reply(409, "{\"ok\":false,\"msg\":\"disarm first (flash writes stall the control loop)\"}");
    String name;
    bool ok = rec_stop(name);
    reply(ok ? 200 : 409, String("{\"ok\":") + (ok ? "true" : "false") + ",\"name\":" + jstr(name) + "}");
  });
  http.on("/api/logs", HTTP_GET, [] { reply(200, logs_json()); });
  http.on("/api/log", HTTP_GET, [] {
    String name = http.arg("name");
    if (name.indexOf('/') >= 0 || !name.endsWith(".bin")) return reply(400, "{\"ok\":false}");
    File f = LittleFS.open("/logs/" + name, "r");
    if (!f) return reply(404, "{\"ok\":false}");
    if (http.arg("fmt") != "csv") {
      http.streamFile(f, "application/octet-stream");
      f.close();
      return;
    }
    // Stream CSV converted from 64-byte records.
    http.setContentLength(CONTENT_LENGTH_UNKNOWN);
    http.sendHeader("Content-Disposition", "attachment; filename=" + name.substring(0, name.length() - 4) + ".csv");
    http.send(200, "text/csv", "");
    http.sendContent("t_us,state,obs_valid,imu_healthy,sim,exec_us,infer_us,faults,acc_x_g,acc_y_g,acc_z_g,gyro_x,gyro_y,gyro_z,roll,pitch,a_lower,a_upper,q_lower_cmd,q_upper_cmd,replay_idx\n");
    uint8_t r[64];
    String chunk;
    while (f.read(r, 64) == 64) {
      uint32_t t;
      uint16_t ex, inf, fl;
      float v[12];
      memcpy(&t, r, 4); memcpy(&ex, r + 6, 2); memcpy(&inf, r + 8, 2); memcpy(&fl, r + 10, 2); memcpy(v, r + 12, 48);
      char line[256];
      int n = snprintf(line, sizeof line, "%u,%u,%u,%u,%u,%u,%u,%u", (unsigned)t, r[4], r[5] & 1, (r[5] >> 1) & 1,
                       (r[5] >> 2) & 1, ex, inf, fl);
      for (int i = 0; i < 12; ++i) n += snprintf(line + n, sizeof line - n, ",%.5g", v[i]);
      int32_t ri;
      memcpy(&ri, r + 60, 4);
      n += snprintf(line + n, sizeof line - n, ",%d", (int)ri);
      line[n++] = '\n';
      line[n] = 0;
      chunk += line;
      if (chunk.length() > 1800) { http.sendContent(chunk); chunk = ""; }
    }
    if (chunk.length()) http.sendContent(chunk);
    http.sendContent("");
    f.close();
  });
  http.on("/api/log", HTTP_DELETE, [] {
    if (!need_auth() || !need_disarmed()) return;
    String name = http.arg("name");
    if (name.indexOf('/') >= 0) return reply(400, "{\"ok\":false}");
    bool ok = LittleFS.remove("/logs/" + name);
    reply(ok ? 200 : 404, String("{\"ok\":") + (ok ? "true" : "false") + "}");
  });
  // Read-only PWM diagnostics: LEDC duty/frequency registers and the pulse timing measured on the pad
  // itself (input buffer enabled next to the output). Changes no output. ?pins=3,4,10
  http.on("/api/diag/pwm", HTTP_GET, [] {
    Telemetry tl = control_telemetry();
    const char* st = sc::state_name(tl.state);
    if (tl.state != sc::State::DISARMED && tl.state != sc::State::CALIB) return reply(409, "{\"ok\":false,\"msg\":\"only DISARMED or CALIB\"}");
    String arg = http.hasArg("pins") ? http.arg("pins") : String("3,4,10");
    String out = "{\"ok\":true,\"state\":\"" + String(st) + "\",\"pins\":[";
    int n = 0, from = 0;
    while (from <= (int)arg.length() && n < 4) {
      int comma = arg.indexOf(',', from);
      if (comma < 0) comma = arg.length();
      int p = arg.substring(from, comma).toInt();
      from = comma + 1;
      String why;
      if (!pin_usable(p, why) || p < 0) continue;
      bool servo_pin = p == g_cfg.servo_pin[0] || p == g_cfg.servo_pin[1];
      bool ledc = servo_pin && tl.pwm_enabled;
      uint32_t duty = ledc ? ledcRead(p) : 0, freq = ledc ? ledcReadFreq(p) : 0;
      gpio_input_enable((gpio_num_t)p);
      unsigned long hi[2], lo[2];
      for (int k = 0; k < 2; ++k) { hi[k] = pulseIn(p, HIGH, 45000); lo[k] = pulseIn(p, LOW, 45000); }
      int level = digitalRead(p);
      if (n++) out += ",";
      out += "{\"pin\":" + String(p) + ",\"servo_pin\":" + (servo_pin ? "true" : "false") + ",\"ledc\":" +
             (ledc ? "true" : "false") + ",\"duty\":" + duty + ",\"duty_us\":" +
             String(ledc ? duty * (1e6f / g_cfg.pwm_hz) / 16383.f : 0.f, 1) + ",\"freq\":" + freq +
             ",\"hi_us\":[" + hi[0] + "," + hi[1] + "],\"lo_us\":[" + lo[0] + "," + lo[1] + "],\"level\":" + level + "}";
    }
    reply(200, out + "]}");
  });
  http.on("/api/diag/net", HTTP_GET, [] { reply(200, nd_json()); });
  http.on("/api/bench", HTTP_POST, [] {
    if (!need_auth() || !need_disarmed()) return;
    reply(200, bench_run(http.hasArg("iters") ? http.arg("iters").toInt() : 200));
  });
  // IMU replay: upload (multipart field "replay"), validated and loaded into RAM.
  // SHADOW (or RUNNING on mock servos) then reads sample k on its k-th tick.
  http.on("/api/sim/replay", HTTP_POST,
          [] {
            if (!upload_ok) {
              LittleFS.remove("/sim/replay.tmp");
              return reply(upload_msg == "unauthorized" ? 401 : 400, "{\"ok\":false,\"msg\":" + jstr(upload_msg) + "}");
            }
            if (control_armed()) return reply(409, "{\"ok\":false,\"msg\":\"refused while armed\"}");
            LittleFS.remove("/sim/replay.f32");
            LittleFS.rename("/sim/replay.tmp", "/sim/replay.f32");
            String msg;
            bool ok = replay_install("/sim/replay.f32", msg);
            if (!ok) LittleFS.remove("/sim/replay.f32");
            Telemetry t = control_telemetry();
            reply(ok ? 200 : 400, String("{\"ok\":") + (ok ? "true" : "false") + ",\"msg\":" + jstr(msg) +
                                      ",\"samples\":" + (ok ? t.replay_n : 0) + "}");
          },
          upload_replay);
  http.on("/api/sim/replay", HTTP_DELETE, [] {
    if (!need_auth() || !need_disarmed()) return;
    String msg;
    bool ok = replay_clear(msg);
    LittleFS.remove("/sim/replay.f32");
    reply(ok ? 200 : 409, String("{\"ok\":") + (ok ? "true" : "false") + ",\"msg\":" + jstr(msg) + "}");
  });
  http.on("/api/sim/inject", HTTP_POST, [] {
    if (!need_auth()) return;
    if (strcmp(g_cfg.imu_backend, "mock")) return reply(409, "{\"ok\":false,\"msg\":\"only with imu_backend=mock\"}");
    String m = http.arg("fault");
    MockFault f = m == "freeze" ? MockFault::FREEZE : m == "nan" ? MockFault::NAN_ : m == "dropout" ? MockFault::DROPOUT
                : m == "saturate" ? MockFault::SATURATE : m == "hang" ? MockFault::HANG
                : m == "slow" ? MockFault::SLOW : MockFault::NONE;
    mock_imu_inject(f);
    reply(200, "{\"ok\":true,\"fault\":" + jstr(m) + "}");
  });
  // Wi-Fi provisioning: allowed with the token, or from a client on the
  // fallback AP (knowing the AP password proves local physical access).
  http.on("/api/wifi", HTTP_POST, [] {
    if (!via_ap() && !need_auth()) return;
    String ssid = http.arg("ssid"), pass = http.arg("pass");
    if (ssid.isEmpty() || ssid.length() > 32 || pass.length() > 63)
      return reply(400, "{\"ok\":false,\"msg\":\"ssid 1-32 chars, password <= 63\"}");
    wifi_set_creds(ssid, pass);
    reply(200, "{\"ok\":true,\"msg\":\"saved; connecting\"}");
    last_sta_try = 0;
    WiFi.disconnect(false);
    WiFi.begin(ssid.c_str(), pass.c_str());
  });
  http.on("/api/wifi/scan", HTTP_GET, [] {
    if (!via_ap() && !need_auth()) return;
    int n = WiFi.scanNetworks();
    String s = "[";
    for (int i = 0; i < n; ++i) s += String(i ? "," : "") + "{\"ssid\":" + jstr(WiFi.SSID(i)) + ",\"rssi\":" + WiFi.RSSI(i) + ",\"ch\":" + WiFi.channel(i) + "}";
    reply(200, s + "]");
  });
  http.onNotFound([] { reply(404, "{\"ok\":false,\"msg\":\"not found\"}"); });
}

static void ws_event(uint8_t num, WStype_t type, uint8_t* payload, size_t len) {
  if (num >= WEBSOCKETS_SERVER_CLIENT_MAX) return;
  if (type == WStype_DISCONNECTED || type == WStype_CONNECTED) {
    ws_auth[num] = false;
    if (type == WStype_CONNECTED) { String s = status_json(); ws.sendTXT(num, s); }
    return;
  }
  if (type != WStype_TEXT) return;
  String m((const char*)payload, len);
  // Messages: {"auth":"<token>"} once, then "hb" heartbeats; "estop" needs no auth.
  if (m == "estop") { control_estop(); return; }
  if (m.startsWith("{\"auth\":\"")) {
    ws_auth[num] = m.substring(9, m.length() - 2) == token;
    ws.sendTXT(num, ws_auth[num] ? "{\"type\":\"auth\",\"ok\":true}" : "{\"type\":\"auth\",\"ok\":false}");
    if (ws_auth[num]) control_heartbeat();
    return;
  }
  if (m == "hb" && ws_auth[num]) control_heartbeat();
  // Authenticated commands: {"type":"cmd","cmd":...,"ok":...,"msg":...} reply.
  if ((m == "shadow" || m == "stop") && ws_auth[num]) {
    CmdResult r = control_cmd(m == "shadow" ? Cmd::START_SHADOW : Cmd::STOP);
    String j = "{\"type\":\"cmd\",\"cmd\":" + jstr(m) + ",\"ok\":" + (r.ok ? "true" : "false") + ",\"msg\":" + jstr(r.msg) + "}";
    ws.sendTXT(num, j);
  } else if (m == "shadow" || m == "stop") {
    ws.sendTXT(num, "{\"type\":\"cmd\",\"ok\":false,\"msg\":\"unauthorized\"}");
  }
}

// ------------------------------------------------------------------- wifi
static void start_ap() {
  if (ap_on) return;
  String ssid = String("standup-") + WiFi.macAddress().substring(12, 14) + WiFi.macAddress().substring(15, 17);
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(ssid.c_str(), secret_ap_pass().c_str());
  ap_on = true;
  Serial.printf("[net] fallback AP %s at %s (password: serial command 'ap')\n", ssid.c_str(), WiFi.softAPIP().toString().c_str());
}

static void stop_ap() {
  if (!ap_on) return;
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  ap_on = false;
  Serial.println("[net] fallback AP stopped");
}

static void start_services() {
  if (!mdns_on) {
    mdns_on = MDNS.begin(g_cfg.hostname);
    if (mdns_on) {
      MDNS.addService("http", "tcp", 80);
      MDNS.addService("standup", "tcp", 80);
      MDNS.addServiceTxt("standup", "tcp", "fw", FW_VERSION);
    }
  }
  if (!ota_on) {
    ArduinoOTA.setHostname(g_cfg.hostname);
    ArduinoOTA.setPassword(token.c_str());
    ArduinoOTA.setMdnsEnabled(false);  // we own MDNS
    ArduinoOTA.onStart([] { control_set_busy(true); Serial.println("[ota] start"); });
    ArduinoOTA.onEnd([] { Serial.println("[ota] done, rebooting"); });
    ArduinoOTA.onError([](ota_error_t e) { control_set_busy(false); Serial.printf("[ota] error %u\n", e); });
    ArduinoOTA.begin();
    MDNS.enableArduino(3232, true);
    ota_on = true;
  }
}

void net_begin() {
  token = secret_token();
  WiFi.persistent(false);
  WiFi.setHostname(g_cfg.hostname);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // lower latency for telemetry and commands
  String ssid, pass;
  if (wifi_creds(ssid, pass)) {
    Serial.printf("[net] connecting to %s\n", ssid.c_str());
    WiFi.begin(ssid.c_str(), pass.c_str());
    last_sta_try = millis();
  } else {
    Serial.println("[net] no Wi-Fi credentials stored (serial: wifi <ssid> <password>)");
    start_ap();
  }
  WiFi.setAutoReconnect(true);
  routes();
  http.begin();
  ws.begin();
  ws.onEvent(ws_event);
  sta_lost_ms = millis();
}


// Network-loop timing diagnostics (read-only): worst-case duration of each part, loop gaps over 200 ms.
static uint32_t nd_max[5] = {0}, nd_slow = 0, nd_last_slow_ms = 0, nd_prev_end = 0;
static uint8_t nd_last_slow_part = 255;
static void nd_note(uint32_t http_ms, uint32_t ws_ms, uint32_t ota_ms, uint32_t tele_ms, uint32_t gap_ms, uint32_t now) {
  uint32_t v[5] = {http_ms, ws_ms, ota_ms, tele_ms, gap_ms};
  for (int i = 0; i < 5; ++i) if (v[i] > nd_max[i]) nd_max[i] = v[i];
  uint32_t worst = 0; uint8_t part = 4;
  for (int i = 0; i < 4; ++i) if (v[i] > worst) { worst = v[i]; part = i; }
  if (gap_ms > 200 || worst > 200) { ++nd_slow; nd_last_slow_ms = now; nd_last_slow_part = worst > 200 ? part : 4; }
}
static String nd_json() {
  return String("{\"max_http_ms\":") + nd_max[0] + ",\"max_ws_ms\":" + nd_max[1] + ",\"max_ota_ms\":" + nd_max[2] +
         ",\"max_tele_ms\":" + nd_max[3] + ",\"max_gap_ms\":" + nd_max[4] + ",\"slow\":" + nd_slow +
         ",\"last_slow_ms\":" + nd_last_slow_ms + ",\"last_slow_part\":" + nd_last_slow_part +
         ",\"ws_clients\":" + ws.connectedClients() + ",\"max_hb_gap_ms\":" + control_max_hb_gap() + ",\"tele_skipped\":" + ws.skipped + "}";
}
void net_loop() {
  const uint32_t now = millis();
  static wl_status_t prev = WL_IDLE_STATUS;
  wl_status_t st = WiFi.status();
  if (st == WL_CONNECTED && prev != WL_CONNECTED) {
    if (sta_ever) ++reconnects;
    sta_ever = true;
    Serial.printf("[net] connected: %s rssi %d\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());
    stop_ap();
    start_services();
  }
  if (st != WL_CONNECTED && prev == WL_CONNECTED) {
    sta_lost_ms = now;
    Serial.println("[net] Wi-Fi lost; reconnecting");
  }
  prev = st;
  if (st != WL_CONNECTED) {
    String ssid, pass;
    bool have = wifi_creds(ssid, pass);
    if (now - sta_lost_ms > 20000) start_ap();
    if (have && now - last_sta_try > 15000) {
      last_sta_try = now;
      WiFi.disconnect(false);
      WiFi.begin(ssid.c_str(), pass.c_str());
    }
  }
  if (ap_on && !mdns_on) start_services();
  uint32_t t0 = millis();
  http.handleClient();
  uint32_t t1 = millis();
  ws.loop();
  uint32_t t2 = millis();
  // OTA is serviced only while disarmed: an armed robot never starts an update.
  if (ota_on && !control_armed()) ArduinoOTA.handle();
  uint32_t t3 = millis();
  if (g_cfg.telemetry_hz && now - last_tele >= 1000u / g_cfg.telemetry_hz && ws.connectedClients() > 0) {
    last_tele = now;
    String j = tele_json(control_telemetry());
    ws.broadcast_droppable(j);
  }
  uint32_t t4 = millis();
  nd_note(t1 - t0, t2 - t1, t3 - t2, t4 - t3, t4 - nd_prev_end, now);
  nd_prev_end = t4;
  if (reboot_pending && (int32_t)(now - reboot_at) > 0) {
    control_cmd(Cmd::DISARM);
    delay(50);
    ESP.restart();
  }
}
