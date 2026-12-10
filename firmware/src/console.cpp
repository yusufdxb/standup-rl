// USB serial console: provisioning and recovery path that works without Wi-Fi.
// Machine replies are single lines prefixed with "@" followed by JSON.
#include <ArduinoJson.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <WiFi.h>

#include "app.h"

static String line;

static void out(const String& json) {
  Serial.print('@');
  Serial.println(json);
}

static void help() {
  Serial.println(
      "commands: status | net | token | ap | scan | wifi <ssid> <password> | wifi-clear | config | "
      "config-set <json> | disarm | shadow | stop | arm-test | bench [iters] | policy | reboot | rotate-token | factory-reset\n"
      "JSON form: {\"cmd\":\"wifi\",\"ssid\":\"...\",\"pass\":\"...\"}");
}

static void exec(String l) {
  l.trim();
  if (l.isEmpty()) return;
  String cmd = l, a1, a2;
  if (l.startsWith("{")) {
    JsonDocument d;
    if (deserializeJson(d, l)) return out("{\"ok\":false,\"msg\":\"bad json\"}");
    cmd = d["cmd"] | "";
    a1 = d["ssid"] | (d["arg"] | "");
    a2 = d["pass"] | "";
    if (cmd == "config-set") a1 = d["config"].as<String>();
  } else {
    int s = l.indexOf(' ');
    if (s > 0) {
      cmd = l.substring(0, s);
      String rest = l.substring(s + 1);
      if (cmd == "wifi") {
        int s2 = rest.lastIndexOf(' ');
        a1 = s2 > 0 ? rest.substring(0, s2) : rest;
        a2 = s2 > 0 ? rest.substring(s2 + 1) : "";
      } else {
        a1 = rest;
      }
    }
  }
  if (cmd == "help") return help();
  if (cmd == "status") return out(status_json());
  if (cmd == "net") return out(net_status_json());
  if (cmd == "token") return out("{\"token\":\"" + secret_token() + "\"}");
  if (cmd == "ap") return out("{\"ap_password\":\"" + secret_ap_pass() + "\"}");
  if (cmd == "rotate-token") {
    secret_regenerate(true, false);
    return out("{\"ok\":true,\"msg\":\"token rotated; reboot to apply to OTA\",\"token\":\"" + secret_token() + "\"}");
  }
  if (cmd == "wifi") {
    if (a1.isEmpty() || a1.length() > 32 || a2.length() > 63) return out("{\"ok\":false,\"msg\":\"usage\"}");
    wifi_set_creds(a1, a2);
    WiFi.disconnect(false);
    WiFi.begin(a1.c_str(), a2.c_str());
    return out("{\"ok\":true,\"msg\":\"saved; connecting\"}");
  }
  if (cmd == "scan") {
    int n = WiFi.scanNetworks();
    JsonDocument d;
    for (int i = 0; i < n; ++i) {
      JsonObject o = d.add<JsonObject>();
      o["ssid"] = WiFi.SSID(i);
      o["rssi"] = WiFi.RSSI(i);
      o["ch"] = WiFi.channel(i);
      o["open"] = WiFi.encryptionType(i) == WIFI_AUTH_OPEN;
    }
    String s;
    serializeJson(d, s);
    return out(s);
  }
  if (cmd == "wifi-clear") { wifi_clear_creds(); return out("{\"ok\":true}"); }
  if (cmd == "config") return out(config_json(true));
  if (cmd == "config-set") {
    if (control_armed()) return out("{\"ok\":false,\"msg\":\"disarm first\"}");
    String err;
    bool rb;
    if (!config_patch(a1.c_str(), err, rb)) {
      JsonDocument d;
      d["ok"] = false;
      d["msg"] = err;
      String s;
      serializeJson(d, s);
      return out(s);
    }
    control_cmd(Cmd::APPLY_CONFIG);
    return out(String("{\"ok\":true,\"reboot_required\":") + (rb ? "true" : "false") + "}");
  }
  if (cmd == "disarm") {
    control_estop();
    CmdResult r = control_cmd(Cmd::DISARM);
    return out(String("{\"ok\":") + (r.ok ? "true" : "false") + "}");
  }
  // Shadow inference over USB (physical access is the console's authentication, as for config-set).
  if (cmd == "shadow" || cmd == "stop") {
    CmdResult r = control_cmd(cmd == "shadow" ? Cmd::START_SHADOW : Cmd::STOP);
    JsonDocument d;
    d["ok"] = r.ok;
    d["msg"] = r.msg;
    String s;
    serializeJson(d, s);
    return out(s);
  }
  if (cmd == "policy") {
    String p;
    control_policy_info(p);
    return out("{\"active\":" + p + ",\"files\":" + policy_files_json() + "}");
  }
  if (cmd == "bench") {
    if (control_armed()) return out("{\"ok\":false,\"msg\":\"disarm first\"}");
    return out(bench_run(a1.length() ? a1.toInt() : 200));
  }
  if (cmd == "reboot") {
    if (control_armed()) return out("{\"ok\":false,\"msg\":\"disarm first\"}");
    out("{\"ok\":true}");
    Serial.flush();
    delay(100);
    ESP.restart();
  }
  if (cmd == "factory-reset") {
    if (control_armed()) return out("{\"ok\":false,\"msg\":\"disarm first\"}");
    for (const char* ns : {"cfg", "wifi", "sec"}) {
      Preferences p;
      p.begin(ns, false);
      p.clear();
      p.end();
    }
    LittleFS.format();
    out("{\"ok\":true,\"msg\":\"NVS config, Wi-Fi, secrets and filesystem erased; rebooting\"}");
    Serial.flush();
    delay(100);
    ESP.restart();
  }
  out("{\"ok\":false,\"msg\":\"unknown command (help)\"}");
}

void console_loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (line.length()) exec(line);
      line = "";
    } else if (line.length() < 600) {
      line += c;
    }
  }
}
