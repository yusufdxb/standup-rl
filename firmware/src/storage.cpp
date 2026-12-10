// LittleFS storage: policy slots (active / previous / staged), validated
// policy hashes and saved experiment logs. Flash writes stall code execution
// from flash, so every write path here is refused while armed by callers.
#include <LittleFS.h>

#include "app.h"
#include "checksum.h"

static const char* P_ACTIVE = "/policy/active.spol";
static const char* P_PREV = "/policy/previous.spol";
static const char* P_VALID = "/policy/validated.txt";

bool storage_begin() {
  if (!LittleFS.begin(true, "/fs", 10, "storage")) return false;
  if (!LittleFS.exists("/policy")) LittleFS.mkdir("/policy");
  if (!LittleFS.exists("/logs")) LittleFS.mkdir("/logs");
  if (!LittleFS.exists("/sim")) LittleFS.mkdir("/sim");
  return true;
}

size_t fs_free() { return LittleFS.totalBytes() - LittleFS.usedBytes(); }

static uint8_t* read_file(const char* path, size_t& len) {
  File f = LittleFS.open(path, "r");
  if (!f) return nullptr;
  len = f.size();
  if (len == 0 || len > sc::kMaxPolicyBytes) { f.close(); return nullptr; }
  uint8_t* b = (uint8_t*)malloc(len);
  if (b && f.read(b, len) != len) { free(b); b = nullptr; }
  f.close();
  return b;
}

static sc::Policy* load_policy(const char* path, String& msg) {
  size_t len = 0;
  uint8_t* b = read_file(path, len);
  if (!b) { msg = String(path) + ": missing or unreadable"; return nullptr; }
  auto* p = new sc::Policy();
  char err[96];
  if (!p->load(b, len, sc::kContractId, sc::kObsDim, sc::kActDim, err, sizeof err)) {
    msg = String(path) + ": " + err;
    delete p;
    return nullptr;
  }
  msg = String(path) + ": ok";
  return p;
}

static void set_active(sc::Policy* p, String& msg) {
  g_policy_validated = p && policy_is_validated(p->sha());
  sc::Policy* old = nullptr;
  CmdResult r = control_cmd(Cmd::SET_POLICY, 0, 0, p, (void**)&old);
  msg += String("; ") + r.msg;
  delete old;
}

bool policy_load_boot(sc::Policy*& out, String& msg) {
  out = load_policy(P_ACTIVE, msg);
  if (!out && LittleFS.exists(P_PREV)) {
    String m2;
    out = load_policy(P_PREV, m2);
    msg += "; fallback " + m2;
    if (out) {  // promote the previous slot so the state is consistent
      LittleFS.remove(P_ACTIVE);
      LittleFS.rename(P_PREV, P_ACTIVE);
    }
  }
  if (out) set_active(out, msg);
  return out != nullptr;
}

bool policy_install(const char* staged, String& msg) {
  if (control_armed()) { msg = "disarm first"; LittleFS.remove(staged); return false; }
  sc::Policy* p = load_policy(staged, msg);
  if (!p) { LittleFS.remove(staged); return false; }
  int n = 0;
  float err = p->selftest(&n);
  if (n == 0 || !(err < 1e-4f)) {
    msg = "self-test failed: n=" + String(n) + " max_err=" + String(err, 6);
    delete p;
    LittleFS.remove(staged);
    return false;
  }
  if (LittleFS.exists(P_ACTIVE)) {
    LittleFS.remove(P_PREV);
    LittleFS.rename(P_ACTIVE, P_PREV);
  }
  if (!LittleFS.rename(staged, P_ACTIVE)) {
    msg = "rename failed";
    delete p;
    return false;
  }
  msg = "installed sha256 " + String(p->sha());
  set_active(p, msg);
  return true;
}

bool policy_rollback(String& msg) {
  if (control_armed()) { msg = "disarm first"; return false; }
  if (!LittleFS.exists(P_PREV)) { msg = "no previous policy"; return false; }
  sc::Policy* p = load_policy(P_PREV, msg);
  if (!p) return false;
  LittleFS.remove("/policy/swap.spol");
  if (LittleFS.exists(P_ACTIVE)) LittleFS.rename(P_ACTIVE, "/policy/swap.spol");
  LittleFS.rename(P_PREV, P_ACTIVE);
  if (LittleFS.exists("/policy/swap.spol")) LittleFS.rename("/policy/swap.spol", P_PREV);
  msg = "rolled back to sha256 " + String(p->sha());
  set_active(p, msg);
  return true;
}

bool policy_is_validated(const char* sha) {
  File f = LittleFS.open(P_VALID, "r");
  if (!f) return false;
  bool found = false;
  while (f.available() && !found) found = f.readStringUntil('\n').startsWith(sha);
  f.close();
  return found;
}

bool policy_mark_validated(const char* sha) {
  if (policy_is_validated(sha)) return true;
  File f = LittleFS.open(P_VALID, "a");
  if (!f) return false;
  f.printf("%s\n", sha);
  f.close();
  return true;
}

static String file_info(const char* path) {
  size_t len = 0;
  uint8_t* b = read_file(path, len);
  if (!b) return "null";
  char err[96];
  bool ok = sc::Policy::check(b, len, sc::kContractId, sc::kObsDim, sc::kActDim, err, sizeof err);
  char sha[65];
  sc::sha256_hex(b, len, sha);
  char name[25] = {0};
  uint32_t ver = 0;
  if (len >= sizeof(sc::PolicyHeader)) {
    memcpy(name, ((sc::PolicyHeader*)b)->name, 24);
    ver = ((sc::PolicyHeader*)b)->policy_version;
  }
  free(b);
  return String("{\"name\":\"") + name + "\",\"version\":" + ver + ",\"sha256\":\"" + sha + "\",\"bytes\":" + len +
         ",\"valid\":" + (ok ? "true" : "false") + ",\"validated\":" + (policy_is_validated(sha) ? "true" : "false") +
         (ok ? String("") : String(",\"error\":\"") + err + "\"") + "}";
}

String policy_files_json() {
  return String("{\"active\":") + file_info(P_ACTIVE) + ",\"previous\":" + file_info(P_PREV) + "}";
}

bool log_save(const uint8_t* data, size_t len, String& name) {
  if (len + 8192 > fs_free()) return false;
  int idx = 0;
  File d = LittleFS.open("/logs");
  for (File f = d.openNextFile(); f; f = d.openNextFile()) {
    int n = atoi(f.name() + 4);  // run_0001.bin
    if (n >= idx) idx = n + 1;
  }
  char path[32];
  snprintf(path, sizeof path, "/logs/run_%04d.bin", idx);
  File f = LittleFS.open(path, "w");
  if (!f) return false;
  bool ok = f.write(data, len) == len;
  f.close();
  name = path + 6;
  return ok;
}

String logs_json() {
  String s = "[";
  File d = LittleFS.open("/logs");
  bool first = true;
  for (File f = d.openNextFile(); f; f = d.openNextFile()) {
    s += String(first ? "" : ",") + "{\"name\":\"" + f.name() + "\",\"bytes\":" + f.size() + "}";
    first = false;
  }
  return s + "]";
}
