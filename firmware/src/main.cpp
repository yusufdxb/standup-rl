// Standup C3 R3d firmware entry point.
// Boot order keeps actuators safe: configuration -> hardware backends with
// outputs disabled -> control task (DISARMED) -> storage/policy -> network.
#include <esp_ota_ops.h>

#include "app.h"

void setup() {
  Serial.setTxBufferSize(4096);  // HWCDC default (256 B) drops long JSON replies
  Serial.setTxTimeoutMs(200);
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 1500) delay(10);
  Serial.printf("\n[boot] Standup C3 R3d firmware %s (%s) reset_reason=%d\n", FW_VERSION, FW_SEMVER,
                (int)esp_reset_reason());
  if (!config_load()) Serial.println("[cfg] no stored config; defaults (all hardware unassigned)");
  boot_history_record((int)esp_reset_reason());  // last 8 reset reasons in NVS (reported in /api/status)
  control_start();
  if (control_boot_faults()) Serial.printf("[safety] boot faults latched: 0x%x\n", (unsigned)control_boot_faults());
  if (!storage_begin()) Serial.println("[fs] LittleFS mount failed");
  sc::Policy* p = nullptr;
  String msg;
  policy_load_boot(p, msg);
  Serial.printf("[policy] %s\n", msg.c_str());
  net_begin();
  Serial.println("[boot] ready (DISARMED). Type 'help'.");
}

void loop() {
  console_loop();
  net_loop();
  delay(1);
}
