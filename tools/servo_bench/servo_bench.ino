// Servo identification bench logger (docs/SERVO_SYSID.md). NOT the robot firmware.
//
// UNTESTED ON HARDWARE: written in December 2026, never flashed or run. For a SPARE ESP32-C3 board on the bench, never
// for the robot's board, whose firmware is frozen. Plays sequence.h (src/sysid/make_sequence.py) on one servo and logs
// an AS5600 magnetic angle sensor at 1 kHz. Each segment is buffered in RAM and printed after the motion has ended.
//
// Each 50 Hz pulse is a one-shot from the RMT peripheral, started at a known sample, so its width is exact, sampling is
// not blocked, and the command time is known. A free-running PWM timer would add an unknown delay of 0 to 20 ms.
// t_us is the measured sample time. Fitted latency runs from the START of the pulse, as in the robot's simulator.
#include <Arduino.h>
#include <Wire.h>
#include "sequence.h"

constexpr int kServoPin = 4, kSda = 6, kScl = 7, kCurrentPin = 0, kSupplyPin = 1;
constexpr int kSamples = kFrames * 20;                 // 1 kHz, 20 samples per 20 ms frame
constexpr int kMaxMilliamps = 900;                     // stop: sustained current near stall
constexpr float kMilliampsPerCount = 1.0f, kMillivoltsPerCount = 2.0f;   // SET from the calibration of your sensors

static uint16_t angle_[kSamples], current_[kSamples], supply_[kSamples];
static uint32_t time_[kSamples];

static bool readAngle(uint16_t* out) {                 // AS5600 RAW ANGLE, 12 bit
  Wire.beginTransmission(0x36);
  Wire.write(0x0C);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(0x36, 2) != 2) return false;
  const uint16_t hi = Wire.read(), lo = Wire.read();
  *out = ((hi & 0x0F) << 8) | lo;
  return true;
}

static void pulse(uint16_t us) {
  if (us < kUsMin || us > kUsMax) return;
  static rmt_data_t d;
  d.level0 = 1; d.duration0 = us;                      // 1 tick = 1 us
  d.level1 = 0; d.duration1 = 1;
  rmtWriteAsync(kServoPin, &d, 1);
}

static void stopAll(const char* why) {                 // no further pulses: an analog servo goes limp
  for (;;) { Serial.printf("# STOPPED: %s. Remove servo power.\n", why); delay(2000); }
}

static void hold(uint16_t us, int ms) {
  for (int f = 0; f < ms / 20; ++f) { const uint32_t t0 = micros(); pulse(us); while (micros() - t0 < 20000) {} }
}

static void runSegment(int id) {
  const uint16_t* seq = kSeq[id];
  hold(seq[0], kRestMs);
  int over = 0;
  const uint32_t start = micros();
  for (int k = 0; k < kSamples; ++k) {
    while (micros() - start < (uint32_t)k * 1000) {}
    time_[k] = micros() - start;
    if (k % 20 == 0) pulse(seq[k / 20]);
    if (!readAngle(&angle_[k])) stopAll("angle sensor error");
    current_[k] = analogRead(kCurrentPin);
    supply_[k] = analogRead(kSupplyPin);
    over = current_[k] * kMilliampsPerCount > kMaxMilliamps ? over + 1 : 0;
    if (over > 150) stopAll("current limit for 150 ms");
  }
  hold(seq[kFrames - 1], 40);
  for (int k = 0; k < kSamples; ++k) {
    Serial.printf("%d,%lu,%u,%u,%.0f,%.0f\n", id, (unsigned long)time_[k], seq[k / 20], angle_[k],
                  supply_[k] * kMillivoltsPerCount, current_[k] * kMilliampsPerCount);
  }
  uint32_t late = 0;
  for (int k = 0; k < kSamples; ++k) late = max(late, time_[k] - (uint32_t)(k * 1000UL));
  Serial.printf("# segment %d worst sample delay %lu us\n", id, (unsigned long)late);
}

void setup() {
  Serial.begin(921600);
  if (!rmtInit(kServoPin, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 1000000)) stopAll("RMT init failed");
  Wire.begin(kSda, kScl, 1000000);
}

void loop() {
  for (int b = 0; b < kBlocks; ++b) {
    Serial.printf("# block %d/%d: set %s, close the guard, then send 'g'\n", b + 1, kBlocks, kBlockLabel[b]);
    while (Serial.read() != 'g') delay(10);
    Serial.println("segment,t_us,cmd_us,angle_raw,supply_mv,current_ma");
    for (int s = 0; s < kPerBlock; ++s) runSegment(b * kPerBlock + s);
  }
  Serial.println("# session complete");
  for (;;) delay(1000);
}
