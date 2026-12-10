// Hardware backends: mock IMU/servos for hardware-free testing, MPU-6050 over
// I2C, and LEDC PWM servos. No backend touches a GPIO unless its pins are
// configured, and PWM outputs stay high-impedance until the robot is armed.
#include <Wire.h>

#include "app.h"

// ------------------------------------------------------------------ mock IMU
static volatile MockFault s_fault = MockFault::NONE;
void mock_imu_inject(MockFault f) { s_fault = f; }
MockFault mock_imu_fault() { return s_fault; }

class MockImu : public ImuDriver {
 public:
  bool begin() override { return true; }
  bool physical() const override { return false; }
  const char* name() const override { return "mock"; }
  bool read(sc::ImuSample& s) override {
    MockFault f = s_fault;
    if (f == MockFault::DROPOUT) { s.ok = false; return false; }
    if (f == MockFault::FREEZE && have_) { s = last_; return true; }
    float t = millis() * 1e-3f;
    // Slow synthetic sway: +-0.15 rad roll / pitch with matching gyro, plus noise.
    float roll = 0.15f * sinf(0.5f * t), pitch = 0.10f * sinf(0.31f * t);
    float droll = 0.075f * cosf(0.5f * t), dpitch = 0.031f * cosf(0.31f * t);
    s.acc[0] = -sinf(pitch) * sc::kGravity + noise(0.05f);
    s.acc[1] = sinf(roll) * cosf(pitch) * sc::kGravity + noise(0.05f);
    s.acc[2] = cosf(roll) * cosf(pitch) * sc::kGravity + noise(0.05f);
    s.gyro[0] = droll + 0.01f + noise(0.003f);   // 0.01 rad/s synthetic bias
    s.gyro[1] = dpitch - 0.02f + noise(0.003f);
    s.gyro[2] = noise(0.003f);
    s.temp_c = 25.f;
    s.ok = true;
    if (f == MockFault::NAN_) s.gyro[1] = NAN;
    if (f == MockFault::SATURATE) s.acc[2] = 40 * sc::kGravity;
    last_ = s;
    have_ = true;
    return true;
  }
 private:
  float noise(float a) {
    seed_ ^= seed_ << 13; seed_ ^= seed_ >> 17; seed_ ^= seed_ << 5;
    return a * ((seed_ & 0xFFFF) / 32767.5f - 1.f);
  }
  uint32_t seed_ = 0x1234567;
  sc::ImuSample last_{};
  bool have_ = false;
};

// ---------------------------------------------------------------- MPU-6050
class Mpu6050 : public ImuDriver {
 public:
  bool physical() const override { return true; }
  const char* name() const override { return "mpu6050"; }
  bool begin() override {
    if (g_cfg.i2c_sda < 0 || g_cfg.i2c_scl < 0) return false;
    Wire.begin(g_cfg.i2c_sda, g_cfg.i2c_scl, g_cfg.i2c_hz);
    Wire.setTimeOut(5);
    uint8_t who = 0;
    if (!rd(0x75, &who, 1)) return false;
    who_ = who;
    if (who != 0x68 && who != 0x70 && who != 0x72 && who != 0x98) return false;
    return wr(0x6B, 0x01)     // wake, PLL with X gyro
           && wr(0x1A, 0x03)  // DLPF ~44 Hz
           && wr(0x19, 0x00)  // sample rate = 1 kHz / (1+0)
           && wr(0x1B, 0x10)  // gyro +-1000 dps, 32.8 LSB/(deg/s) (matches sim clamp)
           && wr(0x1C, 0x08); // accel +-4 g, 8192 LSB/g
  }
  bool read(sc::ImuSample& s) override {
    uint8_t b[14];
    if (!rd(0x3B, b, 14)) { s.ok = false; return false; }
    auto v = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
    const float ka = sc::kGravity / 8192.f, kg = (float)(M_PI / 180.0) / 32.8f;
    for (int i = 0; i < 3; ++i) {
      s.acc[i] = v(2 * i) * ka;
      s.gyro[i] = v(8 + 2 * i) * kg;
    }
    s.temp_c = v(6) / 340.f + 36.53f;
    s.ok = true;
    return true;
  }
  uint8_t who_ = 0;
 private:
  bool wr(uint8_t r, uint8_t v) {
    Wire.beginTransmission(g_cfg.imu_addr);
    Wire.write(r);
    Wire.write(v);
    return Wire.endTransmission() == 0;
  }
  bool rd(uint8_t r, uint8_t* b, size_t n) {
    Wire.beginTransmission(g_cfg.imu_addr);
    Wire.write(r);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((int)g_cfg.imu_addr, (int)n) != (int)n) return false;
    for (size_t i = 0; i < n; ++i) b[i] = Wire.read();
    return true;
  }
};

ImuDriver* make_imu(String& status) {
  if (!strcmp(g_cfg.imu_backend, "mock")) {
    status = "SIMULATED (mock IMU)";
    auto* m = new MockImu();
    m->begin();
    return m;
  }
  if (!strcmp(g_cfg.imu_backend, "mpu6050")) {
    auto* m = new Mpu6050();
    if (m->begin()) {
      status = "mpu6050 ok (WHO_AM_I 0x" + String(m->who_, HEX) + ")";
      return m;
    }
    status = (g_cfg.i2c_sda < 0 || g_cfg.i2c_scl < 0) ? "mpu6050 configured but I2C pins unassigned"
                                                       : "mpu6050 not responding";
    delete m;
    return nullptr;
  }
  status = "unavailable (imu_backend=none)";
  return nullptr;
}

// ---------------------------------------------------------------- servos
class MockServo : public ServoDriver {
 public:
  void enable() override { en_ = true; }
  void disable() override { en_ = false; }
  void write_us(int i, float us) override { us_[i] = us; }
  bool physical() const override { return false; }
  bool enabled() const override { return en_; }
  const char* name() const override { return "mock"; }
 private:
  bool en_ = false;
  float us_[2] = {0, 0};
};

class PwmServo : public ServoDriver {
 public:
  bool physical() const override { return true; }
  bool enabled() const override { return en_; }
  const char* name() const override { return "pwm"; }
  void enable() override {
    if (en_) return;
    for (int i = 0; i < 2; ++i) {
      if (g_cfg.servo_pin[i] < 0) continue;
      ledcAttach(g_cfg.servo_pin[i], g_cfg.pwm_hz, kBits);
      ledcWrite(g_cfg.servo_pin[i], 0);  // line low, no pulse until the first write
    }
    en_ = true;
  }
  void disable() override {
    for (int i = 0; i < 2; ++i) {
      if (g_cfg.servo_pin[i] < 0) continue;
      ledcWrite(g_cfg.servo_pin[i], 0);
      ledcDetach(g_cfg.servo_pin[i]);
      pinMode(g_cfg.servo_pin[i], INPUT);  // high-Z: no pulses
    }
    en_ = false;
  }
  void write_us(int i, float us) override {
    if (!en_ || g_cfg.servo_pin[i] < 0) return;
    const float period_us = 1e6f / g_cfg.pwm_hz;
    ledcWrite(g_cfg.servo_pin[i], (uint32_t)(us / period_us * ((1 << kBits) - 1)));
  }
 private:
  static constexpr int kBits = 14;
  bool en_ = false;
};

ServoDriver* make_servo(String& status) {
  if (!strcmp(g_cfg.servo_backend, "mock")) {
    status = "SIMULATED (mock servos, no GPIO output)";
    return new MockServo();
  }
  if (!strcmp(g_cfg.servo_backend, "pwm")) {
    if (g_cfg.servo_pin[0] < 0 || g_cfg.servo_pin[1] < 0) {
      status = "pwm configured but servo pins unassigned";
      return nullptr;
    }
    for (int i = 0; i < 2; ++i) pinMode(g_cfg.servo_pin[i], INPUT);  // high-Z at boot
    status = "pwm (outputs disabled until armed)";
    return new PwmServo();
  }
  status = "unavailable (servo_backend=none)";
  return nullptr;
}
