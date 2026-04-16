#include <Wire.h>

// MPU6050 registers
static const uint8_t MPU_ADDR = 0x68;
static const uint8_t REG_PWR_MGMT_1 = 0x6B;
static const uint8_t REG_ACCEL_XOUT_H = 0x3B;

// If your ESP32 board supports USB CDC, Serial works over USB.
// Otherwise use the UART pins to a USB-TTL adapter.

struct ImuRaw {
  int16_t ax, ay, az;
  int16_t gx, gy, gz;
  int16_t temp;
};

static bool i2cReadBytes(uint8_t addr, uint8_t reg, uint8_t *buf, size_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  size_t n = Wire.requestFrom((int)addr, (int)len, (int)true);
  if (n != len) return false;
  for (size_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

static bool readMpu(ImuRaw &out) {
  uint8_t b[14];
  if (!i2cReadBytes(MPU_ADDR, REG_ACCEL_XOUT_H, b, sizeof(b))) return false;
  out.ax = (int16_t)((b[0] << 8) | b[1]);
  out.ay = (int16_t)((b[2] << 8) | b[3]);
  out.az = (int16_t)((b[4] << 8) | b[5]);
  out.temp = (int16_t)((b[6] << 8) | b[7]);
  out.gx = (int16_t)((b[8] << 8) | b[9]);
  out.gy = (int16_t)((b[10] << 8) | b[11]);
  out.gz = (int16_t)((b[12] << 8) | b[13]);
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(200);

  // ESP32 default I2C pins are often SDA=21, SCL=22, but it depends on board.
  Wire.begin();
  Wire.setClock(400000);

  // Wake up MPU6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_PWR_MGMT_1);
  Wire.write(0x00);
  Wire.endTransmission(true);

  Serial.println("{\"type\":\"status\",\"ok\":true,\"msg\":\"esp32_mpu6050 started\"}");
}

void loop() {
  static uint32_t lastMs = 0;
  const uint32_t now = millis();
  if (now - lastMs < 10) return; // ~100 Hz
  lastMs = now;

  ImuRaw r;
  if (!readMpu(r)) {
    Serial.println("{\"type\":\"status\",\"ok\":false,\"msg\":\"mpu_read_failed\"}");
    delay(200);
    return;
  }

  // Output newline-delimited JSON (easy to parse in Python)
  Serial.print("{\"type\":\"imu\",\"ms\":");
  Serial.print((unsigned long)now);
  Serial.print(",\"ax\":"); Serial.print(r.ax);
  Serial.print(",\"ay\":"); Serial.print(r.ay);
  Serial.print(",\"az\":"); Serial.print(r.az);
  Serial.print(",\"gx\":"); Serial.print(r.gx);
  Serial.print(",\"gy\":"); Serial.print(r.gy);
  Serial.print(",\"gz\":"); Serial.print(r.gz);
  Serial.println("}");
}

