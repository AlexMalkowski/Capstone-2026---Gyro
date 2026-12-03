#include <Wire.h>

// ============================================================
// MPU6050 driver
// ============================================================

// ---------- Register addresses ----------
static const uint8_t REG_GYRO_CONFIG  = 0x1B;
static const uint8_t REG_ACCEL_CONFIG = 0x1C;
static const uint8_t REG_SENSOR_START = 0x3B;  // ACCEL_XOUT_H, start of the burst block
static const uint8_t REG_PWR_MGMT_1   = 0x6B;

// ---------- Burst read layout: accel XYZ, temp, gyro XYZ ----------
static const uint8_t BYTES_PER_VALUE  = 2;  // 16-bit, big-endian
static const uint8_t VALUES_PER_BURST = 7;  // ax, ay, az, temp, gx, gy, gz
static const uint8_t SENSOR_BURST_LEN = VALUES_PER_BURST * BYTES_PER_VALUE;  // 14

// ---------- Full-scale range settings ----------
// Each enum value is the 2-bit field written to the config register AND the
// index into the matching lookup table below, so the scale factor can never
// disagree with what was sent to the sensor.
enum AccelRange : uint8_t { ACCEL_2G = 0, ACCEL_4G = 1, ACCEL_8G = 2, ACCEL_16G = 3 };
enum GyroRange  : uint8_t { GYRO_250DPS = 0, GYRO_500DPS = 1, GYRO_1000DPS = 2, GYRO_2000DPS = 3 };

static const uint8_t RANGE_SHIFT = 3;  // AFS_SEL / FS_SEL live in bits 4:3 of their registers

static const float ACCEL_LSB_PER_G[4]  = {16384.0f, 8192.0f, 4096.0f, 2048.0f};
static const float GYRO_LSB_PER_DPS[4] = {131.0f, 65.5f, 32.8f, 16.4f};

// ---------- Temperature (fixed scaling, no range setting) ----------
// degC = raw / TEMP_LSB_PER_C + TEMP_OFFSET_C
static const float TEMP_LSB_PER_C = 340.0f;
static const float TEMP_OFFSET_C  = 36.53f;

// ---------- Gyro calibration ----------
static const uint16_t GYRO_CAL_SAMPLES  = 500;
static const uint8_t  GYRO_CAL_DELAY_MS = 2;  // 500 samples * 2 ms = ~1 s, sensor must be still

// ---------- Data structures ----------
struct IMUSensor {
  uint8_t    chip_address;
  AccelRange accel_range;
  GyroRange  gyro_range;
  float accel_lsb_per_g;                         // filled in by MPUConfig from the lookup table
  float gyro_lsb_per_dps;                        // filled in by MPUConfig from the lookup table
  float gyro_bias_x, gyro_bias_y, gyro_bias_z;   // deg/s, filled in by calibrateGyro
  float axg, ayg, azg;                           // g
  float gxd, gyd, gzd;                           // deg/s, bias-corrected
  float temp_c;                                  // degC
};

struct IMURaw {
  int16_t ax, ay, az, t, gx, gy, gz;
};

IMUSensor MPU6050_1 = {0x68, ACCEL_2G, GYRO_2000DPS};  // remaining fields zero-initialized

// ---------- Low-level helpers ----------
static void writeReg(TwoWire* wire, uint8_t addr, uint8_t reg, uint8_t val) {
  wire->beginTransmission(addr);
  wire->write(reg);
  wire->write(val);
  wire->endTransmission(true);
}

static int16_t read16(TwoWire* wire) {
  uint8_t hi = wire->read();  // separate statements guarantee byte order
  uint8_t lo = wire->read();
  return (int16_t)((hi << 8) | lo);
}

// Burst-reads the full block into raw counts. Returns false on any bus error.
static bool readRaw(IMUSensor* sensor, TwoWire* wire, IMURaw* raw) {
  wire->beginTransmission(sensor->chip_address);
  wire->write(REG_SENSOR_START);
  if (wire->endTransmission(false) != 0) return false;  // false = repeated start

  uint8_t got = wire->requestFrom(sensor->chip_address, SENSOR_BURST_LEN, (uint8_t)true);
  if (got != SENSOR_BURST_LEN) return false;

  raw->ax = read16(wire);
  raw->ay = read16(wire);
  raw->az = read16(wire);
  raw->t  = read16(wire);
  raw->gx = read16(wire);
  raw->gy = read16(wire);
  raw->gz = read16(wire);
  return true;
}

// ---------- Public functions ----------
// Set sensor->accel_range / gyro_range before calling; scale factors follow automatically.
void MPUConfig(IMUSensor* sensor, TwoWire* wire) {
  writeReg(wire, sensor->chip_address, REG_PWR_MGMT_1, 0x00);  // wake up
  writeReg(wire, sensor->chip_address, REG_GYRO_CONFIG,  (uint8_t)(sensor->gyro_range  << RANGE_SHIFT));
  writeReg(wire, sensor->chip_address, REG_ACCEL_CONFIG, (uint8_t)(sensor->accel_range << RANGE_SHIFT));

  sensor->gyro_lsb_per_dps = GYRO_LSB_PER_DPS[sensor->gyro_range];
  sensor->accel_lsb_per_g  = ACCEL_LSB_PER_G[sensor->accel_range];
}

// Averages gyro output while the sensor is stationary and stores it as the bias.
// Call after MPUConfig (needs the scale factor). Returns false if a read fails.
bool calibrateGyro(IMUSensor* sensor, TwoWire* wire, uint16_t samples) {
  int32_t sx = 0, sy = 0, sz = 0;
  IMURaw raw;

  for (uint16_t i = 0; i < samples; i++) {
    if (!readRaw(sensor, wire, &raw)) return false;
    sx += raw.gx;
    sy += raw.gy;
    sz += raw.gz;
    delay(GYRO_CAL_DELAY_MS);
  }

  // Stored in deg/s so the bias stays valid if you later change the gyro range
  sensor->gyro_bias_x = ((float)sx / samples) / sensor->gyro_lsb_per_dps;
  sensor->gyro_bias_y = ((float)sy / samples) / sensor->gyro_lsb_per_dps;
  sensor->gyro_bias_z = ((float)sz / samples) / sensor->gyro_lsb_per_dps;
  return true;
}

bool readSensor(IMUSensor* sensor, TwoWire* wire) {
  IMURaw raw;
  if (!readRaw(sensor, wire, &raw)) return false;

  sensor->axg = raw.ax / sensor->accel_lsb_per_g;
  sensor->ayg = raw.ay / sensor->accel_lsb_per_g;
  sensor->azg = raw.az / sensor->accel_lsb_per_g;

  sensor->temp_c = raw.t / TEMP_LSB_PER_C + TEMP_OFFSET_C;

  sensor->gxd = raw.gx / sensor->gyro_lsb_per_dps - sensor->gyro_bias_x;
  sensor->gyd = raw.gy / sensor->gyro_lsb_per_dps - sensor->gyro_bias_y;
  sensor->gzd = raw.gz / sensor->gyro_lsb_per_dps - sensor->gyro_bias_z;
  return true;
}

// ---------- Sketch ----------
void setup() {
  Serial.begin(115200);
  Wire2.begin();  // once per bus, not per sensor
  Wire2.setClock(400000);

  MPUConfig(&MPU6050_1, &Wire2);
  delay(100);  // let the gyro settle after wake-up

  Serial.println("Calibrating gyro, keep the sensor still...");
  if (!calibrateGyro(&MPU6050_1, &Wire2, GYRO_CAL_SAMPLES)) {
    Serial.println("Gyro calibration failed (I2C read error)");
  }
}

void loop() {
  if (readSensor(&MPU6050_1, &Wire2)) {
    Serial.print(MPU6050_1.gxd); Serial.print('\t');
    Serial.print(MPU6050_1.gyd); Serial.print('\t');
    Serial.println(MPU6050_1.gzd);
  }
}