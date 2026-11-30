#include <Arduino.h>
#include <Wire.h>

constexpr uint8_t pressureAddress = 0x76;

bool pressureCommand(uint8_t command) {
  Wire.beginTransmission(pressureAddress);
  Wire.write(command);
  return Wire.endTransmission() == 0;
}

bool pressureRead(uint8_t command, uint8_t length, uint32_t &value) {
  if (!pressureCommand(command) || Wire.requestFrom(pressureAddress, length) != length) {
    return false;
  }
  value = 0;
  for (uint8_t i = 0; i < length; ++i) {
    value = (value << 8) | Wire.read();
  }
  return true;
}

enum class OutputMode { scan, imu, depth };
OutputMode stream = OutputMode::scan;
uint32_t lastRequest = 0;
uint32_t nextSample = 0;
bool sendVersion = false;
bool havePressureProm = false;
double surfaceKpa = 0;

void updateStream() {
  static char command[16];
  static size_t length = 0;
  static bool receiving = false;
  while (Serial.available()) {
    const char byte = Serial.read();
    if (byte == '@') {
      receiving = true;
      length = 0;
    } else if (receiving && byte == '\n') {
      command[length] = '\0';
      OutputMode requested = OutputMode::scan;
      if (strcmp(command, "I2C-IMU") == 0) requested = OutputMode::imu;
      if (strcmp(command, "I2C-DEPTH") == 0) requested = OutputMode::depth;
      if (requested != OutputMode::scan) {
        if (stream != requested) {
          nextSample = millis();
          sendVersion = true;
          surfaceKpa = 0;
          havePressureProm = false;
          Wire.setClock(requested == OutputMode::depth ? 50000 : 100000);
        }
        stream = requested;
        lastRequest = millis();
      }
      receiving = false;
    } else if (receiving && length < sizeof(command) - 1) {
      command[length++] = byte;
    } else {
      receiving = false;
    }
  }
  if (stream != OutputMode::scan && millis() - lastRequest > 3000) {
    stream = OutputMode::scan;
    Wire.setClock(100000);
    nextSample = millis();
  }
}

void sendImuFrame(uint8_t reg, const uint8_t *payload, uint8_t size) {
  uint8_t frame[23] = {0x7E, 0x23, static_cast<uint8_t>(size + 5), reg};
  memcpy(frame + 4, payload, size);
  uint8_t checksum = 0;
  for (uint8_t i = 0; i < size + 4; ++i) checksum += frame[i];
  frame[size + 4] = checksum;
  Serial.write(frame, size + 5);
}

bool readImu(uint8_t reg, uint8_t *buffer, uint8_t size) {
  constexpr uint8_t address = 0x23;
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission() != 0 || Wire.requestFrom(address, size) != size) return false;
  for (uint8_t i = 0; i < size; ++i) buffer[i] = Wire.read();
  return true;
}

void sampleImu() {
  uint8_t raw[18], attitude[28], version[3];
  if (!readImu(0x04, raw, sizeof(raw))) return;
  if (sendVersion && readImu(0x01, version, sizeof(version))) {
    sendImuFrame(0x01, version, sizeof(version));
    sendVersion = false;
  }
  if (readImu(0x16, attitude, sizeof(attitude))) {
    sendImuFrame(0x16, attitude, 16);
    sendImuFrame(0x26, attitude + 16, 12);
  }
  sendImuFrame(0x04, raw, sizeof(raw));
}

bool validProm(const uint32_t *prom) {
  uint16_t remainder = 0;
  for (uint8_t i = 0; i < 16; ++i) {
    uint32_t word = i < 14 ? prom[i / 2] : 0;
    if (i == 0) word &= 0x0FFF;
    remainder ^= (i % 2 ? word : word >> 8) & 0xFF;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      remainder = (remainder << 1) ^ (remainder & 0x8000 ? 0x3000 : 0);
    }
  }
  return (remainder >> 12) == (prom[0] >> 12);
}

void sendDepth(const uint32_t *c, uint32_t d1, uint32_t d2) {
  if (!validProm(c) || d1 == 0 || d2 == 0) return;
  // 02BA compensation, matching the connected module's direct I2C readings.
  const double dt = d2 - c[5] * 256.0;
  double temp = 2000 + dt * c[6] / 8388608.0;
  double off = c[2] * 131072.0 + c[4] * dt / 64;
  double sens = c[1] * 65536.0 + c[3] * dt / 128;
  if (temp < 2000) {
    const double cold = (temp - 2000) * (temp - 2000);
    temp -= 11 * dt * dt / 34359738368.0;
    off -= 31 * cold / 8;
    sens -= 63 * cold / 32;
  }
  const double kpa = (d1 * sens / 2097152.0 - off) / 32768000.0;
  if (surfaceKpa == 0) surfaceKpa = kpa;
  const double depth = (kpa - surfaceKpa) * 1000 / (1025 * 9.80665);
  Serial.printf("Temperature:%.3f,Pressure:%.5f kPa,Deep:%.4f m\r\n",
                temp / 100, kpa, depth);
}

void samplePressure(bool telemetry = false) {
  static uint32_t cachedProm[7];
  uint32_t prom[7];
  if (telemetry && havePressureProm) {
    memcpy(prom, cachedProm, sizeof(prom));
  } else {
    if (!pressureCommand(0x1E)) return;
    delay(5);
    for (uint8_t i = 0; i < 7; ++i) {
      if (!pressureRead(0xA0 + 2 * i, 2, prom[i])) {
        if (!telemetry) Serial.println("Pressure PROM read failed");
        return;
      }
    }
    if (telemetry) {
      if (!validProm(prom)) return;
      memcpy(cachedProm, prom, sizeof(prom));
      havePressureProm = true;
    }
  }
  uint32_t d1, d2;
  if (!pressureCommand(0x48)) return;
  delay(12);
  if (!pressureRead(0x00, 3, d1) || !pressureCommand(0x58)) return;
  delay(12);
  if (!pressureRead(0x00, 3, d2)) return;
  if (telemetry) {
    sendDepth(prom, d1, d2);
    return;
  }
  Serial.print("MS5837");
  for (uint32_t word : prom) Serial.printf(" %lu", static_cast<unsigned long>(word));
  Serial.printf(" %lu %lu\n", static_cast<unsigned long>(d1), static_cast<unsigned long>(d2));
}

void setup() {
  Serial.begin(115200);
  Wire.begin(8, 9, 100000);
  Wire.setTimeOut(20);
}

void loop() {
  updateStream();
  const uint32_t now = millis();
  if (static_cast<int32_t>(now - nextSample) < 0) {
    delay(1);
    return;
  }
  if (stream == OutputMode::imu) {
    nextSample = now + 20;
    sampleImu();
    return;
  }
  if (stream == OutputMode::depth) {
    nextSample = now + 200;
    samplePressure(true);
    return;
  }
  nextSample = now + 2000;
  Serial.println("I2C scan SDA=GPIO8 SCL=GPIO9");
  unsigned found = 0;
  for (uint8_t address = 0x08; address <= 0x77; ++address) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() != 0) {
      continue;
    }
    ++found;
    Serial.printf("ACK 0x%02X\n", address);
    if (address == pressureAddress) samplePressure();
    if (address == 0x68 || address == 0x69) {
      Wire.beginTransmission(address);
      Wire.write(0x75);
      if (Wire.endTransmission(false) == 0 &&
          Wire.requestFrom(address, static_cast<uint8_t>(1)) == 1) {
        Serial.printf("WHO_AM_I=0x%02X\n", Wire.read());
      } else {
        Serial.println("WHO_AM_I read failed");
      }
    }
  }
  Serial.printf("Devices: %u\n", found);
}
