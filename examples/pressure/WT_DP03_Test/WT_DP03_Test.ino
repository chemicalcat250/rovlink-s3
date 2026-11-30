// ESP32-S3 + WT-DP03 / WTMS5837-02BA（2 bar），Arduino 草图。
// 红线接 3.3 V，黑线接 GND，绿线 SDA 接 GPIO8，黄线 SCL 接 GPIO9。
// SDA、SCL 使用 ESP32-S3 的内部上拉。串口 115200，入水前发送 z 归零。

#include <Arduino.h>
#include <driver/gpio.h>

constexpr gpio_num_t SDA_PIN = GPIO_NUM_8;
constexpr gpio_num_t SCL_PIN = GPIO_NUM_9;
constexpr uint8_t SENSOR_ADDRESS = 0x76;
constexpr uint32_t HALF_CLOCK_US = 10;
constexpr uint32_t CLOCK_TIMEOUT_US = 5000;
constexpr size_t PROM_WORDS = 7;
constexpr int ZERO_SAMPLES = 8;

enum class I2cResult { Ok, NoAck, ClockTimeout, DataLow };

struct Sample {
  uint32_t d1;
  uint32_t d2;
  double pressureKpa;
  double temperatureC;
};

// 显式声明使用自定义类型的函数，供 Arduino 草图预处理使用。
I2cResult startI2c();
I2cResult stopI2c();
I2cResult writeByte(uint8_t value);
I2cResult readByte(bool ack, uint8_t &value);
bool checkI2c(I2cResult result, const char *stage, uint8_t command, const char *step);
Sample compensate02BA(const uint16_t *words, uint32_t d1, uint32_t d2);
bool readSample(Sample &sample);

uint16_t prom[PROM_WORDS] = {};
bool sensorReady = false;
bool surfaceZeroed = false;
double surfaceKpa = 101.325;  // 归零前以标准大气压估算水深。

void releaseBus() {
  gpio_set_level(SDA_PIN, 1);
  gpio_set_level(SCL_PIN, 1);
}

bool initBus() {
  releaseBus();  // 先把输出锁存器置高，启用开漏后两根引脚即为释放状态。
  gpio_config_t config = {};
  config.pin_bit_mask = (1ULL << SDA_PIN) | (1ULL << SCL_PIN);
  config.mode = GPIO_MODE_INPUT_OUTPUT_OD;
  config.pull_up_en = GPIO_PULLUP_ENABLE;
  config.pull_down_en = GPIO_PULLDOWN_DISABLE;
  config.intr_type = GPIO_INTR_DISABLE;

  const esp_err_t result = gpio_config(&config);
  if (result != ESP_OK) {
    Serial.printf("[错误] GPIO 开漏配置失败，错误码 %d。\n", result);
    return false;
  }

  delay(2);
  const bool sdaHigh = gpio_get_level(SDA_PIN);
  const bool sclHigh = gpio_get_level(SCL_PIN);
  if (!sdaHigh || !sclHigh) {
    Serial.printf("[错误] 已启用内部上拉，总线未空闲，SDA(GPIO8)=%s，SCL(GPIO9)=%s。\n",
                  sdaHigh ? "高" : "低", sclHigh ? "高" : "低");
    Serial.println("[提示] 测量低电平线路的空闲电压，检查传感器供电、共地和接线。");
    return false;
  }

  Serial.println("[I²C] 总线空闲，SDA 和 SCL 均为高。");
  return true;
}

bool raiseClock() {
  gpio_set_level(SCL_PIN, 1);
  const uint32_t started = micros();
  while (!gpio_get_level(SCL_PIN)) {
    if (micros() - started >= CLOCK_TIMEOUT_US) return false;
  }
  delayMicroseconds(HALF_CLOCK_US);
  return true;
}

I2cResult startI2c() {
  gpio_set_level(SDA_PIN, 1);
  delayMicroseconds(HALF_CLOCK_US);
  if (!raiseClock()) return I2cResult::ClockTimeout;
  if (!gpio_get_level(SDA_PIN)) return I2cResult::DataLow;
  gpio_set_level(SDA_PIN, 0);
  delayMicroseconds(HALF_CLOCK_US);
  gpio_set_level(SCL_PIN, 0);
  return I2cResult::Ok;
}

I2cResult stopI2c() {
  gpio_set_level(SDA_PIN, 0);
  delayMicroseconds(HALF_CLOCK_US);
  if (!raiseClock()) return I2cResult::ClockTimeout;
  gpio_set_level(SDA_PIN, 1);
  delayMicroseconds(HALF_CLOCK_US);
  return gpio_get_level(SDA_PIN) ? I2cResult::Ok : I2cResult::DataLow;
}

int transferBit(bool releaseData) {
  gpio_set_level(SDA_PIN, releaseData);
  delayMicroseconds(HALF_CLOCK_US);
  if (!raiseClock()) return -1;
  const int bit = gpio_get_level(SDA_PIN);
  gpio_set_level(SCL_PIN, 0);
  return bit;
}

I2cResult writeByte(uint8_t value) {
  for (uint8_t mask = 0x80; mask != 0; mask >>= 1) {
    if (transferBit((value & mask) != 0) < 0) return I2cResult::ClockTimeout;
  }
  const int ack = transferBit(true);
  if (ack < 0) return I2cResult::ClockTimeout;
  return ack == 0 ? I2cResult::Ok : I2cResult::NoAck;
}

I2cResult readByte(bool ack, uint8_t &value) {
  value = 0;
  for (int i = 0; i < 8; ++i) {
    const int bit = transferBit(true);
    if (bit < 0) return I2cResult::ClockTimeout;
    value = (value << 1) | bit;
  }
  return transferBit(!ack) < 0 ? I2cResult::ClockTimeout : I2cResult::Ok;
}

bool checkI2c(I2cResult result, const char *stage, uint8_t command, const char *step) {
  if (result == I2cResult::Ok) return true;

  const char *reason = "SDA 被拉低";
  if (result == I2cResult::NoAck) {
    stopI2c();
    reason = "未应答（NACK）";
  } else if (result == I2cResult::ClockTimeout) {
    reason = "等待 SCL 升高超时";
  }
  releaseBus();
  Serial.printf("[错误] %s，命令 0x%02X，%s %s。\n",
                stage, unsigned(command), step, reason);
  return false;
}

bool writeCommand(const char *stage, uint8_t command, bool sendStop) {
  return checkI2c(startI2c(), stage, command, "起始") &&
         checkI2c(writeByte(SENSOR_ADDRESS << 1), stage, command, "写地址 0x76") &&
         checkI2c(writeByte(command), stage, command, "写入命令") &&
         (!sendStop || checkI2c(stopI2c(), stage, command, "停止"));
}

bool readValue(const char *stage, uint8_t command, size_t count, uint32_t &value) {
  if (!checkI2c(startI2c(), stage, command, "读起始") ||
      !checkI2c(writeByte((SENSOR_ADDRESS << 1) | 1), stage, command, "读地址 0x76")) {
    return false;
  }

  uint32_t result = 0;
  for (size_t i = 0; i < count; ++i) {
    uint8_t byte;
    if (!checkI2c(readByte(i + 1 < count, byte), stage, command, "读取数据")) return false;
    result = (result << 8) | byte;
  }
  if (!checkI2c(stopI2c(), stage, command, "读停止")) return false;
  value = result;
  return true;
}

uint8_t crc4(const uint16_t *words) {
  uint16_t remainder = 0;
  for (size_t i = 0; i < 16; ++i) {
    const size_t index = i / 2;
    uint16_t word = index < PROM_WORDS ? words[index] : 0;
    if (index == 0) word &= 0x0FFF;
    remainder ^= (i % 2 == 0) ? (word >> 8) : (word & 0xFF);
    for (int bit = 0; bit < 8; ++bit) {
      const bool topBit = (remainder & 0x8000) != 0;
      remainder <<= 1;
      if (topBit) remainder ^= 0x3000;
    }
  }
  return remainder >> 12;
}

bool startSensor() {
  if (!initBus() || !writeCommand("复位", 0x1E, true)) return false;
  delayMicroseconds(10000);
  Serial.println("[I²C] 复位命令 0x1E 已应答。");

  bool hasCoefficients = false;
  for (size_t i = 0; i < PROM_WORDS; ++i) {
    const uint8_t command = 0xA0 + 2 * i;
    uint32_t word;
    if (!writeCommand("PROM", command, true)) return false;
    delayMicroseconds(1000);
    if (!readValue("PROM", command, 2, word)) return false;

    prom[i] = word;
    Serial.printf("[PROM] C%u = 0x%04X\n", unsigned(i), unsigned(word));
    if (i > 0 && word != 0 && word != 0xFFFF) hasCoefficients = true;
  }

  const uint8_t stored = prom[0] >> 12;
  const uint8_t computed = crc4(prom);
  Serial.printf("[PROM] CRC4 存储值 0x%X，计算值 0x%X。\n", unsigned(stored), unsigned(computed));
  if (stored != computed) {
    Serial.println("[错误] PROM CRC4 不匹配。");
    return false;
  }
  if (!hasCoefficients) {
    Serial.println("[错误] PROM C1–C6 均为 0x0000 或 0xFFFF，校准数据无效。");
    return false;
  }
  Serial.println("[就绪] CRC4 通过，开始采集 WTMS5837-02BA。");
  return true;
}

bool readAdc(const char *stage, uint8_t convertCommand, uint32_t &raw) {
  if (!writeCommand(stage, convertCommand, true)) return false;
  delayMicroseconds(20000);

  // 商家读 ADC 的时序：写 0x00 后保持 SCL 为低，再用重复起始读 3 字节。
  if (!writeCommand(stage, 0x00, false)) return false;
  delayMicroseconds(10000);
  if (!readValue(stage, 0x00, 3, raw)) return false;
  if (raw == 0 || raw == 0xFFFFFF) {
    Serial.printf("[错误] %s，命令 0x00 返回异常 ADC 值 0x%06X。\n", stage, unsigned(raw));
    return false;
  }
  return true;
}

Sample compensate02BA(const uint16_t *words, uint32_t d1, uint32_t d2) {
  // 有符号右移沿用商家 02BA 定点公式的舍入。
  const int64_t dt = int64_t(d2) - (int64_t(words[5]) << 8);
  int64_t temperature = 2000 + ((dt * words[6]) >> 23);
  int64_t offset = (int64_t(words[2]) << 17) + ((dt * words[4]) >> 6);
  int64_t sensitivity = (int64_t(words[1]) << 16) + ((dt * words[3]) >> 7);

  if (temperature < 2000) {
    const int64_t delta = temperature - 2000;
    const int64_t deltaSquared = delta * delta;
    temperature -= (11 * dt * dt) >> 35;
    offset -= (31 * deltaSquared) >> 3;
    sensitivity -= (63 * deltaSquared) >> 5;
  }

  const int64_t pressure = (((int64_t(d1) * sensitivity) >> 21) - offset) >> 15;
  return {d1, d2, pressure / 1000.0, temperature / 100.0};
}

bool readSample(Sample &sample) {
  uint32_t d1, d2;
  if (!readAdc("温度 D2", 0x50, d2) || !readAdc("压力 D1", 0x40, d1)) return false;
  sample = compensate02BA(prom, d1, d2);
  return true;
}

bool zeroAtSurface() {
  double total = 0;
  for (int i = 0; i < ZERO_SAMPLES; ++i) {
    Sample sample;
    if (!readSample(sample)) {
      Serial.println("[错误] 归零失败，参考气压保持原值。");
      return false;
    }
    total += sample.pressureKpa;
  }

  surfaceKpa = total / ZERO_SAMPLES;
  surfaceZeroed = true;
  Serial.printf("[归零] %d 次平均参考气压 %.3f kPa。\n", ZERO_SAMPLES, surfaceKpa);
  return true;
}

void retryLater() {
  releaseBus();
  sensorReady = false;
  Serial.println("[提示] 2 秒后重新连接。");
  delay(2000);
}

void setup() {
  Serial.begin(115200);
  delay(600);
  Serial.println("\nWTMS5837-02BA 水深水压测试");
  Serial.println("[配置] SDA=GPIO8，SCL=GPIO9，内部上拉，软件 I²C 约 50 kHz。");
  Serial.println("[操作] 入水前将探头置于空气中，发送 z 记录水面气压。");
}

void loop() {
  if (!sensorReady) {
    sensorReady = startSensor();
    if (!sensorReady) {
      retryLater();
      return;
    }
  }

  while (Serial.available()) {
    const int key = Serial.read();
    if ((key == 'z' || key == 'Z') && !zeroAtSurface()) {
      retryLater();
      return;
    }
  }

  Sample sample;
  if (!readSample(sample)) {
    retryLater();
    return;
  }

  // 1 kPa = 1000 Pa。淡水水深 = 压差 / (1000 kg/m³ × 9.80665 m/s²)。
  const double depthM = (sample.pressureKpa - surfaceKpa) / 9.80665;
  Serial.printf("[测量] D1=%lu，D2=%lu，绝对压力 %.3f kPa，温度 %.2f °C，%s %.3f m\n",
                (unsigned long)sample.d1, (unsigned long)sample.d2,
                sample.pressureKpa, sample.temperatureC,
                surfaceZeroed ? "相对水深" : "水深估算（待归零）", depthM);
  delay(500);
}
