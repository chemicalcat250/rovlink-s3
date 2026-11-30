#include "SensorReadings.h"

#include <cstring>
#include <driver/gpio.h>
#include <driver/uart.h>

#include "BoardConfig.h"

namespace {

constexpr auto kSda = static_cast<gpio_num_t>(board::kI2cSda);
constexpr auto kScl = static_cast<gpio_num_t>(board::kI2cScl);
constexpr uint32_t kHalfClockUs = 10;
constexpr uint32_t kClockTimeoutUs = 5000;
constexpr uint32_t kImuIntervalUs = 1000000 / 30;
constexpr uint32_t kPressureIntervalUs = 200000;
constexpr uint32_t kPressureRetryUs = 2000000;
constexpr uint32_t kConversionUs = 20000;
constexpr uint32_t kRangeIntervalMs = 500;
constexpr uint32_t kRangeTimeoutMs = 80;

enum class I2cResult { Ok, NoAck, ClockTimeout, DataLow };

bool due(uint32_t now, uint32_t deadline) {
    return static_cast<int32_t>(now - deadline) >= 0;
}

class SoftI2c {
public:
    bool begin() {
        release();
        gpio_config_t config{};
        config.pin_bit_mask = (1ULL << kSda) | (1ULL << kScl);
        config.mode = GPIO_MODE_INPUT_OUTPUT_OD;
        config.pull_up_en = GPIO_PULLUP_ENABLE;
        config.pull_down_en = GPIO_PULLDOWN_DISABLE;
        return gpio_config(&config) == ESP_OK;
    }

    bool write(uint8_t address, const uint8_t *data, uint8_t size, bool sendStop = true) {
        if (!check(start()) || !check(writeByte(address << 1))) {
            return false;
        }
        for (uint8_t i = 0; i < size; ++i) {
            if (!check(writeByte(data[i]))) {
                return false;
            }
        }
        return !sendStop || check(stop());
    }

    bool read(uint8_t address, uint8_t *data, uint8_t size) {
        if (!check(start()) || !check(writeByte((address << 1) | 1))) {
            return false;
        }
        for (uint8_t i = 0; i < size; ++i) {
            if (!check(readByte(i + 1 < size, data[i]))) {
                return false;
            }
        }
        return check(stop());
    }

private:
    static void release() {
        gpio_set_level(kSda, 1);
        gpio_set_level(kScl, 1);
    }

    static bool raiseClock() {
        gpio_set_level(kScl, 1);
        const uint32_t started = micros();
        while (!gpio_get_level(kScl)) {
            if (micros() - started >= kClockTimeoutUs) {
                return false;
            }
        }
        delayMicroseconds(kHalfClockUs);
        return true;
    }

    static I2cResult start() {
        gpio_set_level(kSda, 1);
        delayMicroseconds(kHalfClockUs);
        if (!raiseClock()) {
            return I2cResult::ClockTimeout;
        }
        if (!gpio_get_level(kSda)) {
            return I2cResult::DataLow;
        }
        gpio_set_level(kSda, 0);
        delayMicroseconds(kHalfClockUs);
        gpio_set_level(kScl, 0);
        return I2cResult::Ok;
    }

    static I2cResult stop() {
        gpio_set_level(kSda, 0);
        delayMicroseconds(kHalfClockUs);
        if (!raiseClock()) {
            return I2cResult::ClockTimeout;
        }
        gpio_set_level(kSda, 1);
        delayMicroseconds(kHalfClockUs);
        return gpio_get_level(kSda) ? I2cResult::Ok : I2cResult::DataLow;
    }

    static int transferBit(bool releaseData) {
        gpio_set_level(kSda, releaseData);
        delayMicroseconds(kHalfClockUs);
        if (!raiseClock()) {
            return -1;
        }
        const int bit = gpio_get_level(kSda);
        gpio_set_level(kScl, 0);
        return bit;
    }

    static I2cResult writeByte(uint8_t value) {
        for (uint8_t mask = 0x80; mask; mask >>= 1) {
            if (transferBit((value & mask) != 0) < 0) {
                return I2cResult::ClockTimeout;
            }
        }
        const int ack = transferBit(true);
        if (ack < 0) {
            return I2cResult::ClockTimeout;
        }
        return ack == 0 ? I2cResult::Ok : I2cResult::NoAck;
    }

    static I2cResult readByte(bool ack, uint8_t &value) {
        value = 0;
        for (unsigned i = 0; i < 8; ++i) {
            const int bit = transferBit(true);
            if (bit < 0) {
                return I2cResult::ClockTimeout;
            }
            value = (value << 1) | bit;
        }
        return transferBit(!ack) < 0 ? I2cResult::ClockTimeout : I2cResult::Ok;
    }

    static bool check(I2cResult result) {
        if (result == I2cResult::Ok) {
            return true;
        }
        if (result == I2cResult::NoAck) {
            stop();
        }
        release();
        return false;
    }
};

int writeI2c(void *context, uint8_t address, const uint8_t *data, uint8_t size) {
    return static_cast<SoftI2c *>(context)->write(address, data, size) ? 0 : -1;
}

int readI2c(void *context, uint8_t address, uint8_t *data, uint8_t size) {
    return static_cast<SoftI2c *>(context)->read(address, data, size) ? 0 : -1;
}

constexpr size_t kPromWords = 7;

uint8_t crc4(const uint16_t (&words)[kPromWords]) {
    uint16_t remainder = 0;
    for (size_t i = 0; i < 16; ++i) {
        const size_t index = i / 2;
        uint16_t word = index < kPromWords ? words[index] : 0;
        if (index == 0) {
            word &= 0x0FFF;
        }
        remainder ^= (i % 2 == 0) ? (word >> 8) : (word & 0xFF);
        for (int bit = 0; bit < 8; ++bit) {
            const bool topBit = (remainder & 0x8000) != 0;
            remainder <<= 1;
            if (topBit) {
                remainder ^= 0x3000;
            }
        }
    }
    return remainder >> 12;
}

robot_pressure_sample_t compensate02BA(const uint16_t *words, uint32_t d1, uint32_t d2) {
    // Match the verified 1126 driver, including signed fixed-point rounding.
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
    return {temperature / 100.0, pressure / 1000.0};
}

class PressureSensor {
public:
    PressureSensor(SoftI2c &bus, SensorReadings &readings)
        : bus_(bus), readings_(readings), nextAtUs_(micros()) {}

    void poll() {
        if (!due(micros(), nextAtUs_)) {
            return;
        }
        switch (phase_) {
        case Phase::Reset:
            if (!writeCommand(0x1E)) {
                fail(ROBOT_SENSOR_IO);
                return;
            }
            promIndex_ = 0;
            phase_ = Phase::Prom;
            nextAtUs_ = micros() + 10000;
            return;
        case Phase::Prom:
            readPromWord();
            return;
        case Phase::StartSample:
            startedAtMs_ = millis();
            startedAtUs_ = micros();
            startConversion(0x50, Phase::Temperature);
            return;
        case Phase::Temperature:
            if (readAdc(d2_)) {
                startConversion(0x40, Phase::Pressure);
            }
            return;
        case Phase::Pressure:
            uint32_t d1;
            if (readAdc(d1)) {
                readings_.publishDepth(ROBOT_SENSOR_OK, compensate02BA(prom_, d1, d2_),
                                       startedAtMs_, millis());
                phase_ = Phase::StartSample;
                nextAtUs_ = startedAtUs_ + kPressureIntervalUs;
            }
            return;
        }
    }

private:
    enum class Phase { Reset, Prom, StartSample, Temperature, Pressure };

    bool writeCommand(uint8_t command, bool sendStop = true) {
        return bus_.write(ROBOT_PRESSURE_ADDRESS, &command, 1, sendStop);
    }

    void fail(robot_sensor_status_t status) {
        phase_ = Phase::Reset;
        nextAtUs_ = micros() + kPressureRetryUs;
        readings_.publishDepth(status, {}, startedAtMs_, millis());
    }

    void readPromWord() {
        const uint8_t command = 0xA0 + 2 * promIndex_;
        uint8_t bytes[2];
        if (!writeCommand(command)) {
            fail(ROBOT_SENSOR_IO);
            return;
        }
        delayMicroseconds(1000);
        if (!bus_.read(ROBOT_PRESSURE_ADDRESS, bytes, sizeof(bytes))) {
            fail(ROBOT_SENSOR_IO);
            return;
        }
        prom_[promIndex_] = (uint16_t(bytes[0]) << 8) | bytes[1];
        if (++promIndex_ < kPromWords) {
            return;
        }
        if ((prom_[0] >> 12) != crc4(prom_)) {
            fail(ROBOT_SENSOR_CRC);
            return;
        }
        bool hasCoefficients = false;
        for (size_t i = 1; i < kPromWords; ++i) {
            hasCoefficients |= prom_[i] != 0 && prom_[i] != UINT16_MAX;
        }
        if (!hasCoefficients) {
            fail(ROBOT_SENSOR_DATA);
            return;
        }
        phase_ = Phase::StartSample;
    }

    void startConversion(uint8_t command, Phase nextPhase) {
        if (!writeCommand(command)) {
            fail(ROBOT_SENSOR_IO);
            return;
        }
        nextAtUs_ = micros() + kConversionUs;
        phase_ = nextPhase;
    }

    bool readAdc(uint32_t &value) {
        if (!writeCommand(0x00, false)) {
            fail(ROBOT_SENSOR_IO);
            return false;
        }
        // Hold SCL low for 10 ms, then issue a repeated START and read three bytes.
        delayMicroseconds(10000);
        uint8_t bytes[3];
        if (!bus_.read(ROBOT_PRESSURE_ADDRESS, bytes, sizeof(bytes))) {
            fail(ROBOT_SENSOR_IO);
            return false;
        }
        value = (uint32_t(bytes[0]) << 16) | (uint32_t(bytes[1]) << 8) | bytes[2];
        if (value == 0 || value == 0xFFFFFF) {
            fail(ROBOT_SENSOR_DATA);
            return false;
        }
        return true;
    }

    SoftI2c &bus_;
    SensorReadings &readings_;
    uint16_t prom_[kPromWords]{};
    size_t promIndex_ = 0;
    uint32_t d2_ = 0;
    uint32_t startedAtMs_ = 0;
    uint32_t startedAtUs_ = 0;
    uint32_t nextAtUs_;
    Phase phase_ = Phase::Reset;
};

void sampleI2c(void *context) {
    auto &readings = *static_cast<SensorReadings *>(context);
    SoftI2c i2c;
    while (!i2c.begin()) {
        readings.publishImu(ROBOT_SENSOR_IO, {}, millis());
        readings.publishDepth(ROBOT_SENSOR_IO, {}, 0, millis());
        delay(2000);
    }
    delay(2);
    const robot_sensor_bus_t bus{&i2c, writeI2c, readI2c, nullptr};
    PressureSensor pressure(i2c, readings);
    uint32_t nextImuAt = micros();
    for (;;) {
        pressure.poll();
        const uint32_t now = micros();
        if (due(now, nextImuAt)) {
            nextImuAt += kImuIntervalUs;
            if (due(now, nextImuAt)) {
                nextImuAt = now + kImuIntervalUs;
            }
            robot_yabo_sample_t imu{};
            const auto status = robot_yabo_read(&bus, &imu);
            readings.publishImu(status, imu, millis());
        }
        delay(1);
    }
}

robot_sensor_status_t readRange(uint16_t &distanceMm) {
    constexpr char kTrigger = 0x00;
    if (uart_flush_input(UART_NUM_2) != ESP_OK || uart_tx_chars(UART_NUM_2, &kTrigger, 1) != 1) {
        return ROBOT_SENSOR_IO;
    }
    uint8_t frame[4];
    size_t length = 0;
    auto lastStatus = ROBOT_SENSOR_IO;
    const uint32_t started = millis();
    while (millis() - started < kRangeTimeoutMs) {
        for (unsigned i = 0; i < 32 && Serial2.available(); ++i) {
            const int byte = Serial2.read();
            if (byte < 0 || (length == 0 && byte != 0xFF)) {
                continue;
            }
            frame[length++] = static_cast<uint8_t>(byte);
            if (length < sizeof(frame)) {
                continue;
            }
            lastStatus = robot_ultrasonic_decode(frame, board::kUltrasonicBlindMm,
                                                 board::kUltrasonicRangeMm, &distanceMm);
            if (lastStatus != ROBOT_SENSOR_CRC) {
                return lastStatus;
            }
            // A stray 0xFF before the frame can look like its header.
            size_t nextHeader = 1;
            while (nextHeader < sizeof(frame) && frame[nextHeader] != 0xFF) {
                ++nextHeader;
            }
            length = sizeof(frame) - nextHeader;
            std::memmove(frame, frame + nextHeader, length);
        }
        delay(1);
    }
    return lastStatus;
}

void sampleRange(void *context) {
    auto &readings = *static_cast<SensorReadings *>(context);
    delay(650);  // The module takes up to 600 ms to start.
    TickType_t next = xTaskGetTickCount();
    for (;;) {
        uint16_t distanceMm = 0;
        const auto status = readRange(distanceMm);
        readings.publishRange(status, distanceMm, millis());
        vTaskDelayUntil(&next, pdMS_TO_TICKS(kRangeIntervalMs));
    }
}

}  // namespace

void startSensors(SensorReadings &readings) {
    Serial2.begin(board::kUltrasonic.baud, SERIAL_8N1, board::kUltrasonic.rx, board::kUltrasonic.tx);
    if (xTaskCreatePinnedToCore(sampleI2c, "rov-i2c", 4096, &readings, 1, nullptr, 0) == pdPASS) {
        readings.setDepthTaskAvailable();
    } else {
        readings.publishImu(ROBOT_SENSOR_IO, {}, millis());
        readings.publishDepth(ROBOT_SENSOR_IO, {}, 0, millis());
    }
    if (xTaskCreatePinnedToCore(sampleRange, "rov-range", 3072, &readings, 1, nullptr, 0) != pdPASS) {
        readings.publishRange(ROBOT_SENSOR_IO, 0, millis());
    }
}
