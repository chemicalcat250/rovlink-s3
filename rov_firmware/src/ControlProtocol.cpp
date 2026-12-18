#include "ControlProtocol.h"
#include "BinaryTelemetry.h"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace {

bool equals(const char *left, const char *right) {
    return left && std::strcmp(left, right) == 0;
}

unsigned split(char *line, const char *(&fields)[4]) {
    unsigned count = 0;
    char *field = line;
    for (;;) {
        if (count == 4 || *field == '\0' || *field == ',') {
            return 0;
        }
        fields[count++] = field;
        char *separator = std::strchr(field, ',');
        if (!separator) {
            return count;
        }
        *separator = '\0';
        field = separator + 1;
    }
}

// Returns an error token on failure. Bound accumulation before the next digit.
const char *parseNumber(const char *text, int &value, bool signedSpeed = false, bool gain = false) {
    const char *bad = gain ? "ERR,BAD_MIX_GAIN" : "ERR,BAD_SPEED";
    const char *range = gain ? "ERR,GAIN_RANGE" : "ERR,SPEED_RANGE";
    if (!text || !*text) {
        return bad;
    }
    const bool negative = *text == '-';
    if (negative) {
        if (!signedSpeed || text[1] == '\0') {
            return bad;
        }
        ++text;
    }
    const unsigned max = gain ? 200 : 255;
    unsigned number = 0;
    for (; *text; ++text) {
        if (*text < '0' || *text > '9') {
            return bad;
        }
        if (number <= max) {
            number = number * 10 + unsigned(*text - '0');
        }
    }
    if (number > max) {
        return range;
    }
    value = negative ? -int(number) : int(number);
    return nullptr;
}

bool parseSequence(const char *text, uint32_t &sequence) {
    uint64_t value = 0;
    for (const char *p = text; *p; ++p) {
        if (*p < '0' || *p > '9') {
            return false;
        }
        value = value * 10 + unsigned(*p - '0');
        if (value > UINT32_MAX) {
            return false;
        }
    }
    sequence = static_cast<uint32_t>(value);
    return true;
}

void writeBase64(const uint8_t *data, size_t size, char *out) {
    static constexpr char alphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    for (size_t i = 0; i < size; i += 3) {
        const bool second = i + 1 < size;
        const bool third = i + 2 < size;
        const uint32_t value = (uint32_t(data[i]) << 16)
            | (second ? uint32_t(data[i + 1]) << 8 : 0)
            | (third ? uint32_t(data[i + 2]) : 0);
        *out++ = alphabet[value >> 18];
        *out++ = alphabet[(value >> 12) & 63];
        *out++ = second ? alphabet[(value >> 6) & 63] : '=';
        *out++ = third ? alphabet[value & 63] : '=';
    }
    *out = '\0';
}

const char *linkName(ControlLink link) {
    switch (link) {
    case ControlLink::LoRa: return "LORA";
    case ControlLink::Rs485: return "RS485";
    case ControlLink::None: return "NONE";
    }
    return "NONE";
}

const char *zeroName(DepthZeroState state) {
    switch (state) {
    case DepthZeroState::Idle: return "IDLE";
    case DepthZeroState::Busy: return "BUSY";
    case DepthZeroState::Ok: return "OK";
    case DepthZeroState::Failed: return "FAILED";
    }
    return "FAILED";
}

unsigned speed(const Motor &motor) {
    return motor.getSpeed();
}

char direction(const Motor &motor) {
    return motor.getDirection() == FORWARD ? 'F' : 'R';
}

const char *running(const Motor &motor) {
    return motor.isRunning() ? "ON" : "OFF";
}

}  // namespace

ControlProtocol::ControlProtocol(Motor &m1, Motor &m2, Motor &m4, MotionController &motion,
                                 SensorReadings &sensors)
    : motors_{&m1, &m2, nullptr, &m4}, motion_(motion), sensors_(sensors) {}

void ControlProtocol::setPwmReady(bool ready) {
    pwmReady_ = ready;
    if (!ready) {
        stopAll();
    }
}

const char *ControlProtocol::acquire(ControlLink source) {
    if (!pwmReady_) {
        return "ERR,PWM_FAULT";
    }
    if (estop_) {
        return "ERR,ESTOP_ACTIVE";
    }
    if (owner_ != ControlLink::None && owner_ != source) {
        return "ERR,BUSY";
    }
    owner_ = source;
    return nullptr;
}

void ControlProtocol::stopAll() {
    motion_.stop();
    owner_ = ControlLink::None;
}

void ControlProtocol::releaseIfDisabled() {
    for (const Motor *motor : motors_) {
        if (motor && motor->isEnabled()) {
            return;
        }
    }
    owner_ = ControlLink::None;
}

size_t ControlProtocol::execute(ControlLink source, char *command, CommandReply &reply) {
    const char *fields[4]{};
    const unsigned count = split(command, fields);
    const char *key = fields[0];
    if (!count) {
        std::strcpy(reply, "ERR,BAD_COMMAND");
    } else if (count == 1 && equals(key, "HELLO")) {
        std::strcpy(reply, "ACK,HELLO");
    } else if (count == 1 && equals(key, "PING")) {
        std::strcpy(reply, "PONG");
    } else if (count == 1 && equals(key, "STATUS")) {
        status(reply);
    } else if (count == 1 && equals(key, "LINK")) {
#if ROV_LINK_TEST
        std::snprintf(reply, sizeof(reply), "LINK,%s,BENCH", linkName(owner_));
#else
        std::snprintf(reply, sizeof(reply), "LINK,%s,%s", linkName(owner_), pwmReady_ ? "READY" : "PWM_FAULT");
#endif
    } else if (count == 1 && equals(key, "ESTOP")) {
        stopAll();
        estop_ = true;
        std::strcpy(reply, "OK,ESTOP");
    } else if (count == 1 && equals(key, "RESET")) {
        stopAll();
        estop_ = false;
        std::strcpy(reply, "OK,RESET");
    } else if (count == 3 && equals(key, "SENS") && equals(fields[1], "ALL")) {
        uint32_t after;
        if (parseSequence(fields[2], after)) {
            static_assert(kTelemetryWireLimit <= sizeof(CommandReply), "Telemetry must fit a reply");
            return writeBinaryTelemetry(sensors_.telemetryAfter(after), reply);
        }
        std::strcpy(reply, "ERR,BAD_COMMAND");
    } else if (count == 3 && equals(key, "SENS") && equals(fields[1], "IMU_BATCH")) {
        uint32_t after;
        if (parseSequence(fields[2], after)) {
            imuBatchReply(after, reply);
        } else {
            std::strcpy(reply, "ERR,BAD_COMMAND");
        }
    } else if (count == 2 && equals(key, "SENS")) {
        sensorReply(fields[1], reply);
    } else if ((count == 2 && equals(key, "ZERO") && equals(fields[1], "DEPTH"))
               || (count == 1 && (equals(key, "z") || equals(key, "Z")))) {
        switch (sensors_.requestDepthZero(millis())) {
        case DepthZeroRequest::Started: std::strcpy(reply, "OK,ZERO,DEPTH,STARTED"); break;
        case DepthZeroRequest::Busy: std::strcpy(reply, "ERR,ZERO_BUSY"); break;
        case DepthZeroRequest::Unavailable: std::strcpy(reply, "ERR,DEPTH_UNAVAILABLE"); break;
        }
    } else if (equals(key, "MOVE")) {
        motionCommand(source, fields[1], fields[2], fields[3], count, reply);
    } else if (equals(key, "MIXCFG")) {
        int gain;
        if (count != 2) {
            std::strcpy(reply, "ERR,BAD_MIX_GAIN");
        } else if (const char *error = parseNumber(fields[1], gain, false, true)) {
            std::strcpy(reply, error);
        } else if (const char *error = acquire(source)) {
            std::strcpy(reply, error);
        } else {
            motion_.setTurnGain(gain);
            std::snprintf(reply, sizeof(reply), "OK,MIXCFG,%d", gain);
        }
    } else if (key[0] == 'M' && key[1] >= '1' && key[1] <= '4' && key[2] == '\0'
               && motors_[key[1] - '1']) {
        motorCommand(source, unsigned(key[1] - '0'), fields[1], fields[2], count, reply);
    } else {
        std::strcpy(reply, "ERR,UNKNOWN_COMMAND");
    }
    return 0;
}

void ControlProtocol::motorCommand(ControlLink source, unsigned id, const char *action,
                                  const char *value, unsigned count, CommandReply &reply) {
    Motor &motor = *motors_[id - 1];
    if (equals(action, "OFF") && count == 2) {
        if (owner_ != ControlLink::None && owner_ != source) {
            std::strcpy(reply, "ERR,BUSY");
            return;
        }
        motor.stop();
        releaseIfDisabled();
        std::snprintf(reply, sizeof(reply), "OK,M%u,OFF", id);
    } else if (equals(action, "ON") && count == 2) {
        if (const char *error = acquire(source)) {
            std::strcpy(reply, error);
            return;
        }
        motor.start();
        std::snprintf(reply, sizeof(reply), "OK,M%u,ON", id);
    } else if (equals(action, "SPD")) {
        int duty;
        if (count != 3) {
            std::strcpy(reply, "ERR,BAD_SPEED");
        } else if (const char *error = parseNumber(value, duty)) {
            std::strcpy(reply, error);
        } else if (const char *error = acquire(source)) {
            std::strcpy(reply, error);
        } else {
            motor.setSpeed(duty);
            std::snprintf(reply, sizeof(reply), "OK,M%u,SPEED,%d", id, duty);
        }
    } else if (equals(action, "DIR")) {
        if (count != 3 || (!equals(value, "F") && !equals(value, "R"))) {
            std::strcpy(reply, "ERR,BAD_DIRECTION");
        } else if (const char *error = acquire(source)) {
            std::strcpy(reply, error);
        } else {
            motor.setDirection(*value == 'F' ? FORWARD : REVERSE);
            std::snprintf(reply, sizeof(reply), "OK,M%u,DIRECTION,%c", id, *value);
        }
    } else {
        std::strcpy(reply, "ERR,BAD_COMMAND");
    }
}

void ControlProtocol::motionCommand(ControlLink source, const char *action, const char *first,
                                   const char *second, unsigned count, CommandReply &reply) {
    if (equals(action, "STOP")) {
        if (count == 2) {
            stopAll();
            std::strcpy(reply, "OK,MOTION,STOP");
        } else {
            std::strcpy(reply, "ERR,BAD_MOTION_COMMAND");
        }
        return;
    }
    const bool mixed = equals(action, "MIX");
    const bool turn = equals(action, "LEFT") || equals(action, "RIGHT");
    const bool single = equals(action, "FWD") || equals(action, "BACK")
                     || equals(action, "UP") || equals(action, "DOWN");
    if (!mixed && !turn && !single) {
        std::strcpy(reply, "ERR,UNKNOWN_MOTION");
        return;
    }
    if (count != (single ? 3U : 4U)) {
        std::strcpy(reply, mixed ? "ERR,BAD_MIX_COMMAND" : "ERR,BAD_MOTION_COMMAND");
        return;
    }
    int speed1;
    int speed2 = 0;
    const char *error = parseNumber(first, speed1, mixed);
    if (!error && !single) {
        error = parseNumber(second, speed2, mixed);
    }
    if (!error) {
        error = acquire(source);
    }
    if (error) {
        std::strcpy(reply, error);
        return;
    }
    if (mixed) {
        motion_.mix(speed1, speed2);
        std::snprintf(reply, sizeof(reply), "OK,MOTION,MIX,%d,%d", speed1, speed2);
    } else {
        motion_.execute(action, speed1, speed2);
        if (single) {
            std::snprintf(reply, sizeof(reply), "OK,MOTION,%s,%d", action, speed1);
        } else {
            std::snprintf(reply, sizeof(reply), "OK,MOTION,%s,%d,%d", action, speed1, speed2);
        }
    }
    releaseIfDisabled();
}

void ControlProtocol::status(CommandReply &reply) const {
    const Motor &m1 = *motors_[0];
    const Motor &m2 = *motors_[1];
    const Motor &m4 = *motors_[3];
    std::snprintf(reply, sizeof(reply), "STATUS,M1,%s,%u,%c;M2,%s,%u,%c;M4,%s,%u,%c;ESTOP,%u",
                  running(m1), speed(m1), direction(m1), running(m2), speed(m2), direction(m2),
                  running(m4), speed(m4), direction(m4), unsigned(estop_));
}

void ControlProtocol::sensorReply(const char *sensor, CommandReply &reply) const {
    const auto readings = sensors_.snapshot();
    const uint32_t now = millis();
    if (equals(sensor, "IMU")) {
        const auto &imu = readings.imu;
        if (!imu.hasSample) {
            std::snprintf(reply, sizeof(reply), "SENS,IMU,%u,-1,,,,,,,,,,,,,,,,", unsigned(imu.status));
            return;
        }
        const auto &v = imu.value;
        std::snprintf(reply, sizeof(reply),
                      "SENS,IMU,%u,%lu,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%d,%d,%d,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g",
                      unsigned(imu.status), static_cast<unsigned long>(now - imu.sampledAtMs),
                      v.accel_m_s2[0], v.accel_m_s2[1], v.accel_m_s2[2],
                      v.gyro_rad_s[0], v.gyro_rad_s[1], v.gyro_rad_s[2],
                      v.mag_lsb[0], v.mag_lsb[1], v.mag_lsb[2],
                      v.quat_wxyz[0], v.quat_wxyz[1], v.quat_wxyz[2], v.quat_wxyz[3],
                      v.euler_rpy_rad[0], v.euler_rpy_rad[1], v.euler_rpy_rad[2]);
    } else if (equals(sensor, "DEPTH")) {
        const auto &depth = readings.depth;
        const auto zero = zeroName(readings.zeroState);
        if (!depth.hasSample) {
            std::snprintf(reply, sizeof(reply), "SENS,DEPTH,%u,-1,,,,%.3f,%u,%s", unsigned(depth.status),
                          readings.surfaceKpa, unsigned(readings.surfaceZeroed), zero);
            return;
        }
        constexpr double kFreshWaterDensity = 1000.0;
        const double relativeDepth = robot_depth_m(depth.value.pressure_kpa, readings.surfaceKpa, kFreshWaterDensity);
        std::snprintf(reply, sizeof(reply), "SENS,DEPTH,%u,%lu,%.3f,%.2f,%.3f,%.3f,%u,%s",
                      unsigned(depth.status), static_cast<unsigned long>(now - depth.sampledAtMs),
                      depth.value.pressure_kpa, depth.value.temperature_c, relativeDepth,
                      readings.surfaceKpa, unsigned(readings.surfaceZeroed), zero);
    } else if (equals(sensor, "RANGE")) {
        const auto &range = readings.range;
        if (!range.hasSample) {
            std::snprintf(reply, sizeof(reply), "SENS,RANGE,%u,-1,", unsigned(range.status));
            return;
        }
        std::snprintf(reply, sizeof(reply), "SENS,RANGE,%u,%lu,%u", unsigned(range.status),
                      static_cast<unsigned long>(now - range.sampledAtMs), unsigned(range.value));
    } else {
        std::strcpy(reply, "ERR,UNKNOWN_SENSOR");
    }
}

void ControlProtocol::imuBatchReply(uint32_t after, CommandReply &reply) const {
    constexpr size_t sampleBytes = 10;
    constexpr size_t capacity = kImuBatchCapacity * sampleBytes;
    constexpr size_t maxHeader = sizeof("SENS,IMU_BATCH,5,4294967295,4294967295,") - 1;
    static_assert(maxHeader + 4 * ((capacity + 2) / 3) + 1 <= sizeof(CommandReply),
                  "IMU batch must fit a command reply");
    static_assert(maxHeader + 4 * ((capacity + 2) / 3) + 1 <= 230,
                  "IMU batch including LF must fit the DX-LR22 default packet size");
    const auto batch = sensors_.imuBatchAfter(after);
    if (!batch.hasSample) {
        std::snprintf(reply, sizeof(reply), "SENS,IMU_BATCH,%u,-1,0,", unsigned(batch.status));
        return;
    }
    const size_t header = std::snprintf(reply, sizeof(reply), "SENS,IMU_BATCH,%u,%lu,%lu,",
                                       unsigned(batch.status),
                                       static_cast<unsigned long>(uint32_t(millis() - batch.latestSampleMs)),
                                       static_cast<unsigned long>(batch.firstSequence));
    uint8_t packed[capacity];
    uint8_t *out = packed;
    for (size_t i = 0; i < batch.count; ++i) {
        const auto &sample = batch.samples[i];
        for (unsigned byte = 0; byte < 4; ++byte) {
            *out++ = uint8_t(sample.sampledAtMs >> (byte * 8));
        }
        for (const float angle : sample.angles) {
            const float bounded = std::fmax(-32.767f, std::fmin(angle, 32.767f));
            const auto milliradians = static_cast<int16_t>(std::lround(bounded * 1000.0f));
            const uint16_t bits = static_cast<uint16_t>(milliradians);
            *out++ = uint8_t(bits);
            *out++ = uint8_t(bits >> 8);
        }
    }
    writeBase64(packed, batch.count * sampleBytes, reply + header);
}
