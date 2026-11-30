#pragma once

#include <Arduino.h>

#include "robot_sensors.h"

enum class DepthZeroState { Idle, Busy, Ok, Failed };
enum class DepthZeroRequest { Started, Busy, Unavailable };

template <typename T>
struct SensorReading {
    T value{};
    uint32_t sampledAtMs = 0;
    robot_sensor_status_t status = ROBOT_SENSOR_NOT_READY;
    bool hasSample = false;
};

struct SensorSnapshot {
    SensorReading<robot_yabo_sample_t> imu;
    SensorReading<robot_pressure_sample_t> depth;
    SensorReading<uint16_t> range;
    double surfaceKpa = 101.325;
    bool surfaceZeroed = false;
    DepthZeroState zeroState = DepthZeroState::Idle;
};

constexpr size_t kImuBatchCapacity = 14;

struct ImuHistorySample {
    uint32_t sampledAtMs;
    float angles[3];
};

struct ImuBatch {
    ImuHistorySample samples[kImuBatchCapacity]{};
    size_t count = 0;
    uint32_t firstSequence = 0;
    uint32_t latestSampleMs = 0;
    robot_sensor_status_t status = ROBOT_SENSOR_NOT_READY;
    bool hasSample = false;
};

struct TelemetrySample {
    uint32_t sampledAtMs = 0;
    SensorReading<float[3]> attitude;
    SensorReading<robot_pressure_sample_t> depth;
    SensorReading<uint16_t> range;
    double surfaceKpa = 101.325;
    bool surfaceZeroed = false;
    DepthZeroState zeroState = DepthZeroState::Idle;
};

constexpr size_t kTelemetryHistorySize = 24;

struct TelemetryBatch {
    TelemetrySample samples[kTelemetryHistorySize];
    size_t count = 0;
    uint32_t firstSequence = 0;
};

class SensorReadings {
public:
    SensorSnapshot snapshot() const;
    ImuBatch imuBatchAfter(uint32_t sequence) const;
    TelemetryBatch telemetryAfter(uint32_t sequence) const;
    void captureTelemetry();
    DepthZeroRequest requestDepthZero(uint32_t now);
    void publishImu(robot_sensor_status_t status, const robot_yabo_sample_t &value, uint32_t now);
    void publishDepth(robot_sensor_status_t status, const robot_pressure_sample_t &value,
                      uint32_t startedAtMs, uint32_t now);
    void publishRange(robot_sensor_status_t status, uint16_t value, uint32_t now);
    void setDepthTaskAvailable();

private:
    mutable portMUX_TYPE mutex_ = portMUX_INITIALIZER_UNLOCKED;
    SensorSnapshot readings_;
    ImuHistorySample imuHistory_[kImuBatchCapacity]{};
    size_t imuNext_ = 0;
    size_t imuCount_ = 0;
    uint32_t imuSequence_ = 0;
    TelemetrySample telemetry_[kTelemetryHistorySize];
    size_t telemetryNext_ = 0;
    size_t telemetryCount_ = 0;
    uint32_t telemetrySequence_ = 0;
    bool depthTaskAvailable_ = false;
    uint32_t zeroRequestedAtMs_ = 0;
    unsigned zeroSamples_ = 0;
    double zeroTotalKpa_ = 0;
};

void startSensors(SensorReadings &readings);
