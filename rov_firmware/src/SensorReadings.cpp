#include "SensorReadings.h"

namespace {

constexpr unsigned kZeroSamples = 8;

template <typename T>
void record(SensorReading<T> &reading, robot_sensor_status_t status, const T &value, uint32_t now) {
    reading.status = status;
    if (status == ROBOT_SENSOR_OK) {
        reading.value = value;
        reading.sampledAtMs = now;
        reading.hasSample = true;
    }
}

}  // namespace

SensorSnapshot SensorReadings::snapshot() const {
    portENTER_CRITICAL(&mutex_);
    const SensorSnapshot result = readings_;
    portEXIT_CRITICAL(&mutex_);
    return result;
}

ImuBatch SensorReadings::imuBatchAfter(uint32_t sequence) const {
    ImuBatch result;
    portENTER_CRITICAL(&mutex_);
    result.status = readings_.imu.status;
    result.latestSampleMs = readings_.imu.sampledAtMs;
    result.hasSample = readings_.imu.hasSample;
    if (imuCount_ > 0 && sequence != imuSequence_) {
        const uint32_t oldestSequence = imuSequence_ - imuCount_ + 1;
        result.firstSequence = sequence >= oldestSequence && sequence < imuSequence_
            ? sequence + 1 : oldestSequence;
        result.count = imuSequence_ - result.firstSequence + 1;
        size_t index = (imuNext_ + kImuBatchCapacity - result.count) % kImuBatchCapacity;
        for (size_t i = 0; i < result.count; ++i) {
            result.samples[i] = imuHistory_[index];
            index = (index + 1) % kImuBatchCapacity;
        }
    }
    portEXIT_CRITICAL(&mutex_);
    return result;
}

void SensorReadings::captureTelemetry() {
    portENTER_CRITICAL(&mutex_);
    if (++telemetrySequence_ == 0) {
        telemetrySequence_ = 1;
        telemetryNext_ = 0;
        telemetryCount_ = 0;
    }
    auto &frame = telemetry_[telemetryNext_];
    frame.sampledAtMs = millis();
    const auto &imu = readings_.imu;
    for (size_t axis = 0; axis < 3; ++axis) {
        frame.attitude.value[axis] = imu.value.euler_rpy_rad[axis];
    }
    frame.attitude.sampledAtMs = imu.sampledAtMs;
    frame.attitude.status = imu.status;
    frame.attitude.hasSample = imu.hasSample;
    frame.depth = readings_.depth;
    frame.range = readings_.range;
    frame.surfaceKpa = readings_.surfaceKpa;
    frame.surfaceZeroed = readings_.surfaceZeroed;
    frame.zeroState = readings_.zeroState;
    telemetryNext_ = (telemetryNext_ + 1) % kTelemetryHistorySize;
    if (telemetryCount_ < kTelemetryHistorySize) {
        ++telemetryCount_;
    }
    portEXIT_CRITICAL(&mutex_);
}

TelemetryBatch SensorReadings::telemetryAfter(uint32_t sequence) const {
    TelemetryBatch batch;
    portENTER_CRITICAL(&mutex_);
    if (telemetryCount_ > 0 && sequence != telemetrySequence_) {
        const uint32_t oldest = telemetrySequence_ - telemetryCount_ + 1;
        batch.firstSequence = sequence >= oldest && sequence < telemetrySequence_ ? sequence + 1 : oldest;
        batch.count = telemetrySequence_ - batch.firstSequence + 1;
        size_t index = (telemetryNext_ + kTelemetryHistorySize - batch.count) % kTelemetryHistorySize;
        for (size_t i = 0; i < batch.count; ++i) {
            batch.samples[i] = telemetry_[index];
            index = (index + 1) % kTelemetryHistorySize;
        }
    }
    portEXIT_CRITICAL(&mutex_);
    return batch;
}

DepthZeroRequest SensorReadings::requestDepthZero(uint32_t now) {
    portENTER_CRITICAL(&mutex_);
    DepthZeroRequest result = DepthZeroRequest::Unavailable;
    if (depthTaskAvailable_) {
        result = DepthZeroRequest::Busy;
        if (readings_.zeroState != DepthZeroState::Busy) {
            readings_.zeroState = DepthZeroState::Busy;
            zeroRequestedAtMs_ = now;
            zeroSamples_ = 0;
            zeroTotalKpa_ = 0;
            result = DepthZeroRequest::Started;
        }
    }
    portEXIT_CRITICAL(&mutex_);
    return result;
}

void SensorReadings::publishImu(robot_sensor_status_t status, const robot_yabo_sample_t &value, uint32_t now) {
    portENTER_CRITICAL(&mutex_);
    record(readings_.imu, status, value, now);
    if (status == ROBOT_SENSOR_OK) {
        if (++imuSequence_ == 0) {
            imuSequence_ = 1;
            imuCount_ = 0;
            imuNext_ = 0;
        }
        const auto &angles = value.euler_rpy_rad;
        imuHistory_[imuNext_] = {now, {angles[0], angles[1], angles[2]}};
        imuNext_ = (imuNext_ + 1) % kImuBatchCapacity;
        if (imuCount_ < kImuBatchCapacity) {
            ++imuCount_;
        }
    }
    portEXIT_CRITICAL(&mutex_);
}

void SensorReadings::publishDepth(robot_sensor_status_t status, const robot_pressure_sample_t &value,
                                  uint32_t startedAtMs, uint32_t now) {
    portENTER_CRITICAL(&mutex_);
    record(readings_.depth, status, value, now);
    if (readings_.zeroState == DepthZeroState::Busy) {
        if (status != ROBOT_SENSOR_OK) {
            readings_.zeroState = DepthZeroState::Failed;
        } else if (static_cast<int32_t>(startedAtMs - zeroRequestedAtMs_) > 0) {
            zeroTotalKpa_ += value.pressure_kpa;
            if (++zeroSamples_ == kZeroSamples) {
                readings_.surfaceKpa = zeroTotalKpa_ / kZeroSamples;
                readings_.surfaceZeroed = true;
                readings_.zeroState = DepthZeroState::Ok;
            }
        }
    }
    portEXIT_CRITICAL(&mutex_);
}

void SensorReadings::publishRange(robot_sensor_status_t status, uint16_t value, uint32_t now) {
    portENTER_CRITICAL(&mutex_);
    record(readings_.range, status, value, now);
    portEXIT_CRITICAL(&mutex_);
}

void SensorReadings::setDepthTaskAvailable() {
    portENTER_CRITICAL(&mutex_);
    depthTaskAvailable_ = true;
    portEXIT_CRITICAL(&mutex_);
}
