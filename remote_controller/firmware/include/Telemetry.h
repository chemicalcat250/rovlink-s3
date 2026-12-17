#pragma once

#include <stdint.h>

namespace rc {

// Time of sampling includes the board's reported age plus a conservative
// full request/response time. Expire each sensor independently.
struct Reading {
    float value = 0;
    uint32_t sampled = 0;
    bool valid = false;
    bool fresh(uint32_t now) const { return valid && now - sampled < 2500; }
};

struct Telemetry {
    Reading depth, temperature, range;
    Reading roll, pitch, yaw;  // Degrees
    bool zeroed = false;  // Surface pressure reference reported by the ROV
    bool depthRelative = false, rangeRelative = false, imuRelative = false;
    void readDepth(const char *line, uint32_t sentAt);
    void readRange(const char *line, uint32_t sentAt);
    void readImu(const char *line, uint32_t sentAt);

    // Bit mask of references captured on this press: depth 1, range 2, IMU 4.
    // Unavailable sensors keep their previous references.
    unsigned zeroAll(uint32_t now);

private:
    struct Quaternion {
        float w, x, y, z;
        static Quaternion fromRpy(float r, float p, float y);
        Quaternion inverse() const { return {w, -x, -y, -z}; }  // Unit rotations only
        Quaternion operator*(const Quaternion &other) const;
        void toRpy(float &r, float &p, float &y) const;
    };
    Quaternion sensor_{}, worldToReference_{}, bodyToSensor_{};
    float sensorYaw_ = 0;
    float rawDepth_ = 0, rawRange_ = 0, depthZero_ = 0, rangeZero_ = 0;
    float surfaceKpa_ = 0;
    bool surfaceBusy_ = false;
};
}  // namespace rc
