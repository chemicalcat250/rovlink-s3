#include "Telemetry.h"

#include <cmath>
#include <cstdlib>
#include <cstring>

namespace rc {
namespace {
constexpr float kDegrees = 57.29577951f;

// No sscanf on unsigned age: the protocol uses -1 for missing data.
bool number(const char *&p, float &value, char delimiter) {
    char *end;
    value = std::strtof(p, &end);
    if (p == end || *end != delimiter || !std::isfinite(value)) return false;
    p = end + (delimiter != 0);
    return true;
}

bool header(const char *&p, const char *prefix, uint32_t &sampled) {
    const auto n = std::strlen(prefix);
    if (std::strncmp(p, prefix, n)) return false;
    p += n;
    if (*p < '0' || *p > '9') return false;
    char *end;
    const auto age = std::strtoul(p, &end, 10);
    if (*end != ',' || age >= 2500) return false;
    sampled -= uint32_t(age);
    p = end + 1;
    return true;
}
}  // namespace

void Telemetry::readDepth(const char *p, uint32_t sentAt) {
    depth = temperature = {};
    zeroed = false;
    float pressure, temp, meters, reference;
    if (!header(p, "SENS,DEPTH,0,", sentAt)
        || !number(p, pressure, ',') || !number(p, temp, ',')
        || !number(p, meters, ',') || !number(p, reference, ',')
        || (*p != '0' && *p != '1') || p[1] != ',') return;
    const char *state = p + 2;
    if (std::strcmp(state, "IDLE") && std::strcmp(state, "BUSY")
        && std::strcmp(state, "OK") && std::strcmp(state, "FAILED")) return;
    zeroed = *p == '1';
    surfaceBusy_ = !std::strcmp(state, "BUSY");
    // A new pressure reference from another console invalidates depth alone.
    if (reference != surfaceKpa_) depthRelative = false;
    surfaceKpa_ = reference;
    rawDepth_ = meters;
    const float shown = depthRelative ? rawDepth_ - depthZero_ : rawDepth_;
    if (std::isfinite(shown)) depth = {shown, sentAt, true};
    temperature = {temp, sentAt, true};
}

void Telemetry::readRange(const char *p, uint32_t sentAt) {
    range = {};
    float mm;
    if (!header(p, "SENS,RANGE,0,", sentAt) || !number(p, mm, 0)
        || mm < 50 || mm > 8000) return;
    rawRange_ = mm / 1000;
    range = {rangeRelative ? rawRange_ - rangeZero_ : rawRange_, sentAt, true};
}

// Match the web console's intrinsic ZYX convention (rov_web_tests/assets/attitude.js).
Telemetry::Quaternion Telemetry::Quaternion::fromRpy(float r, float p, float y) {
    const float cr = std::cos(r / 2), sr = std::sin(r / 2);
    const float cp = std::cos(p / 2), sp = std::sin(p / 2);
    const float cy = std::cos(y / 2), sy = std::sin(y / 2);
    return {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy};
}

Telemetry::Quaternion Telemetry::Quaternion::operator*(const Quaternion &q) const {
    return {w*q.w - x*q.x - y*q.y - z*q.z, w*q.x + x*q.w + y*q.z - z*q.y,
            w*q.y - x*q.z + y*q.w + z*q.x, w*q.z + x*q.y - y*q.x + z*q.w};
}

void Telemetry::Quaternion::toRpy(float &r, float &p, float &h) const {
    const float s = 2 / (w*w + x*x + y*y + z*z);
    const float sinPitch = s * (w*y - x*z);
    if (std::abs(sinPitch) < 0.9999999f) {
        r = std::atan2(s * (w*x + y*z), 1 - s * (x*x + y*y));
        p = std::asin(sinPitch);
        h = std::atan2(s * (w*z + x*y), 1 - s * (y*y + z*z));
    } else {
        // Near vertical the two outer angles are coupled. Use zero roll.
        r = 0;
        p = std::copysign(1.570796327f, sinPitch);
        h = std::atan2(s * (w*z - x*y), 1 - s * (x*x + z*z));
    }
}

void Telemetry::readImu(const char *p, uint32_t sentAt) {
    roll = pitch = yaw = {};
    if (!header(p, "SENS,IMU,0,", sentAt)) return;
    // Validate all 16 fields. As on the web, build the rotation from the
    // final three angles, also available in combined telemetry packets.
    float ignored, r, t, h;
    for (unsigned i = 0; i < 13; ++i) {
        if (!number(p, ignored, ',')) return;
    }
    if (!number(p, r, ',') || !number(p, t, ',') || !number(p, h, 0)) return;
    if (std::abs(r) > 6.284f || std::abs(t) > 6.284f || std::abs(h) > 6.284f) return;
    sensor_ = Quaternion::fromRpy(r, t, h);
    sensorYaw_ = h;
    if (imuRelative) (worldToReference_ * sensor_ * bodyToSensor_).toRpy(r, t, h);
    roll = {r * kDegrees, sentAt, true};
    pitch = {t * kDegrees, sentAt, true};
    yaw = {h * kDegrees, sentAt, true};
}

unsigned Telemetry::zeroAll(uint32_t now) {
    unsigned captured = 0;
    if (!surfaceBusy_ && depth.fresh(now)) {
        depthZero_ = rawDepth_;
        depthRelative = true;
        depth.value = 0;
        captured |= 1;
    }
    if (range.fresh(now)) {
        rangeZero_ = rawRange_;
        rangeRelative = true;
        range.value = 0;
        captured |= 2;
    }
    if (roll.fresh(now) && pitch.fresh(now) && yaw.fresh(now)) {
        const auto heading = Quaternion::fromRpy(0, 0, sensorYaw_);
        // Correct the mounting tilt on the body side and the heading on the
        // world side. A turn in the water then remains pure yaw on a tilted IMU.
        bodyToSensor_ = sensor_.inverse() * heading;
        worldToReference_ = heading.inverse();
        imuRelative = true;
        roll.value = pitch.value = yaw.value = 0;
        captured |= 4;
    }
    return captured;
}
}  // namespace rc
