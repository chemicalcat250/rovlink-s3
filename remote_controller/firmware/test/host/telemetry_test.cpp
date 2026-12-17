#include "Telemetry.h"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <string>

using namespace rc;
namespace {
constexpr uint32_t now = 5000;

void nearValue(float actual, float expected) {
    assert(std::abs(actual - expected) < 0.001f);
}

void testDistances() {
    Telemetry t;
    assert(t.zeroAll(now) == 0);
    t.readDepth("SENS,DEPTH,0,40,113.58,20,1.25,101.325,0,IDLE", now);
    t.readRange("SENS,RANGE,0,50,980", now);
    assert(t.zeroAll(now) == 3 && t.depthRelative && t.rangeRelative && !t.imuRelative);
    t.readImu("SENS,IMU,0,0,0,0,9.81,0,0,0,0,-36,0,1,0,0,0,0.1,0.2,-0.125", now);
    assert(t.zeroAll(now) == 7 && t.depthRelative && t.rangeRelative && t.imuRelative && !t.zeroed);
    assert(t.depth.value == 0 && t.range.value == 0 && t.temperature.value == 20);
    assert(t.roll.value == 0 && t.pitch.value == 0 && t.yaw.value == 0);
    assert(t.depth.sampled == now - 40 && t.range.sampled == now - 50);

    t.readDepth("SENS,DEPTH,0,0,108.68,21,0.75,101.325,0,IDLE", now);
    t.readRange("SENS,RANGE,0,100,520", now);
    nearValue(t.depth.value, -0.5f);
    nearValue(t.range.value, -0.46f);
    t.readDepth("SENS,DEPTH,0,0,108.68,21,0.75,101.325,0,BUSY", now + 2400);
    t.readRange("SENS,RANGE,0,0,520", now + 2400);
    assert(t.zeroAll(now + 2400) == 6);  // Surface calibration blocks depth only.
    nearValue(t.depth.value, -0.5f);
    nearValue(t.range.value, 0);

    t.readDepth("SENS,DEPTH,0,0,108.68,21,0.75,101.325,0,FAILED", now + 2410);
    assert(t.zeroAll(now + 2410) == 7);  // Re-capture raw values.
    t.readDepth("SENS,DEPTH,0,0,111.13,21,1.00,101.325,0,IDLE", now + 2420);
    t.readRange("SENS,RANGE,0,0,620", now + 2420);
    nearValue(t.depth.value, 0.25f);
    nearValue(t.range.value, 0.1f);
    t.readDepth("SENS,DEPTH,0,0,111.13,21,0.93,102,1,OK", now + 2430);
    assert(t.zeroed && !t.depthRelative && t.rangeRelative && t.imuRelative);
    t.readImu("SENS,IMU,0,0,0,0,9.81,0,0,0,0,-36,0,1,0,0,0,0.1,0.2,0.125", now + 2430);
    nearValue(t.yaw.value, 14.323945f);
    nearValue(t.depth.value, 0.93f);
    nearValue(t.range.value, 0.1f);
}

void sample(Telemetry &t, float roll, float pitch, float yaw, uint32_t time = now) {
    constexpr float rad = 0.01745329252f;
    char line[256];
    const int n = std::snprintf(line, sizeof(line),
        "SENS,IMU,0,37,0.01234567,-0.154321,9.812345,-0.003456,1.234e-05,0.0234567,"
        "222,-333,157,0.8123456,0.1234567,-0.032145,0.5623456,%.7g,%.7g,%.7g",
        roll * rad, pitch * rad, yaw * rad);
    assert(n > 127 && n < int(sizeof(line)));
    t.readImu(line, time);
    assert(t.roll.fresh(time) && t.pitch.fresh(time) && t.yaw.fresh(time));
    assert(t.roll.sampled == time - 37);
}

void angles(const Telemetry &t, float r, float p, float y) {
    nearValue(t.roll.value, r);
    nearValue(t.pitch.value, p);
    nearValue(t.yaw.value, y);
}

void testMissing() {
    // Every subset is valid, and an absent sensor must not gain a reference.
    for (unsigned available = 0; available < 8; ++available) {
        Telemetry t;
        if (available & 1) t.readDepth("SENS,DEPTH,0,0,113.58,20,1.25,101.325,0,IDLE", now);
        if (available & 2) t.readRange("SENS,RANGE,0,0,980", now);
        if (available & 4) sample(t, 23, -17, 70);
        assert(t.zeroAll(now) == available);
        assert(t.zeroAll(now) == available);
        assert(t.depthRelative == bool(available & 1));
        assert(t.rangeRelative == bool(available & 2));
        assert(t.imuRelative == bool(available & 4));
        t.readDepth("SENS,DEPTH,0,0,108.68,21,0.75,101.325,0,IDLE", now);
        t.readRange("SENS,RANGE,0,0,520", now);
        sample(t, 23, -17, 95);
        nearValue(t.depth.value, (available & 1) ? -0.5f : 0.75f);
        nearValue(t.range.value, (available & 2) ? -0.46f : 0.52f);
        if (available & 4) angles(t, 0, 0, 25);
        else angles(t, 23, -17, 95);
    }
}

void testStale() {
    // Re-zero two fresh sensors while preserving an earlier basis for the third.
    for (unsigned stale : {1U, 2U, 4U}) {
        Telemetry t;
        sample(t, 23, -17, 70);
        t.readDepth("SENS,DEPTH,0,0,113.58,20,1.25,101.325,0,IDLE", now);
        t.readRange("SENS,RANGE,0,0,980", now);
        assert(t.zeroAll(now) == 7);
        sample(t, 23, -17, 95);
        const char *depth = "SENS,DEPTH,0,0,108.68,21,0.75,101.325,0,IDLE";
        const char *range = "SENS,RANGE,0,0,520";
        t.readDepth(stale == 1 ? "SENS,DEPTH,0,100,108.68,21,0.75,101.325,0,IDLE" : depth, now);
        t.readRange(stale == 2 ? "SENS,RANGE,0,100,520" : range, now);
        const uint32_t pressed = now + (stale == 4 ? 2463 : 2400);
        assert(t.zeroAll(pressed) == (7U ^ stale));
        auto check = [&] {
            assert(t.imuRelative && t.depthRelative && t.rangeRelative);
            nearValue(t.depth.value, stale == 1 ? -0.5f : 0);
            nearValue(t.range.value, stale == 2 ? -0.46f : 0);
            angles(t, 0, 0, stale == 4 ? 25 : 0);
        };
        check();
        t.readDepth(depth, pressed);
        t.readRange(range, pressed);
        sample(t, 23, -17, 95, pressed);
        check();
    }
}

void testAttitude() {
    Telemetry t;
    t.readDepth("SENS,DEPTH,0,0,113.58,20,1.25,101.325,0,IDLE", now);
    t.readRange("SENS,RANGE,0,0,980", now);
    // Same mounting tilt and reference poses as rov_web_tests/test/attitude.test.cjs.
    sample(t, 23, -17, 70);
    angles(t, 23, -17, 70);
    assert(t.zeroAll(now) == 7);
    angles(t, 0, 0, 0);
    sample(t, 23, -2, 70);
    angles(t, 0, 15, 0);
    sample(t, 36.57247f, -16.55157f, 66.06571f);
    angles(t, 13, 0, 0);
    sample(t, 23, -17, 95);
    angles(t, 0, 0, 25);
    assert(t.zeroAll(now + 2463) == 3);
    angles(t, 0, 0, 25);
    sample(t, 23, -17, 175);
    assert(t.zeroAll(now) == 7);
    sample(t, 23, -17, -165);
    angles(t, 0, 0, 20);

    sample(t, 0, 0, 0);
    assert(t.zeroAll(now) == 7);
    sample(t, 0, 90, 45);
    angles(t, 0, 90, 45);
}

void testBadImu() {
    Telemetry t;
    t.readDepth("SENS,DEPTH,0,0,113.58,20,1.25,101.325,0,IDLE", now);
    t.readRange("SENS,RANGE,0,0,980", now);
    const std::string fields = "0,0,9.81,0,0,0,0,-36,0,1,0,0,0,0,0,-0.125";
    for (const auto &line : {"2,10," + fields, "0,-1," + fields, "0,2500," + fields,
                            "0,12," + fields + ",0", "0,12,nan," + fields.substr(2),
                            "0,12," + fields.substr(2), "0,12," + fields + "bad"}) {
        sample(t, 1, 2, 3);
        t.readImu(("SENS,IMU," + line).c_str(), now);
        assert(!t.roll.valid && !t.pitch.valid && !t.yaw.valid && t.zeroAll(now) == 3);
    }
}
}  // namespace

int main() {
    testDistances();
    testMissing();
    testStale();
    testAttitude();
    testBadImu();
    std::puts("PASS: independent sensor zeroes, partial capture, IMU mounting, wrap, malformed samples");
}
