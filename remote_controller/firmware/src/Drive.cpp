#include "Drive.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace rc {
namespace {
int sign(int x) { return (x > 0) - (x < 0); }

// Retain fine steering near center and the entire range at full stick.
float curve(int value) {
    const float u = value / 255.0f;
    return u * (0.55f + 0.45f * u * u);
}

Target fromMix(int forward, int yaw, int up) {
    return {forward, yaw, {forward - yaw, up, forward + yaw}};
}

float ramp(float current, int goal, float fraction) {
    const float next = fraction == 1.0f ? goal : current + (goal - current) * fraction;
    // Always sample zero at a reversal, including after a scheduling delay.
    return current * next < 0 ? 0 : next;
}
}  // namespace

Target mix(const Axes &sticks, int limit) {
    // Positive protocol yaw turns LEFT, including while backing up. Scale
    // both components together to keep the requested turn at saturation.
    const float forward = curve(sticks[1]), yaw = -curve(sticks[0]);
    const float gain = limit / std::max(1.0f, std::abs(forward) + std::abs(yaw));
    return fromMix(int(forward * gain), int(yaw * gain), sticks[2] * limit / 255);
}

Target applyDirections(Target target, unsigned mask) {
    for (unsigned i = 0; i < target.motors.size(); ++i)
        if (mask & (1U << i)) target.motors[i] = -target.motors[i];
    // The two horizontal outputs always have the same parity. Reconstruct
    // exact protocol arguments even if only one installation is reversed.
    target.forward = (target.motors[0] + target.motors[2]) / 2;
    target.yaw = (target.motors[2] - target.motors[0]) / 2;
    return target;
}

Target wireStep(Target requested, const Axes &confirmed) {
    auto &m = requested.motors;
    // A long UART round trip can consume an entire local ramp. Require a
    // confirmed zero before starting a propeller in the opposite direction.
    for (unsigned i = 0; i < m.size(); ++i)
        if (m[i] * confirmed[i] < 0) m[i] = 0;
    if (!m[0] && !m[2]) return fromMix(0, 0, m[1]);

    const int limit = !confirmed[0] && !confirmed[2] ? 5 : 48;
    const int dl = m[0] - confirmed[0], dr = m[2] - confirmed[2];
    const int peak = std::max(std::abs(dl), std::abs(dr));
    if (peak > limit) {
        m[0] = confirmed[0] + dl * limit / peak;
        m[2] = confirmed[2] + dr * limit / peak;
        // MOVE,MIX can only encode two speeds with the same parity. Trim
        // the larger delta so we never exceed the step or nudge a still motor.
        if ((m[0] + m[2]) % 2) {
            if (std::abs(dl) >= std::abs(dr)) m[0] -= sign(dl);
            else m[2] -= sign(dr);
        }
    } else if ((m[0] + m[2]) % 2) {
        // Reversal clamped one wheel to zero. Preserve that exact zero.
        const unsigned i = m[0] ? 0 : 2;
        const int delta = m[i] - confirmed[i];
        m[i] -= sign(delta ? delta : m[i]);
    }
    return fromMix((m[0] + m[2]) / 2, (m[2] - m[0]) / 2, m[1]);
}

Target Slew::update(const Target &goal, uint32_t now) {
    const auto &m = goal.motors;
    if (!m[0] && !m[2]) {
        *this = Slew{};  // No lingering thrust on neutral, even with M2 on.
        return goal;
    }
    // One PWM count per ms, starting with a normal 5 ms input sample.
    // Discard time beyond 25 ms so a stalled loop cannot cause a jump.
    const float step = moving_ ? std::min<uint32_t>(now - last_, 25) : 5;
    moving_ = true;
    last_ = now;
    // A common interpolation fraction preserves the turning radius on
    // acceleration. Retain sub-count changes until the last quantization.
    const float distance = std::max(std::abs(m[0] - left_), std::abs(m[2] - right_));
    const float fraction = distance <= step ? 1.0f : step / distance;
    left_ = ramp(left_, m[0], fraction);
    right_ = ramp(right_, m[2], fraction);
    return fromMix(int((left_ + right_) / 2), int((right_ - left_) / 2), m[1]);
}

Axes Drive::outputs() const {
    return {motor_[0].output(), motor_[1].output(), motor_[2].output()};
}

bool Drive::Motor::needs(int goal) const {
    if (!goal) return direction != 0;
    return output() != goal;
}

void Drive::Motor::single(int id, int goal, Command &out) {
    // DIR disables a reversing motor. Never turn on using an old, unconfirmed
    // set point. The next step is recomputed from the latest stick position.
    if (!goal) {
        std::snprintf(out.text, sizeof(out.text), "M%d,OFF", id);
        std::snprintf(out.expected, sizeof(out.expected), "OK,M%d,OFF", id);
        *this = Motor{};
    } else if (direction != sign(goal)) {
        direction = sign(goal);
        speed = 0;
        on = false;
        const char dir = direction > 0 ? 'F' : 'R';
        std::snprintf(out.text, sizeof(out.text), "M%d,DIR,%c", id, dir);
        std::snprintf(out.expected, sizeof(out.expected), "OK,M%d,DIRECTION,%c", id, dir);
    } else if (!speed || on || speed > std::abs(goal)) {
        speed = std::abs(goal);
        std::snprintf(out.text, sizeof(out.text), "M%d,SPD,%d", id, speed);
        std::snprintf(out.expected, sizeof(out.expected), "OK,M%d,SPEED,%d", id, speed);
    } else {
        // Start at the last confirmed non-excessive speed. Waiting for
        // an exact match here would stall a continuously rising stick.
        on = true;
        std::snprintf(out.text, sizeof(out.text), "M%d,ON", id);
        std::snprintf(out.expected, sizeof(out.expected), "OK,M%d,ON", id);
    }
}

bool Drive::plan(const Target &target, Command &out) {
    const auto &goal = target.motors;
    const bool horizontal = goal[0] || goal[2];
    const bool vertical = goal[1] != 0;
    if (!horizontal && !vertical) return false;  // Handled by preemptive STOP.
    if (!motor_[0].needs(goal[0]) && !motor_[1].needs(goal[1])
        && !motor_[2].needs(goal[2])) return false;

    // Whole-vehicle MOVE commands disable the other plane. Use one for
    // single-stick travel or to start horizontal thrust from a dead stop.
    if (!horizontal || !vertical || (!motor_[0].direction && !motor_[1].direction
                                      && !motor_[2].direction)) {
        if (!horizontal) {
            std::snprintf(out.text, sizeof(out.text), "MOVE,%s,%d",
                          goal[1] > 0 ? "UP" : "DOWN", std::abs(goal[1]));
        } else if (!target.yaw) {
            std::snprintf(out.text, sizeof(out.text), "MOVE,%s,%d",
                          target.forward > 0 ? "FWD" : "BACK", std::abs(target.forward));
        } else if (!target.forward) {
            std::snprintf(out.text, sizeof(out.text), "MOVE,%s,%d,%d",
                          target.yaw > 0 ? "LEFT" : "RIGHT", std::abs(goal[0]), std::abs(goal[2]));
        } else if (!gainKnown_) {
            // MIXCFG is shared on the peer and itself acquires ownership.
            // Only set it when a mixed command actually needs it.
            out = {"MIXCFG,100", "OK,MIXCFG,100"};
            gainKnown_ = true;
            return true;
        } else {
            std::snprintf(out.text, sizeof(out.text), "MOVE,MIX,%d,%d", target.forward, target.yaw);
        }
        std::snprintf(out.expected, sizeof(out.expected), "OK,MOTION,%s", out.text + 5);
        for (unsigned i = 0; i < 3; ++i) {
            auto &m = motor_[i];
            const int value = horizontal && i == 1 ? 0 : goal[i];
            m.direction = sign(value);
            m.speed = std::abs(value);
            m.on = value != 0;
        }
        return true;
    }

    // Both sticks engaged. Service cuts and reversals first, then rotate
    // through changed channels so a moving stick cannot starve the other.
    constexpr int ids[] = {1, 2, 4};
    for (unsigned pass = 0; pass < 2; ++pass) {
        for (unsigned n = 0; n < 3; ++n) {
            const unsigned i = (cursor_ + n) % 3;
            auto &m = motor_[i];
            if (!m.needs(goal[i])) continue;
            if (!pass && (!m.on || m.direction == sign(goal[i]))) continue;
            m.single(ids[i], goal[i], out);
            cursor_ = (i + 1) % 3;
            return true;
        }
    }
    return false;
}

}  // namespace rc
