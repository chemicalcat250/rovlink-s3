#include "Drive.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>

namespace rc {
namespace {
int sign(int x) { return (x > 0) - (x < 0); }

}  // namespace

Target mix(const Axes &sticks, int limit) {
    // Positive protocol yaw turns LEFT. Limit the combined peak, not
    // the two inputs independently, so diagonal travel respects the gear.
    const int peak = std::max(255, std::abs(sticks[1]) + std::abs(sticks[0]));
    const int forward = sticks[1] * limit / peak;
    const int yaw = -sticks[0] * limit / peak;
    const int up = sticks[2] * limit / 255;
    return {forward, yaw, {forward - yaw, up, forward + yaw}};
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
