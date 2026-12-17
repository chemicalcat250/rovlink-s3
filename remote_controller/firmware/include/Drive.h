#pragma once

#include "Panel.h"

namespace rc {

// M1 left, M2 vertical, M4 right. Positive means the ROV's logical F.
struct Target {
    int forward, yaw;
    Axes motors;
    bool stopped() const { return motors == Axes{}; }
};

Target mix(const Axes &sticks, int limit);
// Installation corrections after mixing. Bits 0, 1, 2 invert M1, M2, M4.
Target applyDirections(Target target, unsigned mask);
// Bound each actual transmission against acknowledged outputs. An all-zero
// intermediate target requires the same priority STOP as neutral.
Target wireStep(Target requested, const Axes &confirmed);

// Call once per input sample while armed. Reset to Slew{} on disarm or loss.
class Slew {
public:
    Target update(const Target &goal, uint32_t now);

private:
    float left_ = 0, right_ = 0;
    uint32_t last_ = 0;
    bool moving_ = false;
};

struct Command {
    char text[36];
    char expected[44];
};

// Plan on a copy. Commit that copy only when the exact reply arrives.
class Drive {
public:
    bool plan(const Target &target, Command &out);
    Axes outputs() const;

private:
    struct Motor {
        int direction = 0;  // 0 = no confirmed direction since stop
        int speed = 0;
        bool on = false;
        int output() const { return on ? direction * speed : 0; }
        bool needs(int goal) const;
        void single(int id, int goal, Command &out);
    };
    Motor motor_[3];
    unsigned cursor_ = 0;
    bool gainKnown_ = false;
};

}  // namespace rc
