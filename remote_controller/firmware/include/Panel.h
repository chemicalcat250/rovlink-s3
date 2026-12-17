#pragma once

#include <stdint.h>
#include <array>

namespace rc {

enum class Link { Wired, Radio };
enum class Action { None, Emergency, Stop, Arm, Speed, Reset, Zero, Save };
enum class Stage { Center, Travel, Confirm, Ready };

using Axes = std::array<int, 3>;  // X right, Y forward, Y up
using Keys = std::array<bool, 4>;  // Panel order from left to right
struct AxisRange {
    int16_t negative, center, positive;  // Raw 12-bit endpoints in physical order.
};
using Calibration = std::array<AxisRange, 3>;

bool validCalibration(const Calibration &cal);
int normalize(int sample, AxisRange range);

struct Sample {
    Axes adc;
    bool radio, stop, b, func, a;  // true when selected / pressed
    Keys keys() const { return {stop, b, func, a}; }
};

struct Input {
    Link link = Link::Wired;
    Axes sticks{};  // -255..255
    bool valid = false;
    bool centered = false;  // All three axes settled at rest.
    Action action = Action::None;
    bool aDown = false, otherKey = false;  // Continuous input for the waiting screen.
};

class Panel {
public:
    // Returns true only when stored X endpoints were corrected for this board.
    bool begin(uint32_t now, const Sample &initial, const Calibration &saved);
    Input sample(uint32_t now, const Sample &raw);
    Stage stage() const { return stage_; }
    unsigned nextEndpoint() const;
    const Calibration &calibration() const { return cal_; }

private:
    struct Switch {
        bool state = false;
        bool candidate = false;
        uint32_t since = 0;
        bool update(uint32_t now, bool pressed);
    };
    void readSticks(uint32_t now, const Axes &adc, Input &out);
    Action buttons(uint32_t now, const Sample &raw, bool centered);

    Calibration cal_{};
    Stage stage_ = Stage::Center;
    bool saved_ = false;
    Axes filtered_{}, anchor_{}, polarity_{}, sticks_{};
    uint32_t boot_ = 0, stillSince_ = 0;
    Switch mode_, a_, b_, func_;
    bool stopHeld_ = false, released_ = false;
    uint32_t lastStop_ = 0, heldSince_ = 0;
    enum class Hold { None, Func, Reset, Done };
    Hold hold_ = Hold::None;
};
}  // namespace rc
