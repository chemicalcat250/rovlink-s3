#pragma once

#include <stdint.h>
#include <array>

namespace rc {

enum class Link { Wired, Radio };
enum class Page { Info, Test, Direction };
enum class Action { None, Emergency, Stop, Arm, Speed, Reset, Save, Unstable,
                    KeyStop, KeyB, KeyA, NextPage };
enum class Stage { Starting, Ready, Fault };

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
    bool stop, b, func, a;  // true when pressed
    Keys keys() const { return {stop, b, func, a}; }
};

struct Input {
    Axes sticks{};  // -255..255
    bool valid = false;
    bool centered = false;  // Filtered axes in the inclusive neutral band.
    Action action = Action::None;
    bool aDown = false, stopDown = false;
    Keys taps{};  // Debounced down edges, including simultaneous presses in Test.
    unsigned pageProgress = 0, calibrationProgress = 0;
    bool rawCentered = true;  // Check the current sample at the instant of arming.
};

class Panel {
public:
    // Returns true only when stored X endpoints were corrected for this board.
    bool begin(uint32_t now, const Sample &initial, const Calibration &saved);
    Input sample(uint32_t now, const Sample &raw, Page page = Page::Info);
    Stage stage() const { return stage_; }
    const Calibration &calibration() const { return cal_; }
    void restoreCalibration(const Calibration &previous);

private:
    struct Switch {
        bool state = false;
        bool candidate = false;
        uint32_t since = 0;
        bool update(uint32_t now, bool pressed);
    };
    void readSticks(uint32_t now, const Axes &adc, Input &out);
    Action buttons(uint32_t now, const Sample &raw, Input &out, Page page);
    Action calibrate(uint32_t now, const Axes &adc, Input &out);

    Calibration cal_{};
    Stage stage_ = Stage::Starting;
    Axes filtered_{}, latest_{}, previous_{}, sticks_{};
    uint32_t boot_ = 0;
    std::array<Axes, 41> samples_{};
    unsigned count_ = 0;
    uint32_t sampleAt_ = 0;
    Switch a_, b_, func_, stop_;
    bool stopHeld_ = false, stopChord_ = false, released_ = false;
    uint32_t lastStop_ = 0, heldSince_ = 0;
    enum class Hold { None, Func, Reset, Calibrate, Done };
    Hold hold_ = Hold::None;
};
}  // namespace rc
