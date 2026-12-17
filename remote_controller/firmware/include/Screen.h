#pragma once

#include "Remote.h"

namespace rc {

// Plain values only. The SPI task never accesses the live controller.
struct ScreenState {
    Link link = Link::Wired;
    Health health = Health::Connecting;
    Stage stage = Stage::Center;
    Page page = Page::Info;
    Notice notice = Notice::None;
    unsigned zeroMask = 0;
    int cap = 80;
    bool armed = false, centered = false, stopping = false, emergency = false;
    bool saveFailed = false, selfTest = false;
    unsigned endpoint = 0;
    unsigned pageProgress = 0;
    unsigned selectedMotor = 0, directionMask = 0;
    std::array<unsigned, 4> keyCounts{};
    Axes adc{}, sticks{}, outputs{};
    Keys keys{};
    Telemetry sensors;
};

ScreenState snapshot(const Remote &remote, const Panel &panel, const Sample &raw,
                     const Input &in, uint32_t now);

struct Screen {
    static constexpr int size = 128;
    uint16_t pixels[size * size];
    void render(const ScreenState &state, uint32_t now);
};

bool beginLcd();
void postLcd(const ScreenState &state);

}  // namespace rc
