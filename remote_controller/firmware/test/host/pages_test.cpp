#include "Screen.h"

#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>

using namespace rc;
namespace {
constexpr uint32_t now = 5000;

Screen render(const ScreenState &state, const char *name = nullptr) {
    Screen frame;
    frame.render(state, now);
    if (name) {
        const std::string path = std::string(".pio/host-tests/") + name + ".rgb565";
        FILE *out = std::fopen(path.c_str(), "wb");
        assert(out);
        assert(std::fwrite(frame.pixels, sizeof(frame.pixels), 1, out) == 1);
        std::fclose(out);
    }
    return frame;
}

bool same(const Screen &a, const Screen &b) {
    return std::memcmp(a.pixels, b.pixels, sizeof(a.pixels)) == 0;
}

void checkCalibration(ScreenState s) {
    s.sticks = {24, -18, 0};
    s.keys = {false, false, false, true};
    s.keyCounts[3]++;
    s.calibrationProgress = 32;
    const auto early = render(s);
    s.calibrationProgress = 75;
    assert(!same(early, render(s, "page-calibrating")));
    s.calibrationProgress = 0;
    s.keys = {};
    s.sticks = {};
    s.notice = Notice::Calibrated;
    const auto saved = render(s, "page-calibrated");
    s.notice = Notice::Unstable;
    const auto unstable = render(s);
    assert(!same(saved, unstable));
    s.notice = Notice::CalibrationFailed;
    assert(!same(unstable, render(s)));
}
}  // namespace

int main() {
    ScreenState s;
    assert(s.stage == Stage::Starting);
    const auto startup = render(s);
    s.stage = Stage::Fault;
    const auto fault = render(s);
    assert(!same(startup, fault));
    s.stage = Stage::Ready;
    s.health = Health::Ready;
    s.centered = true;
    const auto missing = render(s);
    auto &t = s.sensors;
    t.yaw = {-179.9f, now - 2500, true};
    assert(same(missing, render(s)));  // Never present an expired heading as current.
    t.yaw = {-179.9f, now, true};
    assert(!same(missing, render(s)));
    t.yaw.value = 126;
    t.pitch = {-12, now, true};
    t.roll = {8, now, true};
    t.depth = {1.42f, now, true};
    t.range = {0.68f, now, true};
    t.temperature = {21.6f, now, true};
    const auto idle = render(s, "page-info");
    s.health = Health::Bench;
    s.wiredSwapped = true;
    s.benchReplies = 42;
    const auto bench = render(s, "page-bench");
    assert(!same(idle, bench) && bench.pixels[6 * 128 + 4] == 0x46f5);
    s.cap = 80;
    s.centered = false;
    assert(same(bench, render(s)));  // No speed or arm prompts during bench tests.
    s.benchReplies = UINT32_MAX;
    assert(!same(bench, render(s)));
    s.health = Health::Ready;
    s.wiredSwapped = false;
    s.cap = 255;
    s.centered = true;
    t.depthRelative = true;
    const auto depthOnly = render(s);
    assert(!same(idle, depthOnly));
    t.rangeRelative = true;
    const auto both = render(s);
    assert(!same(depthOnly, both));
    t.imuRelative = true;
    assert(!same(both, render(s)));
    s.armed = true;
    s.outputs = {150, -84, 72};
    s.cap = 160;
    s.link = Link::Radio;
    t.range.value = -0.38f;
    render(s, "page-active");
    t.depth.value = -99.99f;
    t.temperature.value = -99.9f;
    t.roll.value = t.yaw.value = -180;
    render(s);
    s.armed = false;
    s.outputs = {};
    s.notice = Notice::Zeroed;
    s.zeroMask = 1;
    const auto zeroDepth = render(s);
    for (s.zeroMask = 2; s.zeroMask < 8; ++s.zeroMask) assert(!same(zeroDepth, render(s)));
    s.zeroMask = 5;
    t.rangeRelative = false;
    t.range = {};
    t.temperature.value = 21.6f;
    t.depth.value = t.roll.value = t.yaw.value = t.pitch.value = 0;
    render(s, "page-zero");
    for (auto notice : {Notice::Center, Notice::NoSample}) {
        s.notice = notice;
        render(s);
    }

    s.notice = Notice::None;
    s.page = Page::Test;
    s.sticks = {177, -255, 0};
    const auto untouched = render(s);
    s.keyCounts = {1, 4, 2, 3};
    assert(!same(untouched, render(s)));
    s.keys = {false, true, false, true};
    render(s, "page-test");
    checkCalibration(s);
    s.keyCounts.fill(999);
    s.keys.fill(true);
    render(s);

    s.page = Page::Direction;
    const auto defaultDirections = render(s);
    s.selectedMotor = 1;
    const auto selected = render(s);
    assert(!same(selected, defaultDirections));
    s.directionMask = 2;
    const auto changed = render(s);
    assert(!same(selected, changed));
    s.selectedMotor = 3;
    const auto wire = render(s);
    assert(!same(changed, wire));
    s.wiredSwapped = true;
    assert(!same(wire, render(s, "page-direction")));
    for (auto notice : {Notice::Saved, Notice::SaveFailed}) {
        s.notice = notice;
        render(s);
    }

    s.notice = Notice::None;
    s.health = Health::Connecting;
    for (Page page : {Page::Info, Page::Test, Page::Direction}) {
        s.page = page;
        s.pageProgress = 0;
        const auto start = render(s, page == Page::Info ? "page-wait" : nullptr);
        s.pageProgress = 80;
        assert(!same(start, render(s)));
    }
    s.stopping = s.emergency = true;
    const auto alert = render(s);
    s.pageProgress = 0;
    assert(same(alert, render(s)));   // Hold progress cannot obscure the stop notice.
    std::puts("PASS: three LCD pages, readings, calibration, directions, RS485, keys and safety overlays");
}
