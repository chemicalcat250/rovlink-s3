#include "Screen.h"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <string>

using namespace rc;
namespace {
constexpr uint32_t now = 5000;
Screen frame{};

void save(const char *name, const ScreenState &s) {
    frame.render(s, now);
    const std::string path = std::string(".pio/host-tests/") + name + ".rgb565";
    FILE *file = std::fopen(path.c_str(), "wb");
    assert(file);
    assert(std::fwrite(frame.pixels, sizeof(frame.pixels), 1, file) == 1);
    std::fclose(file);
}

void testTelemetry() {
    Telemetry t;
    t.readDepth("SENS,DEPTH,0,120,118.32,22.0,1.733,101.33,1,OK", 4800);
    assert(t.depth.fresh(now) && t.depth.sampled == 4680 && t.zeroed);
    assert(t.temperature.value == 22 && !t.temperature.fresh(7180));
    t.readRange("SENS,RANGE,0,100,560", 40);
    assert(t.range.fresh(42) && !t.range.fresh(2490));
    t.readRange("SENS,RANGE,5,30,560", now);
    assert(!t.range.valid);
    for (const char *bad : {"0,-1,", "0,2500,560", "0,0,nan", "0,1,250,more", "0,2,9999"}) {
        t.readRange((std::string("SENS,RANGE,") + bad).c_str(), now);
        assert(!t.range.valid);
    }
    for (const char *bad : {"0,-1,,,,100,0,IDLE", "2,10,111,22,1,101,1,OK",
                            "0,0,111,22,nan,101,1,OK", "0,0,111,22,1,101,1,OKoops"}) {
        t.readDepth((std::string("SENS,DEPTH,") + bad).c_str(), now);
        assert(!t.depth.valid && !t.temperature.valid);
    }
}

void testStopWhilePolling() {
    for (const Action action : {Action::Emergency, Action::Stop, Action::None}) {
        Remote rc(Link::Radio);
        Input in{{}, true, true, Action::None};
        uint32_t time = 0;
        auto query = [&](const char *expected, const std::string &reply) {
            const char *cmd = rc.tick(time, in);
            assert(cmd && expected == std::string(cmd));
            for (char c : reply) rc.receive(rc.port(), c, time + 110);
            time += 140;
        };
        query("HELLO", "ACK,HELLO\n");
        query("LINK", "LINK,NONE,READY\n");
        query("STATUS", "STATUS,M1,OFF,0,F;M2,OFF,0,F;M4,OFF,0,F;ESTOP,0\n");
        in.action = Action::Arm;
        assert(!rc.tick(time, in) && rc.armed());
        in.action = Action::None;
        in.centered = false;
        in.sticks = {0, 255, 0};
        time += 50;
        query("MOVE,FWD,5", "OK,MOTION,FWD,5\n");
        // A stopped event must preempt telemetry even with a stable stick.
        in.sticks = {0, 29, 0};  // 5 PWM after input shaping.
        rc.enableTelemetry();
        time += 180;
        query("SENS,DEPTH", "");
        in.action = action;
        if (action == Action::None) in.sticks = {};
        const char *stop = rc.tick(time, in);
        assert(stop && std::string(stop) == (action == Action::Emergency ? "ESTOP" : "MOVE,STOP"));
        for (char c : std::string("SENS,DEPTH,0,15,102,28,0.2,101,0,IDLE\n"))
            rc.receive(rc.port(), c, time + 20);
        assert(rc.stopping() && !rc.telemetry().depth.valid);
    }
}

void testOfflineScreen() {
    Sample raw{{2000, 2000, 2000}, false, false, false, false};
    Panel panel;
    panel.begin(0, raw, {});
    Remote remote;
    Input in;
    uint32_t t = 0;
    auto step = [&](unsigned ms) {
        for (unsigned i = 0; i < ms; i += 5) {
            in = panel.sample(t += 5, raw);
            const char *cmd = remote.tick(t, in);
            assert(!cmd || (!remote.selfTest() && std::string(cmd) == "HELLO"));
        }
    };
    step(800);
    // Visit the left stop first. This must not teach X the wrong polarity.
    for (int &axis : raw.adc) {
        for (int pos : {3800, 200, 2000}) {
            axis = pos;
            step(200);
        }
    }
    step(500);
    assert(panel.stage() == Stage::Confirm);
    raw.a = true;
    step(100);
    raw.a = false;
    step(100);
    auto s = snapshot(remote, panel, raw, in, t);
    assert(s.selfTest && s.stage == Stage::Ready && s.centered && !s.armed);
    assert(s.link == Link::Wired && s.keys == Keys{} && s.sticks == Axes{});
    save("test-center", s);
    raw.stop = raw.func = true;
    raw.adc = {0, 0, 2000};
    step(200);
    s = snapshot(remote, panel, raw, in, t);
    assert(s.link == Link::Wired && (s.keys == Keys{true, false, true, false}));
    assert((s.sticks == Axes{255, -255, 0}) && !s.armed && !s.stopping);
    save("selftest", s);
    raw.stop = raw.func = false;
    raw.b = raw.a = true;
    raw.adc = {4095, 2000, 4095};
    step(200);
    s = snapshot(remote, panel, raw, in, t);
    assert((s.keys == Keys{false, true, false, true}));
    assert((s.sticks == Axes{-255, 0, 255}) && !s.armed && !s.stopping);
    save("test-keys", s);
}

void testWaitingHold() {
    const Calibration saved{{{4094, 2014, 1}, {1, 1977, 4094}, {1, 1887, 4094}}};
    Sample raw{{2014, 1977, 1887}, false, false, false, false};
    Panel panel;
    Remote remote;
    uint32_t t = UINT32_MAX - 3500;
    panel.begin(t, raw, saved);
    Input in;
    auto step = [&](unsigned ms) {
        for (unsigned i = 0; i < ms; i += 5) {
            in = panel.sample(t += 5, raw);
            const char *cmd = remote.tick(t, in);
            assert(!cmd || (!remote.selfTest() && std::string(cmd) == "HELLO"));
            assert(!remote.armed());
        }
    };
    step(900);
    assert(in.valid && !remote.selfTest());
    raw.func = true;
    step(2000);  // 1995 ms since the first sample.
    assert(!remote.selfTest() && remote.pageProgress() == 99);
    raw.func = false;
    step(60);
    assert(remote.pageProgress() == 0);
    raw.func = true;
    step(100);  // HELLO timeout must not restart the timer.
    step(905);
    auto s = snapshot(remote, panel, raw, in, t);
    assert(s.pageProgress == 50 && s.link == Link::Wired && !s.selfTest);
    save("connect-hold", s);
    step(995);
    assert(!remote.selfTest());
    step(5);
    assert(remote.selfTest() && !remote.stopping());
    raw.func = false;
    step(4000);
    assert(remote.selfTest() && panel.stage() == Stage::Ready);
}

void testScreens() {
    ScreenState s;
    s.adc = {2140, 3364, 1950};
    save("center", s);
    s.stage = Stage::Travel;
    for (s.endpoint = 0; s.endpoint <= 6; ++s.endpoint) frame.render(s, now);
    s.endpoint = 2;
    save("travel", s);
    s.endpoint = 6;
    s.adc = {2040, 2010, 2152};
    s.stage = Stage::Confirm;
    s.centered = true;
    save("save", s);
    s.stage = Stage::Ready;
    save("connect", s);
    s.health = Health::Ready;
    save("standby", s);
    s.link = Link::Radio;
    s.armed = true;
    s.cap = 160;
    s.outputs = {130, -40, 70};
    s.sensors.readDepth("SENS,DEPTH,0,16,115.25,21.6,1.42,101.33,1,OK", now);
    s.sensors.readRange("SENS,RANGE,0,30,640", now);
    save("active", s);
    s.outputs = {255, -255, 255};
    s.cap = 255;
    s.sensors.depth.value = -9.998f;
    s.sensors.temperature.value = -27.8f;
    s.sensors.zeroed = false;
    save("limits", s);
    s.armed = false;
    s.stopping = s.emergency = true;
    save("stopping", s);
    s.stopping = s.emergency = false;
    s.health = Health::Locked;
    save("locked", s);
    s.health = Health::Busy;
    frame.render(s, now);
    s.health = Health::Fault;
    frame.render(s, now);
    s.health = Health::Ready;
    for (auto msg : {Notice::Zeroed, Notice::NoSample, Notice::Center}) {
        s.notice = msg;
        frame.render(s, now);
    }
}
}  // namespace

int main() {
    testTelemetry();
    testStopWhilePolling();
    testOfflineScreen();
    testWaitingHold();
    testScreens();
    std::puts("PASS: LCD frames, sensor validity and stop preemption during telemetry");
}
