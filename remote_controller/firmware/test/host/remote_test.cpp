#include "Remote.h"
#include "RemoteBoard.h"

#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <string>

using namespace rc;

namespace {
static_assert(board::kAdc[0] == 2 && board::kAdc[1] == 1 && board::kAdc[2] == 4);
static_assert(board::kStop == 17 && board::kB == 7 && board::kFunc == 18 && board::kA == 15);
static_assert(board::kLed == 5);
static_assert(board::kWiredRx == 44 && board::kWiredTx == 43);
static_assert(board::kRadioRx == 47 && board::kRadioTx == 21 && board::kBaud == 115200);

void testPanel() {
    Panel panel;
    Sample raw{};
    uint32_t t = UINT32_MAX - 600;
    panel.begin(t, raw, {});
    Input in;
    auto step = [&](unsigned ms) {
        Action result = Action::None;
        for (unsigned i = 0; i < ms; i += 5) {
            in = panel.sample(t += 5, raw);
            if (in.action != Action::None) {
                assert(result == Action::None);
                result = in.action;
            }
        }
        return result;
    };
    step(1000);
    assert(!in.valid && !in.centered);
    raw.adc = {4000, 2050, 2100};
    step(1000);
    assert(panel.stage() == Stage::Center);
    const Axes center{1990, 2050, 2100};
    raw.adc = center;
    step(700);
    assert(panel.stage() == Stage::Travel);
    for (int i = 0; i < 3; ++i) {
        raw.adc[i] = i == 1 ? 3600 : 150;
        step(150);
        raw.adc[i] = i == 1 ? 100 : 3800;
        step(150);
        raw.adc = center;
        step(600);
        assert(!in.valid);
        if (i < 2) assert(panel.stage() == Stage::Travel);
    }
    assert(panel.stage() == Stage::Confirm);
    raw.a = true;
    assert(step(200) == Action::Save);
    assert(step(100) == Action::None && in.valid);
    raw.a = false;
    step(100);
    const Calibration saved = panel.calibration();
    assert(validCalibration(saved));
    assert(normalize(0, saved[0]) == 255 && normalize(4095, saved[0]) == -255);
    assert(normalize(3600, saved[1]) == 255 && normalize(0, saved[1]) == -255);
    assert(normalize(3800, saved[2]) == -255 && normalize(2070, saved[2]) == 0);
    const AxisRange asymmetric{600, 2000, 4000};
    assert(normalize(1300, asymmetric) == -normalize(3000, asymmetric));
    assert(!validCalibration({}));

    raw.adc = {4095, 2050, 2100};
    panel.begin(t, raw, saved);
    step(1000);
    assert(!in.valid);
    raw.adc = center;
    step(800);
    assert(in.valid && in.centered && in.sticks == Axes{});
    raw.a = true;
    assert(step(10) == Action::None);
    raw.a = false;
    step(30);
    raw.a = true;
    assert(step(200) == Action::KeyA);
    assert(step(200) == Action::None);
    raw.a = false;
    step(60);
    raw.func = true;
    step(60);
    raw.func = false;
    assert(step(60) == Action::Speed);
    raw.func = true;
    assert(step(2400) == Action::NextPage);
    raw.func = false;
    assert(step(60) == Action::None);
    raw.func = true;
    step(60);
    raw.a = true;
    assert(step(2200) == Action::Reset);
    raw.stop = true;
    assert(step(5) == Action::Emergency);
    raw.stop = false;
    step(10);
    raw.stop = true;
    assert(step(1000) == Action::None);
    raw.stop = raw.a = raw.func = false;
    step(100);
    raw.b = true;
    assert(step(150) == Action::KeyB);
    raw.b = false;
    raw.adc[0] = 200;
    step(50);
    assert(in.sticks[0] > 200 && !in.centered);
    raw.adc = center;
    step(5);
    assert(in.sticks == Axes{} && !in.centered);
    raw.adc = {};
    step(5);
    assert(!in.valid && !in.centered);
    raw.adc = {1600, 2050, 2100};
    step(1000);
    assert(!in.valid);
    raw.adc = center;
    step(800);
    assert(in.valid && in.centered);
    raw.func = raw.a = true;
    step(400);
    raw.adc[2] = 1200;
    assert(step(2000) == Action::None);  // Lost neutral during reset chord.
    raw.a = false;
    raw.func = true;
    raw.adc = center;
    panel.begin(t, raw, saved);
    step(1000);
    assert(panel.stage() == Stage::Travel);
}

void testLeftXMigration() {
    const Calibration previous{{{1, 2014, 4094}, {1, 1977, 4094}, {1, 1887, 4094}}};
    Sample raw{{2014, 1977, 1887}, false, false, false, false};
    Panel panel;
    const bool corrected = panel.begin(0, raw, previous);
    assert(corrected && Remote(raw, corrected).selfTest());
    const Calibration saved = panel.calibration();
    assert(saved[0].negative == 4094 && saved[0].positive == 1);
    for (unsigned i = 0; i < 3; ++i) {
        assert(saved[i].center == previous[i].center);
        if (i == 0) continue;
        assert(saved[i].negative == previous[i].negative && saved[i].positive == previous[i].positive);
    }
    assert(!panel.begin(0, raw, saved));  // A second boot must not invert X again.
    assert(!Remote(raw).selfTest());
    uint32_t now = 0;
    auto move = [&](int adc) {
        raw.adc[0] = adc;
        Input in;
        for (int i = 0; i < 200; ++i) in = panel.sample(now += 5, raw);
        assert(in.valid && !in.sticks[1] && !in.sticks[2]);
        return in.sticks[0];
    };
    assert(move(2014) == 0 && move(4095) == -255 && move(2014) == 0 && move(0) == 255);
    raw.stop = true;
    assert(!Remote(raw, corrected).selfTest());
    raw.stop = false;
    raw.func = true;
    assert(!panel.begin(0, raw, previous));  // Explicit recalibration takes precedence.
}

void testDrive() {
    for (const int cap : {80, 160, 255}) {
        for (int x = -255; x <= 255; ++x) {
            for (int y = -255; y <= 255; ++y) {
                const auto t = mix({x, y, x}, cap);
                assert(t.motors[0] == t.forward - t.yaw && t.motors[2] == t.forward + t.yaw);
                for (int value : t.motors) assert(std::abs(value) <= cap);
            }
        }
    }
    assert((mix({255, 0, -255}, 80).motors == Axes{80, -80, -80}));
    Drive d;
    Command c;
    auto t = mix({-100, 155, 100}, 255);
    assert(d.plan(t, c) && std::string(c.text) == "MIXCFG,100");
    assert(d.plan(t, c) && std::string(c.text) == "MOVE,MIX,111,61");
    assert(d.plan(t, c) && std::string(c.text) == "M2,DIR,F");
    assert(d.plan(t, c) && std::string(c.text) == "M2,SPD,100");
    t = mix({-100, 155, -80}, 255);
    assert(d.plan(t, c) && std::string(c.text) == "M2,DIR,R");
    assert(d.plan(t, c) && std::string(c.expected) == "OK,M2,SPEED,80");
    assert(d.plan(t, c) && std::string(c.text) == "M2,ON");
    assert(!d.plan(t, c) && d.outputs() == t.motors);

    // Confirmed duty may be used while accelerating, never when it
    // exceeds a new target. Changing sign must restart DIR/SPD/ON.
    auto next = [&](int up) {
        assert(d.plan(mix({-100, 155, up}, 255), c));
        return std::string(c.text);
    };
    assert(next(20) == "M2,DIR,F");
    assert(next(30) == "M2,SPD,30");
    assert(next(60) == "M2,ON");
    assert(next(90) == "M2,SPD,90");
    assert(next(-80) == "M2,DIR,R");
    assert(next(-70) == "M2,SPD,70");
    assert(next(-20) == "M2,SPD,20");
    assert(next(-20) == "M2,ON");
}

const char *idle = "STATUS,M1,OFF,230,R;M2,OFF,40,F;M4,OFF,0,F;ESTOP,0\n";

struct Rig {
    Remote remote{Link::Radio};
    Input in{{}, true, true, Action::None};
    uint32_t now = UINT32_MAX - 90;
    std::string tick(unsigned ms = 0, Action action = Action::None) {
        in.action = action;
        in.centered = in.sticks == Axes{};
        const char *line = remote.tick(now += ms, in);
        return line ? line : "";
    }
    void rx(const std::string &line, Link link = Link::Radio) {
        for (unsigned char ch : line) remote.receive(link, ch, now);
    }
    void connect() {
        assert(tick() == "HELLO");
        rx("boot chatter\nACK,HELLO\n", Link::Wired);
        rx(std::string(257, 'x') + "ACK,HELLO\n");
        rx(std::string("A\0CK,HELLO\n", 11) + "ACK,HEL\rLO\nACK,HE");
        assert(tick(40).empty());
        rx("LLO\r\n");
        assert(tick(29).empty() && tick(1) == "LINK");
        rx("LINK,NONE,READY\n");
        assert(tick(30) == "STATUS");
        rx("STATUS,M1,OFF,0,F;M2,ON,0,R;M4,OFF,0,F;ESTOP,0\n");
        assert(remote.health() != Health::Ready);
        rx(idle);
        assert(remote.health() == Health::Ready);
        assert(tick(30, Action::Arm).empty() && remote.armed());
        in.sticks = {0, 255, 0};
        assert(tick() == "MOVE,FWD,5");
    }
};

void testOffline() {
    Rig r;
    assert(r.tick() == "HELLO");
    assert(r.tick(3500).empty() && !r.remote.selfTest());
    assert(r.tick(300) == "HELLO");
    r.in.valid = false;  // Save occurs on the final calibration sample.
    assert(r.tick(5, Action::Save).empty() && r.remote.selfTest());
    r.in.valid = true;
    for (Link port : {Link::Radio, Link::Wired, Link::Radio}) {
        for (Action action : {Action::Arm, Action::Speed, Action::KeyB, Action::Stop,
                              Action::Emergency, Action::Reset, Action::Arm}) {
            r.in.sticks = {};
            assert(r.tick(5000, action).empty() && r.remote.port() == Link::Radio);
            r.rx("ACK,HELLO\nLINK,NONE,READY\n" + std::string(idle), port);
            r.in.sticks = {255, -255, 255};
            assert(r.tick(50).empty() && r.remote.selfTest());
            assert(!r.remote.armed() && !r.remote.stopping() && r.remote.confirmedOutputs() == Axes{});
        }
    }

    Sample boot{};
    boot.a = true;
    Remote bench(boot);
    assert(bench.selfTest() && !bench.tick(100, r.in));
    boot.stop = true;
    assert(!Remote(boot).selfTest());
    boot.stop = false;
    boot.b = true;
    assert(!Remote(boot).selfTest());

    Rig seen;
    assert(seen.tick() == "HELLO");
    seen.rx("ACK,HELLO\n");
    assert(seen.tick(30) == "LINK");
    assert(seen.tick(3500).empty());
    assert(seen.tick(300, Action::Save) == "HELLO" && !seen.remote.selfTest());
    Rig pending;
    assert(pending.tick(5, Action::Emergency) == "ESTOP");
    assert(pending.tick(900, Action::Save) == "ESTOP" && !pending.remote.selfTest());
}

void testWaitingInterrupted() {
    Rig peer;
    assert(peer.tick() == "HELLO");
    peer.rx("ACK,HELLO\n");
    assert(peer.tick(30) == "LINK");
    peer.rx("LINK,NONE,READY\n");
    assert(peer.tick(30) == "STATUS");
    peer.in.aDown = true;
    peer.tick(5);
    peer.rx(idle);  // Online before debounce finishes.
    peer.tick(25, Action::Arm);
    peer.tick(2000);
    assert(!peer.remote.selfTest() && !peer.remote.armed());
    peer.in.aDown = false;
    peer.tick(5);

    for (auto action : {Action::Stop, Action::Emergency}) {
        Rig stop;
        stop.in.aDown = true;
        assert(stop.tick() == "HELLO");
        assert(stop.tick(2000, action) == (action == Action::Stop ? "MOVE,STOP" : "ESTOP"));
        stop.tick(2100);
        assert(!stop.remote.selfTest() && stop.remote.stopping());
    }

}

void testLossAndPreemption() {
    Rig r;
    r.connect();
    r.rx("OK,MOTION,FWD,81\n");
    assert(r.tick(100).empty());
    assert(r.tick(750) == "MOVE,STOP" && !r.remote.armed());
    r.rx("OK,MOTION,FWD,5\nOK,M1,OFF\nERR,BUSY\n");
    assert(r.remote.stopping() && r.tick(850) == "MOVE,STOP");
    assert(r.tick(1, Action::Emergency) == "ESTOP");
    r.rx("OK,MOTION,STOP\n");
    assert(r.remote.stopping() && r.tick(850) == "ESTOP");
    r.rx("OK,ESTOP\n");
    assert(r.tick(30) == "LINK");
    r.rx("LINK,NONE,READY\n");
    assert(r.tick(30) == "STATUS");
    r.rx("STATUS,M1,OFF,80,F;M2,OFF,0,F;M4,OFF,0,F;ESTOP,1\n");
    assert(r.remote.health() == Health::Locked);
    assert(r.tick(30, Action::Reset).empty());
    r.in.sticks = {};
    assert(r.tick(30, Action::Arm).empty() && !r.remote.armed());
    assert(r.tick(30, Action::Reset) == "RESET");
    assert(r.tick(3500).empty() && r.tick(300) == "HELLO");

    Rig change;
    change.connect();
    assert(change.tick(5, Action::KeyB) == "MOVE,STOP" && change.remote.port() == Link::Radio);
    assert(change.tick(850) == "MOVE,STOP" && change.remote.port() == Link::Radio);
    assert(change.tick(5, Action::KeyB) == "MOVE,STOP" && change.remote.port() == Link::Wired);
    change.rx("OK,MOTION,STOP\n");
    assert(change.remote.stopping());
    change.rx("OK,MOTION,STOP\n", Link::Wired);
    assert(!change.remote.stopping() && !change.remote.armed());

    Rig release;
    release.connect();
    release.in.sticks = {};
    assert(release.tick(5) == "MOVE,STOP");
    release.rx("OK,MOTION,FWD,5\nOK,MOTION,STOP\n");
    assert(release.tick(30) == "LINK");
    release.rx("LINK,NONE,READY\n");
    assert(release.tick(30) == "STATUS");
    release.rx(idle);
    assert(release.remote.armed());
    assert(release.tick(30, Action::Stop) == "MOVE,STOP" && !release.remote.armed());

    Rig busy;
    busy.connect();
    busy.rx("ERR,BUSY\n");
    assert(!busy.remote.armed() && !busy.remote.stopping());
    assert(busy.tick(100) == "HELLO");

    Rig supply;
    supply.connect();
    supply.in.valid = false;
    assert(supply.tick(5) == "MOVE,STOP" && !supply.remote.armed());

    Rig late;
    late.connect();
    late.rx("OK,MOTION,FWD,5\n");
    assert(late.tick(800) == "STATUS");
    late.rx(idle);  // Other controller stopped while the stick was held.
    assert(!late.remote.armed() && late.tick(30) == "HELLO");
}

void testDelayedPollAndPageInterlock() {
    Rig r;
    r.remote.enableTelemetry();
    assert(r.tick() == "HELLO");
    assert(r.tick(55, Action::KeyB) == "HELLO" && r.remote.port() == Link::Wired);
    r.rx("ACK,HELLO\n");  // A reply on the abandoned link cannot complete the handshake.
    assert(r.tick(30).empty() && r.remote.health() == Health::Connecting);
    assert(r.tick(55, Action::KeyB) == "HELLO" && r.remote.port() == Link::Radio);
    r.rx("ACK,HELLO\n");
    assert(r.tick(30) == "LINK");
    r.rx("LINK,NONE,READY\n");
    assert(r.tick(30) == "STATUS");
    r.rx(idle);
    assert(r.tick(30, Action::KeyA).empty() && r.remote.armed());
    assert(r.tick(220) == "SENS,DEPTH");
    r.in.sticks = {0, 255, 0};
    for (int n = 0; n < 30; ++n) assert(r.tick(5).empty());
    r.rx("SENS,DEPTH,0,5,111,22,1,101,0,IDLE\n");
    assert(r.tick(30) == "MOVE,FWD,5");  // No ramp accumulation during a slow poll.
    assert(r.tick(5, Action::NextPage) == "MOVE,STOP");
    assert(!r.remote.armed() && !r.remote.selfTest());
    r.rx("OK,MOTION,FWD,5\n");
    assert(r.tick(850) == "MOVE,STOP" && !r.remote.selfTest());
    r.rx("OK,MOTION,STOP\n");
    assert(r.tick(30) == "LINK" && !r.remote.selfTest());
    assert(r.tick(2000, Action::NextPage).empty() && !r.remote.selfTest());
    r.rx("LINK,NONE,READY\n");
    assert(r.tick(30) == "STATUS" && !r.remote.selfTest());
    r.rx(idle);
    assert(r.tick(5).empty() && r.remote.selfTest());
}

void testMissingRange() {
    Rig r;
    r.now = 0;
    r.remote.enableTelemetry();
    assert(r.tick() == "HELLO");
    r.rx("ACK,HELLO\n");
    assert(r.tick(30) == "LINK");
    r.rx("LINK,NONE,READY\n");
    assert(r.tick(30) == "STATUS");
    r.rx(idle);
    assert(r.tick(300) == "SENS,DEPTH");
    r.rx("SENS,DEPTH,0,20,111,22,1,101,0,IDLE\n");
    assert(r.tick(300) == "SENS,RANGE");
    r.rx("ERR,UNKNOWN_SENSOR\n");
    assert(r.tick(300) == "SENS,IMU");
    const std::string line = "SENS,IMU,0,4,0.1234567,-0.1234567,9.812345,-0.1234567,"
        "0.1234567,0.1234567,-32767,32767,-32767,0.1234567,0.1234567,-0.1234567,"
        "0.1234567,0.1234567,-0.1234567,0.1234567\r\n";
    assert(line.size() > 128);
    r.rx(line);
    r.in.taps[0] = true;
    assert(r.tick(5).empty());
    assert(r.remote.zeroMask() == 5 && r.remote.notice(r.now) == Notice::Zeroed);
    assert(r.remote.telemetry().depth.value == 0 && r.remote.telemetry().yaw.value == 0);
    assert(!r.remote.telemetry().rangeRelative && !r.remote.armed());
}
}  // namespace

int main() {
    testPanel();
    testLeftXMigration();
    testDrive();
    testOffline();
    testWaitingInterrupted();
    testLossAndPreemption();
    testDelayedPollAndPageInterlock();
    testMissingRange();
    std::puts("PASS: panel, calibration, offline isolation, mixer, framing, timeouts, stop priority and handover");
}
