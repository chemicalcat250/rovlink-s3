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
static_assert(board::wiredPins(false).tx == 43 && board::wiredPins(false).rx == 44);
static_assert(board::wiredPins(true).tx == 44 && board::wiredPins(true).rx == 43);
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
    assert(!in.valid && !in.centered && panel.stage() == Stage::Fault);
    // Startup can reach the UI and test page without centering or a wizard.
    const Axes center{1990, 2050, 2100};
    raw.adc = {4000, 2050, 2100};
    step(500);
    assert(panel.stage() == Stage::Ready && in.valid && !in.centered);
    const Calibration saved = panel.calibration();
    assert(validCalibration(saved));
    assert(normalize(0, saved[0]) == 255 && normalize(4095, saved[0]) == -255);
    assert(normalize(0, saved[1]) == 255 && normalize(4095, saved[1]) == -255);
    assert(normalize(4095, saved[2]) == 255 && normalize(0, saved[2]) == -255);
    const AxisRange asymmetric{600, 2000, 4000};
    assert(normalize(1300, asymmetric) == -normalize(3000, asymmetric));
    assert(!validCalibration({}));
    raw.adc = center;
    step(5);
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
    assert(in.sticks == Axes{} && in.centered);
    raw.adc = {};
    step(5);
    assert(!in.valid && !in.centered);
    raw.adc = {1600, 2050, 2100};
    step(1000);
    assert(in.valid && !in.centered);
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
    assert(panel.stage() == Stage::Ready);
}

void testLeftXMigration() {
    const Calibration previous{{{1, 2014, 4094}, {1, 1977, 4094}, {1, 1887, 4094}}};
    Sample raw{{2014, 1977, 1887}, false, false, false, false};
    Panel panel;
    const bool corrected = panel.begin(0, raw, previous);
    assert(corrected);
    const Calibration saved = panel.calibration();
    assert(saved[0].negative == 4094 && saved[0].positive == 1);
    for (unsigned i = 0; i < 3; ++i) {
        assert(saved[i].center == previous[i].center);
        if (i == 0) continue;
        assert(saved[i].negative == previous[i].negative && saved[i].positive == previous[i].positive);
    }
    assert(!panel.begin(0, raw, saved));  // A second boot must not invert X again.
    uint32_t now = 0;
    auto move = [&](int adc) {
        raw.adc[0] = adc;
        Input in;
        for (int i = 0; i < 200; ++i) in = panel.sample(now += 5, raw);
        assert(in.valid && !in.sticks[1] && !in.sticks[2]);
        return in.sticks[0];
    };
    assert(move(2014) == 0 && move(4095) == -255 && move(2014) == 0 && move(0) == 255);
    raw.func = true;
    assert(panel.begin(0, raw, previous));  // Boot keys cannot replace saved Y directions.
    assert(panel.calibration()[1].positive == previous[1].positive);
}

void testNeutralAndCalibration() {
    // With 2000 ADC counts of span, 233 counts map to 10 on the existing
    // normalized scale, 240 to 11. Both signs share the inclusive boundary.
    const AxisRange axis{0, 2000, 4000};
    for (int direction : {-1, 1}) {
        assert(normalize(2000 + direction * 233, axis) == 0);
        assert(normalize(2000 + direction * 240, axis) == direction * 11);
    }
    // Preserve proportional control up to the outer margin in both directions.
    for (AxisRange r : {AxisRange{0, 2048, 4095}, AxisRange{400, 2010, 3650}}) {
        for (int endpoint : {r.negative, r.positive}) {
            const int dir = endpoint > r.center ? 1 : -1;
            const int full = std::abs(endpoint - r.center) * (r.negative == 0 ? 75 : 95) / 100;
            int previous = 0;
            for (int d = 0; d <= 2048; ++d) {
                const int value = dir * normalize(r.center + dir * d, r);
                assert(previous <= value && value <= 255);
                assert((value == 255) == (d >= full));
                previous = value;
            }
        }
    }
    Panel panel;
    Sample raw{{2000, 2000, 2000}, false, false, false, false};
    const Calibration saved{{{4000, 2000, 0}, axis, axis}};
    uint32_t t = UINT32_MAX - 3100;
    panel.begin(t, raw, saved);
    Input in;
    int saves = 0, failures = 0;
    auto step = [&](int ms, Page page = Page::Test) {
        for (int i = 0; i < ms; i += 5) {
            in = panel.sample(t += 5, raw, page);
            if (in.action == Action::Save) ++saves;
            if (in.action == Action::Unstable) ++failures;
        }
    };
    step(305);
    for (int n = 0; n < 80; ++n) {
        raw.adc = n % 2 ? Axes{2233, 1767, 2233} : Axes{1767, 2233, 1767};
        step(5);
        assert(in.valid && in.centered && in.sticks == Axes{});
    }
    raw.adc = {3900, 3600, 2000};
    step(5);  // One large spike is rejected.
    assert(in.centered && !in.rawCentered && in.sticks == Axes{});
    step(120);
    assert(!in.centered && in.sticks[0] < 0 && in.sticks[1] > 0);
    raw.adc = {2000, 2000, 2000};
    step(5);
    assert(in.centered && in.sticks == Axes{});
    raw.adc = {2320, 1710, 2250};
    step(200);
    assert(!in.centered);
    raw.a = true;
    step(2000);
    assert(saves == 0 && in.calibrationProgress == 99);
    raw.a = false;
    step(60);
    assert(saves == 0 && !in.calibrationProgress);
    raw.a = true;
    step(1730);
    raw.adc[0] = 4050; // A transient must not replace the real midpoint.
    step(10);
    raw.adc[0] = 2320;
    step(2600);
    assert(saves == 1 && failures == 0 && in.centered && in.sticks == Axes{});
    const auto updated = panel.calibration();
    for (unsigned i = 0; i < 3; ++i) {
        assert(updated[i].center == raw.adc[i]);
        assert(updated[i].positive == saved[i].positive && updated[i].negative == saved[i].negative);
    }
    raw.a = false;
    step(60);
    raw.a = true;
    for (int n = 0; n < 210; ++n) {
        raw.adc[1] = n % 2 ? 1700 : 2350;
        step(10);
    }
    assert(saves == 1 && failures == 1 && panel.calibration()[1].center == 1710);
    raw.a = false;
    step(60);
    raw.a = true;
    raw.adc[1] = 3800;
    step(2200);
    assert(saves == 1 && failures == 2 && panel.calibration()[1].center == 1710);
    raw.a = false;
    step(60);
    raw.adc = {1990, 1980, 2090};
    raw.a = true;
    step(2100, Page::Info);
    assert(saves == 1 && failures == 2);
    raw.a = false;
    step(60);
    raw.a = true;
    step(1200);
    raw.b = true;
    step(100);
    raw.b = false;
    step(2100);
    assert(saves == 1 && failures == 2);
    panel.restoreCalibration(saved);
    assert(panel.calibration()[0].center == 2000);
    for (unsigned cadence : {7U, 8U, 13U}) {
        raw.a = false;
        panel.begin(t, raw, saved);
        step(350);
        raw.a = true;
        unsigned savedCount = 0;
        for (unsigned ms = 0; ms < 2400; ms += cadence) {
            in = panel.sample(t += cadence, raw, Page::Test);
            if (in.action == Action::Save) ++savedCount;
            assert(in.action != Action::Unstable);
        }
        assert(savedCount == 1 && panel.calibration()[0].center == 1990);
    }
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

void testBench() {
    Rig r;
    r.remote = Remote{};
    r.now = 0;
    assert(r.remote.wiredSwapped() && r.remote.port() == Link::Wired);
    auto handshake = [&] {
        assert(r.tick(300) == "HELLO");
        r.rx("ACK,HELLO\n", Link::Wired);
        assert(r.tick(10) == "LINK");
        r.rx("LINK,NONE,BENCH\n", Link::Wired);
        assert(r.remote.health() == Health::Connecting);
        assert(r.tick(10) == "STATUS");
    };
    handshake();
    r.rx("STATUS,M1,OFF,0,F;\n", Link::Wired);
    assert(!r.remote.benchReplies() && r.remote.health() == Health::Connecting);
    Rig moving = r, locked = r;
    moving.rx("STATUS,M1,ON,1,F;M2,OFF,0,F;M4,OFF,0,F;ESTOP,0\n", Link::Wired);
    assert(moving.remote.health() == Health::Busy && !moving.remote.benchReplies());
    locked.rx("STATUS,M1,OFF,0,F;M2,OFF,0,F;M4,OFF,0,F;ESTOP,1\n", Link::Wired);
    assert(locked.remote.health() == Health::Locked && locked.tick(10, Action::Reset).empty());
    r.rx(idle, Link::Wired);
    assert(r.remote.health() == Health::Bench && r.remote.benchReplies() == 1);
    for (auto action : {Action::KeyA, Action::Arm, Action::Reset, Action::Speed}) {
        assert(r.tick(10, action).empty() && !r.remote.armed());
    }
    r.remote.enableTelemetry();
    assert(r.tick(90) == "SENS,DEPTH");
    r.rx("SENS,DEPTH,0,20,111,22,1,101,0,IDLE\n", Link::Wired);
    assert(r.remote.telemetry().depth.valid && r.remote.benchReplies() == 1);
    assert(r.tick(90) == "SENS,RANGE");
    assert(r.tick(250).empty() && r.remote.health() == Health::Connecting);
    handshake();
    r.rx(idle, Link::Wired);
    assert(r.remote.health() == Health::Bench && r.remote.benchReplies() == 2);
    assert(r.tick(10, Action::Emergency) == "ESTOP");
}

void testOffline() {
    Rig r;
    assert(r.tick() == "HELLO");
    assert(r.tick(3500).empty() && !r.remote.selfTest());
    assert(r.tick(300) == "HELLO");
    assert(r.tick(5, Action::NextPage).empty() && r.remote.selfTest());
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
    assert(peer.tick(2000) == "LINK");
    assert(!peer.remote.selfTest() && !peer.remote.armed());
    peer.in.aDown = false;
    peer.rx("LINK,NONE,READY\n");
    assert(peer.tick(30) == "STATUS");
    peer.rx(idle);
    // Stick deflection on the very last A debounce sample can precede
    // the filtered readout by one sample. It must still block arming.
    peer.in.rawCentered = false;
    peer.tick(5, Action::KeyA);
    assert(!peer.remote.armed());
    peer.in.rawCentered = true;
    peer.tick(30, Action::KeyA);
    assert(peer.remote.armed());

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
    testNeutralAndCalibration();
    testDrive();
    testBench();
    testOffline();
    testWaitingInterrupted();
    testLossAndPreemption();
    testDelayedPollAndPageInterlock();
    testMissingRange();
    std::puts("PASS: panel, calibration, offline isolation, mixer, framing, timeouts, stop priority and handover");
}
