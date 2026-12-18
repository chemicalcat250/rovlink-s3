// Connect the portable RC to the actual sibling rov_firmware command loop.
// Only Arduino hardware, the clock and sensor sampling are replaced.
#include "Remote.h"
#include "SensorReadings.h"
#include <driver/gpio.h>
#include <driver/uart.h>

#include <algorithm>
#include <array>
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

void setup();
void loop();

HardwareSerial Serial0, Serial1;
UsbConsole Serial;

namespace {
using namespace rc;
uint32_t now = 0;
std::array<int, 6> pwm{};
SensorReadings *sensors = nullptr;
bool fault = false;
bool depthFail = false;
Remote remote;
Input input{{}, true, true, Action::None};
Panel panel;
Sample raw{};
bool usePanel = false;
std::vector<std::string> logLines;
bool dropRadioReply = false;
bool wiredConnected = true;
#if ROV_LINK_TEST
std::vector<std::string> replies;
#endif

HardwareSerial &port(Link link) { return link == Link::Radio ? Serial1 : Serial0; }

void inject(Link link, std::string line) {
    line += '\n';
    auto &fifo = port(link).incoming;
    fifo.insert(fifo.end(), line.begin(), line.end());
}

void pump(unsigned duration, Action action = Action::None) {
    for (unsigned i = 0; i < duration; ++i) {
        for (Link link : {Link::Wired, Link::Radio}) {
            auto &bytes = port(link).sent;
            if (link == Link::Wired ? wiredConnected : !dropRadioReply) {
                for (unsigned char b : bytes) {
#if ROV_LINK_TEST
                    if (const char *line = remote.receive(link, b, now)) replies.emplace_back(line);
#else
                    remote.receive(link, b, now);
#endif
                }
            }
            bytes.clear();
        }
        if (now % 5 == 0) {
            if (usePanel) {
                input = panel.sample(now, raw, remote.page());
            } else {
                input.action = action;
                action = Action::None;
                input.centered = input.sticks == Axes{};
            }
            if (const char *cmd = remote.tick(now, input)) {
                logLines.emplace_back(cmd);
                if (remote.port() != Link::Wired || wiredConnected) inject(remote.port(), cmd);
            }
        }
        if (now % 40 == 0) {
            robot_yabo_sample_t imu{};
            imu.accel_m_s2[2] = 9.81f;
            imu.quat_wxyz[0] = 1;
            imu.euler_rpy_rad[0] = 0.31f;
            imu.euler_rpy_rad[1] = -0.15f;
            imu.euler_rpy_rad[2] = 0.72f;
            sensors->publishImu(ROBOT_SENSOR_OK, imu, now);
        }
        if (now % 500 == 0) sensors->publishRange(ROBOT_SENSOR_OK, 640, now);
        if (now % 200 == 0)
            sensors->publishDepth(depthFail ? ROBOT_SENSOR_CRC : ROBOT_SENSOR_OK,
                                  {20.0, 103.5}, now - 30, now);
        loop();  // advances the simulated clock 1 ms
    }
}

void expect(int m1, int m2, int m4) {
    // M1 and M2 are inverted by the physical driver, M4 is not.
    const Axes actual{pwm[1] - pwm[0], pwm[3] - pwm[2], pwm[4] - pwm[5]};
    for (int i = 0; i < 6; i += 2) assert(!pwm[i] || !pwm[i + 1]);
    if (actual != Axes{m1, m2, m4}) {
        for (const auto &cmd : logLines) std::fprintf(stderr, " %s", cmd.c_str());
        std::fprintf(stderr, "\ntime=%u expected %d,%d,%d got %d,%d,%d\n", now,
                     m1, m2, m4, actual[0], actual[1], actual[2]);
        std::abort();
    }
}

void joystick(Axes sticks, unsigned ms = 450) {
    input.sticks = sticks;
    pump(ms);
}

bool sent(const std::string &cmd) {
    return std::find(logLines.begin(), logLines.end(), cmd) != logLines.end();
}

#if ROV_LINK_TEST
void testBench() {
    assert(remote.port() == Link::Wired && remote.wiredSwapped());
    remote.enableTelemetry();
    auto checkSession = [] {
        pump(1800);
        assert(remote.health() == Health::Bench && !remote.armed());
        assert(sent("HELLO") && sent("LINK") && sent("STATUS"));
        assert(replies.size() >= 3 && replies[0] == "ACK,HELLO" &&
               replies[1] == "LINK,NONE,BENCH" &&
               replies[2] == "STATUS,M1,OFF,0,F;M2,OFF,0,F;M4,OFF,0,F;ESTOP,0");
        const auto before = remote.benchReplies();
        const auto sample = remote.telemetry().yaw.sampled;
        pump(1500);
        assert(remote.benchReplies() > before && remote.health() == Health::Bench);
        assert(sent("SENS,DEPTH") && sent("SENS,RANGE") && sent("SENS,IMU"));
        const auto &t = remote.telemetry();
        assert(t.depth.fresh(now) && t.temperature.value == 20);
        assert(t.range.fresh(now) && t.range.value == 0.64f);
        assert(t.yaw.fresh(now) && t.yaw.sampled > sample);
        pump(50, Action::Arm);
        assert(!remote.armed());
        joystick({255, 255, 255});
        joystick({});
        assert(!remote.armed() && remote.health() == Health::Bench);
        for (const auto &cmd : logLines)
            assert(cmd == "HELLO" || cmd == "LINK" || cmd == "STATUS" || cmd.rfind("SENS,", 0) == 0);
        expect(0, 0, 0);
    };
    checkSession();
    wiredConnected = false;
    pump(3200);
    assert(remote.health() == Health::Connecting && !remote.armed());
    assert(!remote.telemetry().yaw.fresh(now));
    expect(0, 0, 0);
    logLines.clear();
    replies.clear();
    wiredConnected = true;
    checkSession();
}
#else
void testFromPanel(const Calibration &cal, const Axes &center) {
    usePanel = true;
    raw = {};
    raw.adc = center;
    panel.begin(now, raw, cal);
    pump(900);
    assert(panel.stage() == Stage::Ready && !remote.armed());
    assert(remote.speedLimit() == 255);
    expect(0, 0, 0);
    auto pressA = [] {
        raw.a = true;
        pump(60);
        raw.a = false;
        pump(60);
    };
    pressA();
    assert(remote.armed() && remote.led(now, panel.stage()));
    // Real sticks can stop short of both 12-bit ADC rails.
    raw.adc = {center[0], 400, 3600};
    pump(750);
    expect(255, 255, 255);
    assert((remote.confirmedOutputs() == Axes{255, 255, 255}));
    raw.adc = center;
    pump(5);
    expect(0, 0, 0);
    pump(500);
    raw.adc = {center[0], 3600, 400};
    pump(750);
    expect(-255, -255, -255);
    raw.adc = center;
    pump(500);
    raw.adc[0] = 3600;  // Physical left
    pump(400);
    assert(sent("MOVE,LEFT,255,255"));
    expect(-255, 0, 255);
    raw.adc = center;
    pump(500);
    expect(0, 0, 0);
    raw.adc[0] = 400;   // Physical right
    pump(400);
    assert(sent("MOVE,RIGHT,255,255"));
    expect(255, 0, -255);
    raw.stop = true;
    pump(5);
    expect(0, 0, 0);
    raw.stop = false;
    raw.adc = center;
    pump(600);
    assert(!remote.armed() && remote.health() == Health::Locked);
    raw.func = true;
    pump(100);
    raw.a = true;
    pump(2300);
    assert(remote.health() == Health::Ready && !remote.armed());
    assert(std::count(logLines.begin(), logLines.end(), "RESET") == 1);
    expect(0, 0, 0);
    usePanel = false;
    remote = Remote{};
    input = Input{{}, true, true, Action::None};
    logLines.clear();
}

void testWired() {
    remote.enableTelemetry();
    pump(250);
    assert(remote.health() == Health::Ready && !remote.armed());
    joystick({0, 255, 0});
    expect(0, 0, 0);
    assert(remote.telemetry().depth.fresh(now) && remote.telemetry().temperature.value == 20);
    assert(remote.telemetry().range.fresh(now) && remote.telemetry().range.value == 0.64f);
    pump(50, Action::Arm);
    assert(!remote.armed());
    joystick({});
    assert(remote.speedLimit() == 255);
    pump(50, Action::Speed);
    pump(50, Action::Arm);
    assert(remote.armed() && remote.speedLimit() == 80);
    joystick({0, 255, 0});
    expect(80, 0, 80);
    joystick({0, -255, 0});
    expect(-80, 0, -80);
    joystick({-255, 0, 0});
    expect(-80, 0, 80);
    joystick({255, 0, 0});
    expect(80, 0, -80);
    joystick({0, 0, 255});
    expect(0, 80, 0);
    joystick({0, 0, -255});
    expect(0, -80, 0);
    joystick({-51, 153, -255});
    expect(25, -80, 43);
    joystick({0, -255, 255});
    expect(-80, 80, -80);
    joystick({255, 255, 255});
    expect(80, 80, 0);
    joystick({-255, 255, 255});
    expect(0, 80, 80);
    joystick({0, 255, 0});
    expect(80, 0, 80);
    joystick({});
    expect(0, 0, 0);
    assert(remote.armed() && sent("MOVE,STOP"));
    pump(50, Action::Speed);
    assert(remote.speedLimit() == 160);
    joystick({0, 255, -255});
    expect(160, -160, 160);
    joystick({});
    pump(50, Action::Speed);
    assert(remote.speedLimit() == 255);
    joystick({30, 100, 0});
    expect(77, 0, 45);
    assert(sent("MIXCFG,100") && sent("MOVE,MIX,61,-16"));
    joystick({30, 100, 130});
    expect(77, 130, 45);
    // Cross every combination of signs, zero channels and full strokes.
    // Check the peer's physical PWM pins after each convergence, including
    // changes in input while a previous command is still being processed.
    std::mt19937 rng(33);
    for (int i = 0; i < 300; ++i) {
        const auto axis = [&]() { return int(rng() % 7) * 85 - 255; };
        joystick({axis(), axis(), axis()}, 5 * (1 + rng() % 7));
        const Axes sticks{axis(), axis(), axis()};
        joystick(sticks, 750);
        assert(remote.armed());
        const auto m = mix(sticks, 255).motors;
        expect(m[0], m[1], m[2]);
        logLines.clear();
    }
    joystick({30, 100, 130});
    pump(300, Action::KeyB);
    assert(remote.port() == Link::Wired && !remote.armed());
    expect(0, 0, 0);
    pump(650, Action::KeyB);
    expect(0, 0, 0);
    assert(remote.port() == Link::Radio && !remote.armed() && remote.speedLimit() == 255);
}

// Use real button debounce, the complete remote and both board UARTs.
void testPages() {
    usePanel = true;
    const Axes center{2000, 2000, 2000};
    raw = {center, false, false, false, false};
    const Calibration cal{{{3900, 2000, 100}, {100, 2000, 3900}, {100, 2000, 3900}}};
    panel.begin(now, raw, cal);
    remote.enableTelemetry();
    pump(1300);
    auto press = [](bool &key, unsigned duration = 55) {
        key = true;
        pump(duration);
        key = false;
        pump(65);
    };
    assert(remote.health() == Health::Ready && remote.port() == Link::Wired);
    logLines.clear();
    press(raw.stop);
    assert(remote.zeroMask() == 7 && remote.notice(now) == Notice::Zeroed);
    assert(!sent("ZERO,DEPTH") && !sent("ESTOP") && !remote.armed());
    press(raw.func, 1995);  // Cancel a near-complete hold. No gear or page change.
    assert(remote.page() == Page::Info && remote.speedLimit() == 255);
    press(raw.func);
    assert(remote.page() == Page::Info && remote.speedLimit() == 80);
    press(raw.a);
    assert(remote.armed());
    raw.adc[1] = 3900;
    pump(400);
    expect(80, 0, 80);
    press(raw.func, 4500);  // Stop, verify LINK/STATUS, then change exactly once.
    assert(remote.page() == Page::Test && !remote.armed());
    assert(sent("MOVE,STOP") && sent("LINK") && sent("STATUS"));
    expect(0, 0, 0);
    logLines.clear();
    press(raw.a);
    press(raw.b);
    press(raw.stop);
    press(raw.func);
    assert((remote.keyCounts() == std::array<unsigned, 4>{1, 1, 1, 1}));
    assert(remote.port() == Link::Wired && input.sticks[1] == 255);
    // No startup wizard. An off-center reading never blocks access to
    // calibration. Long A in the offline page is the only way to change it.
    raw.adc = {2310, 2370, 1660};
    pump(100);
    assert(!input.centered);
    press(raw.a, 2150);
    assert(panel.calibration()[0].center == 2310 && input.centered);
    assert(!remote.armed() && !remote.stopping());
    remote.calibrationSaved(true, now);
    assert(remote.notice(now) == Notice::Calibrated);
    raw.adc = center;
    press(raw.a, 2100);
    assert(panel.calibration()[1].center == 2000 && input.centered);
    raw.adc[1] = 3900;
    press(raw.func, 2100);
    assert(remote.page() == Page::Direction && remote.selectedMotor() == 0);
    press(raw.a);
    assert(!remote.directionMask() && remote.notice(now) == Notice::Center);
    raw.adc = center;
    pump(500);
    press(raw.a, 900);  // No autorepeat.
    assert(remote.directionMask() == 1);
    remote.directionSaved(true, now);
    press(raw.b);
    assert(remote.selectedMotor() == 1);
    press(raw.a);
    assert(remote.directionMask() == 3);
    remote.directionSaved(false, now);
    assert(remote.directionMask() == 1 && remote.notice(now) == Notice::SaveFailed);
    press(raw.b);
    assert(remote.selectedMotor() == 2);
    press(raw.b);
    assert(remote.selectedMotor() == 3 && remote.wiredSwapped());
    press(raw.a);
    assert(!remote.wiredSwapped() && remote.directionMask() == 1);
    remote.directionSaved(false, now);
    assert(remote.wiredSwapped() && remote.directionMask() == 1);
    press(raw.a);
    remote.directionSaved(true, now);
    assert(!remote.wiredSwapped() && remote.port() == Link::Wired);
    Remote restarted;
    restarted.loadWiredSwap(remote.wiredSwapped());
    assert(!restarted.wiredSwapped() && !restarted.armed());
    press(raw.b);
    assert(remote.selectedMotor() == 0);
    assert(logLines.empty());  // Includes the entire diagnostic and setup interval.
    press(raw.func, 2050);
    pump(500);
    assert(remote.page() == Page::Info && !remote.armed() && remote.health() == Health::Ready);
    assert(remote.speedLimit() == 80);
    assert(remote.telemetry().depthRelative && remote.telemetry().imuRelative);
    press(raw.a);
    raw.adc[1] = 3900;
    pump(400);
    expect(-80, 0, 80);  // Only M1 was reversed.
    press(raw.b);
    expect(0, 0, 0);
    assert(remote.port() == Link::Wired && !remote.armed());
    raw.adc = center;
    pump(500);
    press(raw.b, 500);
    assert(remote.port() == Link::Radio && !remote.armed());
    assert(remote.speedLimit() == 80);
    assert(!remote.telemetry().imuRelative && !remote.telemetry().depthRelative);
    press(raw.b);
    assert(remote.port() == Link::Wired && !remote.armed());
    pump(400);
    raw.stop = true;
    pump(5);
    raw.a = true;  // Chord with STOP first must also lock immediately.
    pump(5);
    assert(sent("ESTOP") && !remote.armed());
    raw.stop = raw.a = false;
    pump(300);
    assert(remote.health() == Health::Locked);
    raw.func = true;
    pump(60);
    press(raw.a, 2100);
    raw.func = false;
    pump(300);
    assert(remote.health() == Health::Ready && !remote.armed());
    assert(remote.speedLimit() == 80);
    usePanel = false;
    remote = Remote{};
    input = Input{{}, true, true, Action::None};
    logLines.clear();
}

void testWireless() {
    joystick({}, 600);
    assert(remote.health() == Health::Ready);
    pump(100, Action::Arm);
    joystick({0, 255, 0}, 1750);
    expect(255, 0, 255);
    joystick({}, 600);
    expect(0, 0, 0);
    pump(100, Action::Speed);
    assert(remote.speedLimit() == 80);
    logLines.clear();
    joystick({51, 153, 255}, 1750);
    expect(43, 80, 25);
    assert(sent("M2,ON") && sent("STATUS"));
    joystick({51, 153, -255}, 1200);
    expect(43, -80, 25);
    joystick({0, 0, -255}, 600);
    expect(0, -80, 0);
    // Emergency must be transmitted before the in-flight MOVE reply.
    joystick({255, 0, 0}, 50);
    pump(10, Action::Emergency);
    expect(0, 0, 0);
    pump(650);
    assert(remote.health() == Health::Locked && !remote.armed());
    joystick({}, 450);
    pump(550, Action::Reset);
    expect(0, 0, 0);
    assert(remote.health() == Health::Ready && !remote.armed());
    pump(50, Action::Arm);
    dropRadioReply = true;
    joystick({0, -255, 0}, 300);
    // Loss after the initial low-power acceleration step must not
    // cause a second higher command to be transmitted without its ACK.
    expect(-5, 0, -5);
    pump(900);
    expect(0, 0, 0);
    assert(!remote.armed() && remote.stopping());
    dropRadioReply = false;
    pump(1500);
    expect(0, 0, 0);
    assert(!remote.armed() && !remote.stopping());
    joystick({}, 600);
    logLines.clear();
    pump(2500);
    assert(sent("SENS,IMU") && remote.telemetry().yaw.fresh(now));
    input.taps[0] = true;
    pump(5);
    input.taps[0] = false;
    assert(remote.zeroMask() == 7 && remote.notice(now) == Notice::Zeroed);
    assert(!sent("ZERO,DEPTH") && !sensors->snapshot().surfaceZeroed);
    assert(remote.telemetry().depth.value == 0 && remote.telemetry().range.value == 0);
    assert(remote.telemetry().yaw.value == 0);
    depthFail = true;
    pump(2500);
    input.taps[0] = true;
    pump(5);
    input.taps[0] = false;
    assert(remote.zeroMask() == 6 && remote.telemetry().depthRelative);
    assert(!remote.telemetry().depth.valid && !sent("ZERO,DEPTH"));
    expect(0, 0, 0);
}

void testOwnership() {
    inject(Link::Wired, "MOVE,FWD,41");
    logLines.clear();
    pump(1700);
    assert(remote.health() == Health::Busy);
    pump(300, Action::Arm);
    joystick({0, 0, -255}, 300);
    assert(!remote.armed() && !sent("MOVE,STOP"));
    expect(41, 0, 41);
    pump(600, Action::Stop);
    expect(0, 0, 0);
    joystick({});
    pump(100, Action::Arm);
    joystick({0, 255, 0});
    expect(80, 0, 80);
    inject(Link::Wired, "ESTOP");
    pump(1700);
    expect(0, 0, 0);
    assert(!remote.armed() && remote.health() == Health::Locked);
    joystick({});
    pump(700, Action::Reset);
    fault = true;
    setup();
    pump(1900);
    assert(remote.health() == Health::Fault);
    pump(50, Action::Arm);
    assert(!remote.armed());
    expect(0, 0, 0);
}
#endif
}  // namespace

uint32_t millis() { return now; }
uint32_t micros() { return now * 1000; }
void delay(uint32_t duration) { now += duration; }
void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t, uint8_t) {}
void gpio_set_level(gpio_num_t, int) {}
double ledcSetup(uint8_t channel, uint32_t hz, uint8_t) { return fault && !channel ? 0 : hz; }
void ledcAttachPin(uint8_t, uint8_t) {}
void ledcWrite(uint8_t ch, uint32_t duty) { pwm.at(ch) = int(duty); }
int uart_tx_chars(uart_port_t id, const char *data, uint32_t n) {
    auto &serial = id == UART_NUM_0 ? Serial0 : Serial1;
    const auto count = std::min(n, 7U);  // force fragmented replies
    serial.sent.append(data, count);
    return int(count);
}
void startSensors(SensorReadings &readings) {
    sensors = &readings;
    sensors->setDepthTaskAvailable();
}

int main() {
    setup();
    assert(Serial0.rx == 43 && Serial0.tx == 44);
    assert(mockUart(UART_NUM_0).mode == UART_MODE_RS485_HALF_DUPLEX);
    assert(mockUart(UART_NUM_0).rtsPin == 17 && mockUart(UART_NUM_0).boundInRx);
    assert(mockUart(UART_NUM_1).mode == UART_MODE_UART);
    assert(mockUart(UART_NUM_1).rtsPin == UART_PIN_NO_CHANGE);
#if ROV_LINK_TEST
    testBench();
    std::puts("PASS paired bench handshake, disabled motors, telemetry and reconnect");
#else
    testFromPanel({}, {2048, 2048, 2048});
    testFromPanel({{{3650, 2010, 400}, {3650, 2060, 400}, {400, 2140, 3650}}},
                  {2010, 2060, 2140});
    testPages();
    testWired();
    testWireless();
    testOwnership();
    std::puts("PASS: paired RC + ROV loops, output directions, concurrent axes, LoRa timing, link arbitration, loss, ESTOP, zero and PWM fault");
#endif
}
