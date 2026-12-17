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
Input input{Link::Wired, {}, true, true, Action::None};
Panel panel;
Sample raw{};
bool usePanel = false;
std::vector<std::string> logLines;
bool dropRadioReply = false;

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
            if (!dropRadioReply || link == Link::Wired)
                for (unsigned char b : bytes) remote.receive(link, b, now);
            bytes.clear();
        }
        if (now % 5 == 0) {
            if (usePanel) {
                input = panel.sample(now, raw);
            } else {
                input.action = action;
                action = Action::None;
                input.centered = input.sticks == Axes{};
            }
            if (const char *cmd = remote.tick(now, input)) {
                logLines.emplace_back(cmd);
                inject(remote.port(), cmd);
            }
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

void testFromPanel() {
    usePanel = true;
    const Axes center{2010, 2060, 2140};
    raw.adc = center;
    panel.begin(now, raw, {});
    pump(900);
    assert(panel.stage() == Stage::Travel);
    for (int axis = 0; axis < 3; ++axis) {
        assert(panel.nextEndpoint() == unsigned(2 * axis));
        raw.adc[axis] = axis == 2 ? 3750 : 400;
        pump(200);
        assert(panel.nextEndpoint() == unsigned(2 * axis));
        raw.adc = center;
        pump(150);
        assert(panel.nextEndpoint() == unsigned(2 * axis + 1));
        raw.adc[axis] = axis == 2 ? 400 : 3750;
        pump(200);
        raw.adc = center;
        pump(500);
        expect(0, 0, 0);
    }
    assert(panel.stage() == Stage::Confirm);
    assert(panel.nextEndpoint() == 6);
    auto pressA = [] {
        raw.a = true;
        pump(60);
        raw.a = false;
        pump(60);
    };
    pressA();
    assert(!remote.armed() && panel.stage() == Stage::Ready);
    pressA();
    assert(remote.armed() && remote.led(now, panel.stage()));
    raw.adc = {2010, 400, 3750};
    pump(500);
    expect(80, 80, 80);
    raw.adc = center;
    pump(5);
    expect(0, 0, 0);
    pump(500);
    raw.adc[0] = 3750;  // Physical left
    pump(200);
    assert(sent("MOVE,LEFT,80,80"));
    expect(-80, 0, 80);
    raw.adc = center;
    pump(500);
    expect(0, 0, 0);
    raw.adc[0] = 400;   // Physical right
    pump(200);
    assert(sent("MOVE,RIGHT,80,80"));
    expect(80, 0, -80);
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
    expect(32, -80, 64);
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
    pump(50, Action::Speed);
    assert(remote.speedLimit() == 255);
    joystick({30, 100, 0});
    expect(130, 0, 70);
    assert(sent("MIXCFG,100") && sent("MOVE,MIX,100,-30"));
    joystick({30, 100, 130});
    expect(130, 130, 70);
    // Cross every combination of signs, zero channels and full strokes.
    // Check the peer's physical PWM pins after each convergence, including
    // changes in input while a previous command is still being processed.
    std::mt19937 rng(33);
    for (int i = 0; i < 300; ++i) {
        const auto axis = [&]() { return int(rng() % 7) * 85 - 255; };
        joystick({axis(), axis(), axis()}, 5 * (1 + rng() % 7));
        const Axes sticks{axis(), axis(), axis()};
        joystick(sticks, 400);
        assert(remote.armed());
        const auto m = mix(sticks, 255).motors;
        expect(m[0], m[1], m[2]);
        logLines.clear();
    }
    joystick({30, 100, 130});
    input.link = Link::Radio;
    pump(650);
    expect(0, 0, 0);
    assert(remote.port() == Link::Radio && !remote.armed() && remote.speedLimit() == 80);
}

void testWireless() {
    joystick({}, 600);
    assert(remote.health() == Health::Ready);
    pump(100, Action::Arm);
    logLines.clear();
    joystick({51, 153, 255}, 1750);
    expect(64, 80, 32);
    assert(sent("M2,ON") && sent("STATUS"));
    joystick({51, 153, -255}, 1200);
    expect(64, -80, 32);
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
    expect(-80, 0, -80);
    pump(900);
    expect(0, 0, 0);
    assert(!remote.armed() && remote.stopping());
    dropRadioReply = false;
    pump(1500);
    expect(0, 0, 0);
    assert(!remote.armed() && !remote.stopping());
    joystick({}, 600);
    logLines.clear();
    pump(3500, Action::Zero);
    assert(sent("ZERO,DEPTH") && sent("SENS,DEPTH") && remote.zero() == ZeroResult::Success);
    assert(remote.telemetry().zeroed && remote.telemetry().depth.value == 0);
    depthFail = true;
    pump(2000, Action::Zero);
    assert(remote.zero() == ZeroResult::Failed && sensors->snapshot().surfaceZeroed);
    assert(!remote.telemetry().depth.valid);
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
    testFromPanel();
    testWired();
    testWireless();
    testOwnership();
    std::puts("PASS: paired RC + ROV loops, output directions, concurrent axes, LoRa timing, link arbitration, loss, ESTOP, zero and PWM fault");
}
