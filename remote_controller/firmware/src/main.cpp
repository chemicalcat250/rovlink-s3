#include <Arduino.h>
#include <Preferences.h>
#include <esp_log.h>
#include <cstdio>

#include "Remote.h"
#include "RemoteBoard.h"
#include "Screen.h"
#include "WiredPort.h"

#if !ARDUINO_USB_CDC_ON_BOOT || !ARDUINO_USB_MODE
#error "RC V3.3 reserves UART0 for RS-485. Enable native USB Serial/JTAG CDC."
#endif

namespace {
using namespace rc;

Panel panel;
Remote remote;
constexpr char kNamespace[] = "rc-v33";
constexpr char kCalKey[] = "axes-v1";
constexpr char kDirectionKey[] = "motor-flips";
constexpr char kWiredKey[] = "uart0-swap";
uint32_t sampledAt, loggedAt;
uint32_t displayedAt;
bool lcdStarted;
Keys pressed{};

Calibration loadSettings() {
    Preferences prefs;
    Calibration cal{};
    if (prefs.begin(kNamespace, true)) {
        remote.loadDirections(prefs.getUChar(kDirectionKey, 0));
#ifndef ROV_LINK_TEST
        remote.loadWiredSwap(prefs.getBool(kWiredKey, remote.wiredSwapped()));
#endif
        if (prefs.getBytesLength(kCalKey) == sizeof(cal))
            prefs.getBytes(kCalKey, cal.data(), sizeof(cal));
        prefs.end();
    }
    return cal;
}

bool saveSetting(const char *key, uint8_t value) {
    Preferences prefs;
    if (!prefs.begin(kNamespace, false)) return false;
    const auto written = prefs.putUChar(key, value);
    prefs.end();
    return written == 1;
}

bool saveCalibration(const Calibration &cal) {
    Preferences prefs;
    if (!validCalibration(cal) || !prefs.begin(kNamespace, false)) return false;
    const auto saved = prefs.putBytes(kCalKey, cal.data(), sizeof(cal));
    prefs.end();
    return saved == sizeof(cal);
}

Sample readPanel() {
    Sample raw{};
    raw.stop = digitalRead(board::kStop) == LOW;
    raw.b = digitalRead(board::kB) == LOW;
    raw.a = digitalRead(board::kA) == LOW;
    raw.func = digitalRead(board::kFunc) == LOW;
    for (unsigned i = 0; i < 3; ++i) {
        for (unsigned j = 0; j < 4; ++j) raw.adc[i] += analogRead(board::kAdc[i]);
        raw.adc[i] /= 4;
    }
    return raw;
}

// Drop diagnostics if the host isn't reading. Never wait for USB to connect.
template <typename... Args>
void logUsb(const char *format, Args... args) {
    if (!Serial) return;
    char buf[192];
    const int n = std::snprintf(buf, sizeof(buf), format, args...);
    if (n > 0 && n < int(sizeof(buf)) && Serial.availableForWrite() >= n)
        Serial.write(buf, n);
}

const char *linkName(Link link) { return link == Link::Radio ? "LORA" : "RS485"; }

void drain(HardwareSerial &serial, Link port, uint32_t now) {
    for (unsigned n = 0; n < 128 && serial.available(); ++n) {
        const int ch = serial.read();
        if (ch < 0) break;
        const char *line = remote.receive(port, uint8_t(ch), now);
        if (line) logUsb("%s RX %s\n", linkName(port), line);
    }
}

void report(const Sample &raw, const Input &in) {
    constexpr const char *stages[] = {"STARTING", "READY", "ADC_FAULT"};
    constexpr const char *states[] = {"CONNECTING", "READY", "BUSY", "LOCKED", "PWM_FAULT", "BENCH"};
    const char *state = remote.selfTest() ? "SELFTEST" :
        remote.page() == Page::Direction ? "DIRECTION" : states[unsigned(remote.health())];
    const auto pins = board::wiredPins(remote.wiredSwapped());
    logUsb("%s %s %s 485=TX%u/RX%u/EN%u flips=%u armed=%u cap=%d ADC=%d,%d,%d right/fwd/up=%d,%d,%d neutral=%u keys=%u%u%u%u\n",
           linkName(remote.port()), state, stages[unsigned(panel.stage())], unsigned(pins.tx),
           unsigned(pins.rx), unsigned(board::kWiredEn), remote.directionMask(),
           unsigned(remote.armed()), remote.speedLimit(), raw.adc[0], raw.adc[1], raw.adc[2],
           in.sticks[0], in.sticks[1], in.sticks[2], unsigned(in.centered),
           unsigned(raw.stop), unsigned(raw.b), unsigned(raw.func), unsigned(raw.a));
#ifdef ROV_LINK_TEST
    logUsb("LCD frames=%u bench_status=%u\n", unsigned(lcdFrames()), remote.benchReplies());
#endif
}
}  // namespace

void setup() {
    holdWiredReceive();
    Serial.begin(115200);
    Serial.setTxTimeoutMs(0);
    esp_log_level_set("*", ESP_LOG_NONE);
    const auto saved = loadSettings();
    if (!configureWired(remote.wiredSwapped())) logUsb("UART0 startup failed\n");
    Serial1.setRxBufferSize(512);
    Serial1.begin(board::kBaud, SERIAL_8N1, board::kRadioRx, board::kRadioTx);

    pinMode(board::kLed, OUTPUT);
    digitalWrite(board::kLed, LOW);
    for (auto pin : {board::kStop, board::kB, board::kFunc, board::kA})
        pinMode(pin, INPUT_PULLUP);
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);
    const Sample boot = readPanel();
    const bool corrected = panel.begin(millis(), boot, saved);
#ifndef ROV_LINK_TEST
    if (corrected && !saveCalibration(panel.calibration())) logUsb("X polarity correction not saved\n");
#else
    (void)corrected;
#endif
    lcdStarted = beginLcd();
    if (lcdStarted) remote.enableTelemetry();
    else logUsb("LCD startup failed\n");
}

void loop() {
    const uint32_t now = millis();
    wiredTx.releaseIfIdle();
    if (remote.port() == Link::Wired && Serial0) drain(Serial0, Link::Wired, now);
    drain(Serial1, Link::Radio, now);
    if (now - sampledAt >= 5) {
        sampledAt = now;
        const Sample raw = readPanel();
        const auto oldCalibration = panel.calibration();
        Input in = panel.sample(now, raw, remote.page());
#ifdef ROV_LINK_TEST
        // Keep the powered bench on its live dashboard without saving settings.
        if (in.action != Action::Emergency && in.action != Action::KeyStop)
            in.action = Action::None;
#endif
        const auto oldDirections = remote.directionMask();
        const bool oldSwap = remote.wiredSwapped();
        const Link oldPort = remote.port();
        const char *cmd = remote.tick(now, in);
        if (oldPort != remote.port()) {
            if (remote.port() == Link::Radio) stopWired();
            else if (!configureWired(remote.wiredSwapped())) logUsb("UART0 startup failed\n");
        }
        if (cmd && (remote.port() == Link::Radio || Serial0)) {
            auto &uart = remote.port() == Link::Radio ? Serial1 : Serial0;
            char line[40];
            const int n = std::snprintf(line, sizeof(line), "%s\n", cmd);
            if (n > 0 && n < int(sizeof(line))) {
                if (remote.port() == Link::Wired) wiredTx.start();
                uart.write(line, n);
            }
            logUsb("%s TX %s\n", linkName(remote.port()), cmd);
        }
        if (oldDirections != remote.directionMask()) {
            remote.directionSaved(saveSetting(kDirectionKey, remote.directionMask()), now);
        }
        if (oldSwap != remote.wiredSwapped()) {
            const bool wired = remote.port() == Link::Wired;
            const bool ok = (!wired || configureWired(remote.wiredSwapped())) &&
                            saveSetting(kWiredKey, remote.wiredSwapped());
            if (!ok && wired && !configureWired(oldSwap)) logUsb("UART0 restore failed\n");
            remote.directionSaved(ok, now);
        }
        if (in.action == Action::Save) {
            const bool ok = saveCalibration(panel.calibration());
            if (!ok) panel.restoreCalibration(oldCalibration);
            remote.calibrationSaved(ok, now);
            logUsb("calibration %s\n", ok ? "saved" : "restored - NVS write failed");
        }
        digitalWrite(board::kLed, remote.led(now, panel.stage()) ? HIGH : LOW);
        // Keep brief taps visible for one full refresh in the bench test.
        if (lcdStarted && remote.selfTest()) {
            const Keys keys = raw.keys();
            for (unsigned i = 0; i < keys.size(); ++i) pressed[i] |= keys[i];
        } else pressed = {};
        if (lcdStarted && (now - displayedAt >= 60 || in.action == Action::NextPage ||
                           (!remote.selfTest() && in.action != Action::None))) {
            displayedAt = now;
            ScreenState state = snapshot(remote, panel, raw, in, now);
            if (state.selfTest) {
                state.keys = pressed;
                pressed = {};
            }
            postLcd(state);
        }
        if (now - loggedAt >= 400 || in.action != Action::None) {
            loggedAt = now;
            report(raw, in);
        }
    }
    delay(1);
}
