#include <Arduino.h>
#include <Preferences.h>
#include <esp_log.h>
#include <cstdio>

#include "Remote.h"
#include "RemoteBoard.h"
#include "Screen.h"

#if !ARDUINO_USB_CDC_ON_BOOT || !ARDUINO_USB_MODE
#error "RC V3.3 reserves UART0 for RS-485. Enable native USB Serial/JTAG CDC."
#endif

namespace {
using namespace rc;

Panel panel;
Remote remote;
constexpr char kNamespace[] = "rc-v33";
constexpr char kCalKey[] = "axes-v1";
uint32_t sampledAt, loggedAt;
uint32_t displayedAt, failedAt;
bool lcdStarted, saveFailed;
Keys pressed{};

Calibration loadCalibration() {
    Preferences prefs;
    Calibration cal{};
    if (prefs.begin(kNamespace, true)) {
        if (prefs.getBytesLength(kCalKey) == sizeof(cal))
            prefs.getBytes(kCalKey, cal.data(), sizeof(cal));
        prefs.end();
    }
    return cal;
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
    raw.radio = (digitalRead(board::kMode) == HIGH) == board::kHighSelectsLoRa;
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
    constexpr const char *stages[] = {"CENTER", "TRAVEL", "CONFIRM", "READY"};
    constexpr const char *states[] = {"CONNECTING", "READY", "BUSY", "LOCKED", "PWM_FAULT"};
    logUsb("%s %s %s armed=%u cap=%d ADC=%d,%d,%d right/fwd/up=%d,%d,%d neutral=%u keys=%u%u%u%u\n",
           linkName(remote.port()), remote.selfTest() ? "SELFTEST" : states[unsigned(remote.health())],
           stages[unsigned(panel.stage())],
           unsigned(remote.armed()), remote.speedLimit(), raw.adc[0], raw.adc[1], raw.adc[2],
           in.sticks[0], in.sticks[1], in.sticks[2], unsigned(in.centered),
           unsigned(raw.stop), unsigned(raw.b), unsigned(raw.func), unsigned(raw.a));
}
}  // namespace

void setup() {
    Serial.begin(115200);
    Serial.setTxTimeoutMs(0);
    esp_log_level_set("*", ESP_LOG_NONE);
    Serial0.setRxBufferSize(512);
    Serial0.begin(board::kBaud, SERIAL_8N1, board::kWiredRx, board::kWiredTx);
    Serial0.setDebugOutput(false);
    Serial1.setRxBufferSize(512);
    Serial1.begin(board::kBaud, SERIAL_8N1, board::kRadioRx, board::kRadioTx);

    pinMode(board::kLed, OUTPUT);
    digitalWrite(board::kLed, LOW);
    pinMode(board::kMode, INPUT);
    for (auto pin : {board::kStop, board::kB, board::kFunc, board::kA})
        pinMode(pin, INPUT_PULLUP);
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);
    const auto saved = loadCalibration();
    const Sample boot = readPanel();
    const bool corrected = panel.begin(millis(), boot, saved);
    remote = Remote(boot, corrected);
    if (corrected) {
        saveFailed = !saveCalibration(panel.calibration());
        failedAt = millis();
    }
    lcdStarted = beginLcd();
    if (lcdStarted) remote.enableTelemetry();
    else logUsb("LCD startup failed\n");
}

void loop() {
    const uint32_t now = millis();
    drain(Serial0, Link::Wired, now);
    drain(Serial1, Link::Radio, now);
    if (now - sampledAt >= 5) {
        sampledAt = now;
        const Sample raw = readPanel();
        const Input in = panel.sample(now, raw);
        if (const char *cmd = remote.tick(now, in)) {
            auto &uart = remote.port() == Link::Radio ? Serial1 : Serial0;
            char line[40];
            const int n = std::snprintf(line, sizeof(line), "%s\n", cmd);
            if (n > 0 && n < int(sizeof(line))) uart.write(line, n);
            logUsb("%s TX %s\n", linkName(remote.port()), cmd);
        }
        if (in.action == Action::Save) {
            const bool ok = saveCalibration(panel.calibration());
            saveFailed = !ok;
            failedAt = now;
            logUsb("calibration %s\n", ok ? "saved" : "RAM only - NVS write failed");
        }
        digitalWrite(board::kLed, remote.led(now, panel.stage()) ? HIGH : LOW);
        // Keep brief taps visible for one full refresh in the bench test.
        if (lcdStarted && remote.selfTest()) {
            const Keys keys = raw.keys();
            for (unsigned i = 0; i < keys.size(); ++i) pressed[i] |= keys[i];
        }
        if (lcdStarted && (now - displayedAt >= 100 || (!remote.selfTest() && in.action != Action::None))) {
            displayedAt = now;
            ScreenState state = snapshot(remote, panel, raw, in, now);
            if (state.selfTest) {
                state.keys = pressed;
                pressed = {};
            }
            if (now - failedAt >= 2500 || state.armed) saveFailed = false;
            state.saveFailed = saveFailed;
            postLcd(state);
        }
        if (now - loggedAt >= 400 || in.action != Action::None) {
            loggedAt = now;
            report(raw, in);
        }
    }
    delay(1);
}
