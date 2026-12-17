#pragma once

#include <cassert>

// Only the wired-port test uses this stub. The paired test uses the ROV's HAL.
enum { LOW, INPUT, OUTPUT, SERIAL_8N1, UART_HW_FLOWCTRL_DISABLE, UART_MODE_RS485_HALF_DUPLEX };
enum class Fail { None, Start, Flow, Mode, Route };

inline bool enLow;
inline int pinModes[49];

struct TestUart {
    Fail fail = Fail::None;
    int rx = -1, tx = -1, rts = -1;
    bool live = false, sending = false, noFlow = false, halfDuplex = false;

    explicit operator bool() const { return live; }
    void setRxBufferSize(unsigned) { assert(!live); }
    void begin(unsigned baud, unsigned format, int r, int t) {
        assert(enLow && !live && baud == 115200 && format == SERIAL_8N1);
        assert(pinModes[r] == INPUT && pinModes[t] == INPUT);
        rx = r;
        tx = t;
        pinModes[tx] = OUTPUT;
        live = fail != Fail::Start;
    }
    void setDebugOutput(bool enable) { assert(!enable); }
    bool setHwFlowCtrlMode(int mode) {
        assert(live && mode == UART_HW_FLOWCTRL_DISABLE);
        noFlow = fail != Fail::Flow;
        return noFlow;
    }
    bool setMode(int mode) {
        assert(noFlow && mode == UART_MODE_RS485_HALF_DUPLEX);
        halfDuplex = fail != Fail::Mode;
        return halfDuplex;
    }
    bool setPins(int r, int t, int cts, int en) {
        assert(r == -1 && t == -1 && cts == -1 && enLow && halfDuplex);
        rts = en;
        enLow = false;  // Pin belongs to the UART until end().
        return fail != Fail::Route;
    }
    void flush(bool txOnly) {
        assert(live && txOnly);
        sending = false;
    }
    void end() {
        assert(!sending);
        live = noFlow = halfDuplex = false;
        rts = -1;
    }
};
inline TestUart Serial0;

inline void pinMode(int pin, int mode) {
    assert(Serial0.rts == -1);
    pinModes[pin] = mode;
}

inline void digitalWrite(int pin, int level) {
    assert(pin == 6 && pinModes[pin] == OUTPUT && level == LOW && Serial0.rts == -1);
    enLow = true;
}
