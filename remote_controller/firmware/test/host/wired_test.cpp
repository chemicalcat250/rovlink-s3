#include "WiredPort.h"

#include <cstdio>
#include <initializer_list>

int main() {
    rc::holdWiredReceive();
    assert(enLow);
    for (bool swapped : {false, true, false}) {
        assert(rc::configureWired(swapped));
        assert(Serial0.rx == (swapped ? 43 : 44));
        assert(Serial0.tx == (swapped ? 44 : 43));
        assert(Serial0.rts == 6 && Serial0.halfDuplex);
        Serial0.sending = true;  // Must finish before a swap or link change.
    }
    rc::stopWired();
    assert(enLow && !Serial0);
    for (Fail fail : {Fail::Start, Fail::Flow, Fail::Mode, Fail::Route}) {
        Serial0.fail = fail;
        assert(!rc::configureWired(true));
        assert(!Serial0 && enLow && Serial0.rts == -1);
        Serial0.fail = Fail::None;
        assert(rc::configureWired(false) && Serial0.rts == 6);
    }
    std::puts("PASS: UART0 half duplex, GPIO6 RTS, TX/RX swap, release and error recovery");
}
