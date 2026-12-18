#pragma once

#include <Arduino.h>
#include "RemoteBoard.h"
#include "../../../common/Rs485Tx.h"

namespace rc {

inline Rs485Tx wiredTx;

// Keep the transceiver listening when UART0 does not own its direction pin.
inline void holdWiredReceive() {
    pinMode(board::kWiredEn, OUTPUT);
    digitalWrite(board::kWiredEn, LOW);
}

inline void stopWired() {
    // Do not detach RTS in the middle of a command when changing links.
    if (Serial0) Serial0.flush(true);
    wiredTx.releaseIfIdle();
    Serial0.end();
    holdWiredReceive();
    // A saved swap can make the ROM's TX pin the new RX pin.
    pinMode(board::kWiredTx, INPUT);
    pinMode(board::kWiredRx, INPUT);
}

inline bool configureWired(bool swapped) {
    stopWired();
    const auto pins = board::wiredPins(swapped);
    Serial0.setRxBufferSize(512);
    Serial0.begin(board::kBaud, SERIAL_8N1, pins.rx, pins.tx);
    Serial0.setDebugOutput(false);
    // Select receive before routing RTS to EN. The UART driver raises
    // RTS for a write and lowers it after the last stop bit (TX_DONE).
    if (Serial0 && Serial0.setHwFlowCtrlMode(UART_HW_FLOWCTRL_DISABLE) &&
        Serial0.setMode(UART_MODE_RS485_HALF_DUPLEX) &&
        Serial0.setPins(-1, -1, -1, board::kWiredEn) &&
        wiredTx.begin(pins.tx, board::kWiredEn)) return true;

    stopWired();  // Never use a partially configured UART for commands.
    return false;
}

}  // namespace rc
