#pragma once

#include <stdint.h>

// ESP32-S3-N16R8, remote PCB V3.3, manual pp. 7, 11–13, 16–17.
// GPIO numbers and UART directions are from the ESP32's perspective.
namespace rc {
namespace board {
constexpr uint8_t kAdc[] = {2, 1, 4};  // U7 X, U7 Y, U10 Y
constexpr int kLeftXPolarity = -1;  // On this assembly U7 X falls toward the right.
// Factory fallback only. Stored Y directions take precedence.
constexpr int kLeftYPolarity = -1, kRightYPolarity = 1;
constexpr uint8_t kStop = 17;
constexpr uint8_t kB = 7;
constexpr uint8_t kFunc = 18;
constexpr uint8_t kA = 15;
// U4 (GPIO16) is unpopulated on V2. The B key selects the link.
constexpr uint8_t kLed = 5;              // D2 active high
constexpr uint8_t kRadioRx = 47;
constexpr uint8_t kRadioTx = 21;
// U2, 1.44" ST7735 SDO module. No separate RESET pin.
constexpr uint8_t kLcdDc = 9, kLcdCs = 10, kLcdMosi = 11;
constexpr uint8_t kLcdClk = 12, kLcdMiso = 13, kLcdBacklight = 14;
constexpr bool kBacklightHigh = true;
constexpr uint8_t kLcdX = 2, kLcdY = 3;
constexpr uint8_t kLcdMadctl = 0xC8;  // MX, MY, BGR
constexpr uint32_t kLcdHz = 12000000;
constexpr uint8_t kWiredRx = 44;
constexpr uint8_t kWiredTx = 43;
constexpr uint8_t kWiredEn = 6;  // V3.3 jumper from GPIO6 to TTL485 pin 5 (EN).
struct WiredPins { uint8_t rx, tx; };
constexpr WiredPins wiredPins(bool swapped) {
    return swapped ? WiredPins{kWiredTx, kWiredRx} : WiredPins{kWiredRx, kWiredTx};
}
constexpr uint32_t kBaud = 115200;
}  // namespace board
}  // namespace rc
