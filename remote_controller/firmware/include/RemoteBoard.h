#pragma once

#include <stdint.h>

// ESP32-S3-N16R8, remote PCB V3.3, manual pp. 7, 11–13, 16–17.
// GPIO numbers and UART directions are from the ESP32's perspective.
namespace rc {
namespace board {
constexpr uint8_t kAdc[] = {2, 1, 4};  // U7 X, U7 Y, U10 Y
constexpr int kLeftXPolarity = -1;  // On this assembly U7 X falls toward the right.
constexpr uint8_t kStop = 17;
constexpr uint8_t kB = 7;
constexpr uint8_t kFunc = 18;
constexpr uint8_t kA = 15;
constexpr uint8_t kMode = 16;
constexpr bool kHighSelectsLoRa = true;  // U4 2–1 high, 2–3 low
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
constexpr uint32_t kBaud = 115200;
}  // namespace board
}  // namespace rc
