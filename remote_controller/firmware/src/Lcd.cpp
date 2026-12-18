#include <Arduino.h>
#include <SPI.h>
#include <atomic>
#include <initializer_list>

#include "RemoteBoard.h"
#include "Screen.h"

namespace rc {
namespace {
using namespace board;
QueueHandle_t mailbox;
std::atomic<uint32_t> frames{0};
alignas(4) Screen frame;

// U2.3 is SDO, not RESET. Only clock the bus with CS low. With CS
// high the board's font ROM would receive those clocks instead.
void command(uint8_t op, std::initializer_list<uint8_t> data = {}) {
    digitalWrite(kLcdDc, LOW);
    SPI.write(op);
    digitalWrite(kLcdDc, HIGH);
    for (auto byte : data) SPI.write(byte);
}

void selectLcd() {
    SPI.beginTransaction(SPISettings(kLcdHz, MSBFIRST, SPI_MODE0));
    digitalWrite(kLcdCs, LOW);
}

void releaseLcd() {
    digitalWrite(kLcdCs, HIGH);
    SPI.endTransaction();
}

void initPanel() {
    delay(100);
    selectLcd();
    command(0x01);  // Software reset
    releaseLcd();
    delay(150);
    selectLcd();
    command(0x11);  // Sleep out
    releaseLcd();
    delay(150);
    selectLcd();
    // ST7735S frame, drive and gamma settings from the supplied SDO sample.
    command(0xb1, {5, 0x3c, 0x3c});
    command(0xb2, {5, 0x3c, 0x3c});
    command(0xb3, {5, 0x3c, 0x3c, 5, 0x3c, 0x3c});
    command(0xb4, {3});
    command(0xc0, {0x28, 8, 4});
    command(0xc1, {0xc0});
    command(0xc2, {0x0d, 0});
    command(0xc3, {0x8d, 0x2a});
    command(0xc4, {0x8d, 0xee});
    command(0xc5, {0x1a});
    command(0x36, {kLcdMadctl});
    command(0xe0, {4,34,7,10,46,48,37,42,40,38,46,58,0,1,3,19});
    command(0xe1, {4,22,6,13,45,38,35,39,39,37,45,59,0,1,4,19});
    command(0x3a, {5});  // RGB565
    command(0x20);
    command(0x13);
    command(0x29);
    releaseLcd();
    delay(100);
}

void lcdTask(void *) {
    initPanel();
    ScreenState state;
    while (true) {
        xQueueReceive(mailbox, &state, portMAX_DELAY);
        frame.render(state, millis());
        selectLcd();
        command(0x2a, {0, kLcdX, 0, kLcdX + Screen::size - 1});
        command(0x2b, {0, kLcdY, 0, kLcdY + Screen::size - 1});
        command(0x2c);
        SPI.writePixels(frame.pixels, sizeof(frame.pixels));
        releaseLcd();
        frames.fetch_add(1, std::memory_order_relaxed);
        digitalWrite(kLcdBacklight, kBacklightHigh);
    }
}
}  // namespace

bool beginLcd() {
    pinMode(kLcdBacklight, OUTPUT);
    digitalWrite(kLcdBacklight, !kBacklightHigh);
    pinMode(kLcdCs, OUTPUT);
    digitalWrite(kLcdCs, HIGH);
    pinMode(kLcdDc, OUTPUT);
    if (!SPI.begin(kLcdClk, kLcdMiso, kLcdMosi, -1)) return false;
    mailbox = xQueueCreate(1, sizeof(ScreenState));
    if (!mailbox) return false;
    // Arduino loop runs on core 1. Only the display task waits on SPI.
    if (xTaskCreatePinnedToCore(lcdTask, "rc-lcd", 4096, nullptr, 1, nullptr, 0) != pdPASS) {
        vQueueDelete(mailbox);
        mailbox = nullptr;
        return false;
    }
    return true;
}

uint32_t lcdFrames() { return frames.load(std::memory_order_relaxed); }

void postLcd(const ScreenState &state) {
    if (mailbox) xQueueOverwrite(mailbox, &state);
}
}  // namespace rc
