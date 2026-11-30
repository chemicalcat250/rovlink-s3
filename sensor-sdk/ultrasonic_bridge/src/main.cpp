#include <Arduino.h>

void setup() {
    Serial.begin(115200);
    Serial1.begin(115200, SERIAL_8N1, 1, 2);  // ESP32 RX, TX
}

void loop() {
    while (Serial.available()) {
        Serial1.write(static_cast<uint8_t>(Serial.read()));
    }
    while (Serial1.available()) {
        Serial.write(static_cast<uint8_t>(Serial1.read()));
    }
    delay(1);
}
