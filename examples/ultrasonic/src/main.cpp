#include <Arduino.h>

constexpr int kSensorRx = 1;  // ESP32 RX <- sensor TX
constexpr int kSensorTx = 2;  // ESP32 TX -> sensor RX
constexpr uint16_t kMinMm = 50;  // Use 80 for L08B
constexpr uint16_t kMaxMm = 8000;

void measure() {
  while (Serial2.available()) Serial2.read();
  Serial2.write(uint8_t{0x00});

  uint8_t bytes[64];
  size_t count = 0;
  const uint32_t start = millis();
  while (millis() - start < 200) {
    const int value = Serial2.read();
    if (value < 0) {
      delay(1);
    } else if (count < sizeof(bytes)) {
      bytes[count++] = static_cast<uint8_t>(value);
    }
  }

  if (count == 0) {
    Serial.println("NO_RX");
    return;
  }

  Serial.print("RX HEX:");
  for (size_t i = 0; i < count; ++i) {
    Serial.printf(" %02X", unsigned(bytes[i]));
  }
  Serial.println();

  for (size_t i = 0; i + 3 < count; ++i) {
    const uint8_t *frame = bytes + i;
    const uint8_t sum = static_cast<uint8_t>(frame[0] + frame[1] + frame[2]);
    if (frame[0] != 0xFF || frame[3] != sum) continue;

    const unsigned mm = (unsigned(frame[1]) << 8) | frame[2];
    if (mm < kMinMm || mm > kMaxMm) {
      Serial.printf("FRAME_OK OUT_OF_RANGE raw=0x%04X\n", mm);
    } else {
      Serial.printf("FRAME_OK DISTANCE=%u mm\n", mm);
    }
    return;
  }

  Serial.println("BAD_FRAME");
}

void setup() {
  const uint8_t motorPins[] = {39, 40, 41, 42, 16, 15, 7, 6};
  for (uint8_t pin : motorPins) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }

  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, kSensorRx, kSensorTx);
  delay(700);
  Serial.println("DYP-L08 UART2 RX=GPIO1 TX=GPIO2 115200 8N1");
}

void loop() {
  measure();
  delay(800);
}