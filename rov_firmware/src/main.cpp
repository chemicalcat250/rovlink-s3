#include <Arduino.h>
#include <cstring>
#include <driver/gpio.h>
#include <driver/uart.h>
#include <esp_log.h>

#include "BoardConfig.h"
#include "CommandFrame.h"
#include "ControlProtocol.h"

namespace {

using board::kLeft;
using board::kRight;
using board::kVertical;

Motor m1(kLeft.a, kLeft.b, kLeft.channelA, kLeft.channelB, kLeft.inverted);
Motor m2(kVertical.a, kVertical.b, kVertical.channelA, kVertical.channelB, kVertical.inverted);
Motor m4(kRight.a, kRight.b, kRight.channelA, kRight.channelB, kRight.inverted);
MotionController motion(m2, m1, m4);
SensorReadings sensors;
ControlProtocol control(m1, m2, m4, motion, sensors);

constexpr unsigned kReadBudget = 128;
constexpr size_t kResponseQueueSize = 8;
constexpr uint32_t kTelemetryIntervalUs = 1000000 / 30;
uint32_t nextTelemetryAtUs = 0;

class CommandPort {
public:
    CommandPort(HardwareSerial &serial, uart_port_t uart, ControlLink link, uint32_t guardMs)
        : serial_(serial), uart_(uart), link_(link), guardMs_(guardMs) {}

    void begin(const board::UartPins &pins) {
        serial_.setRxBufferSize(512);
        serial_.begin(pins.baud, SERIAL_8N1, pins.rx, pins.tx);
    }

    void receive() {
        for (unsigned i = 0; i < kReadBudget && serial_.available(); ++i) {
            const int byte = serial_.read();
            if (byte < 0) {
                break;
            }
            lastByteMs_ = millis();
            handle(frame_.feed(static_cast<uint8_t>(byte), lastByteMs_));
        }
        if (!serial_.available()) {
            handle(frame_.finishIfIdle(millis(), guardMs_));
        }
    }

    void transmit() {
        if (!queued_) {
            return;
        }
        Response &head = responses_[head_];
        const uint32_t now = millis();
        if (head.sent == 0 && guardMs_ != 0
            && (frame_.pending() || now - lastByteMs_ < guardMs_
                || static_cast<int32_t>(now - head.readyAtMs) < 0)) {
            return;
        }
        // The driver uses no TX ring buffer. This call fills only the free FIFO space.
        const int written = uart_tx_chars(uart_, head.data + head.sent, head.length - head.sent);
        if (written > 0) {
            head.sent += written;
            if (head.sent == head.length) {
                head_ = (head_ + 1) % kResponseQueueSize;
                --queued_;
            }
        }
    }

private:
    struct Response {
        char data[sizeof(CommandReply)];
        size_t length;
        size_t sent;
        uint32_t readyAtMs;
    };

    void handle(CommandFrame::Result result) {
        CommandReply reply;
        size_t length = 0;
        switch (result) {
        case CommandFrame::Result::Pending:
        case CommandFrame::Result::Empty:
            return;
        case CommandFrame::Result::TooLong:
            std::strcpy(reply, "ERR,FRAME_TOO_LONG");
            break;
        case CommandFrame::Result::BadByte:
            std::strcpy(reply, "ERR,BAD_FRAME");
            break;
        case CommandFrame::Result::Line:
            length = control.execute(link_, frame_.line(), reply);
            break;
        }
        // Continue processing commands such as ESTOP even during an input burst.
        if (queued_ < kResponseQueueSize) {
            Response &tail = responses_[(head_ + queued_) % kResponseQueueSize];
            if (length == 0) {
                length = std::strlen(reply);
                reply[length++] = '\n';
            }
            std::memcpy(tail.data, reply, length);
            tail.length = length;
            tail.sent = 0;
            tail.readyAtMs = millis() + guardMs_;
            ++queued_;
        }
    }

    HardwareSerial &serial_;
    uart_port_t uart_;
    ControlLink link_;
    uint32_t guardMs_;
    CommandFrame frame_;
    uint32_t lastByteMs_ = 0;
    Response responses_[kResponseQueueSize]{};
    size_t head_ = 0;
    size_t queued_ = 0;
};

CommandPort rs485(Serial0, UART_NUM_0, ControlLink::Rs485, 0);
CommandPort lora(Serial1, UART_NUM_1, ControlLink::LoRa, 100);

void holdLow(uint8_t pin) {
    gpio_set_level(static_cast<gpio_num_t>(pin), 0);
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
}

}  // namespace

void setup() {
    holdLow(board::kSpareMotorA);
    holdLow(board::kSpareMotorB);
    for (const auto &pins : {kVertical, kLeft, kRight}) {
        holdLow(pins.a);
        holdLow(pins.b);
    }
    const bool m1Ready = m1.begin();
    const bool m2Ready = m2.begin();
    const bool m4Ready = m4.begin();
    control.setPwmReady(m1Ready && m2Ready && m4Ready);

    Serial.begin(115200);  // Native USB console.
    esp_log_level_set("*", ESP_LOG_NONE);
    rs485.begin(board::kRs485);
    lora.begin(board::kLoRa);
    startSensors(sensors);

    Serial.printf("ROV N16R8 | PWM M1=%u M2=%u M4=%u | M3=%u/%u LOW\n",
                  unsigned(m1Ready), unsigned(m2Ready), unsigned(m4Ready),
                  unsigned(board::kSpareMotorA), unsigned(board::kSpareMotorB));
    Serial.printf("RS485 RX=%u TX=%u | LoRa RX=%u TX=%u %lu baud | I2C SDA=%u SCL=%u | Range RX=%u TX=%u\n",
                  unsigned(board::kRs485.rx), unsigned(board::kRs485.tx),
                  unsigned(board::kLoRa.rx), unsigned(board::kLoRa.tx),
                  static_cast<unsigned long>(board::kLoRa.baud),
                  unsigned(board::kI2cSda), unsigned(board::kI2cScl),
                  unsigned(board::kUltrasonic.rx), unsigned(board::kUltrasonic.tx));
    nextTelemetryAtUs = micros();
}

void loop() {
    rs485.receive();
    lora.receive();
    rs485.transmit();
    lora.transmit();
    const uint32_t now = micros();
    if (static_cast<int32_t>(now - nextTelemetryAtUs) >= 0) {
        nextTelemetryAtUs += kTelemetryIntervalUs;
        if (static_cast<int32_t>(now - nextTelemetryAtUs) >= 0) {
            nextTelemetryAtUs = now + kTelemetryIntervalUs;
        }
        sensors.captureTelemetry();
    }
    delay(1);
}
