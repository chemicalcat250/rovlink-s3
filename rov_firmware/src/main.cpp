#include <Arduino.h>
#include <cstring>
#include <driver/gpio.h>
#include <driver/uart.h>
#include <esp_log.h>

#include "BoardConfig.h"
#include "CommandFrame.h"
#include "ControlProtocol.h"
#include "../../common/Rs485Tx.h"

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
constexpr uint32_t kRs485TurnaroundUs = 2000;
constexpr uint32_t kTelemetryIntervalUs = 1000000 / 30;
uint32_t nextTelemetryAtUs = 0;

class CommandPort {
public:
    CommandPort(HardwareSerial &serial, uart_port_t uart, ControlLink link, uint32_t guardMs)
        : serial_(serial), uart_(uart), link_(link), guardMs_(guardMs) {}

    bool begin(const board::UartPins &pins) {
        if (link_ == ControlLink::Rs485) {
            serial_.end();  // Release the ROM console's default TX43.
            pinMode(pins.rx, INPUT);
            pinMode(pins.tx, INPUT);
        }
        serial_.setRxBufferSize(512);
        serial_.begin(pins.baud, SERIAL_8N1, pins.rx, pins.tx);
        enabled_ = bool(serial_);
        if (enabled_ && link_ == ControlLink::Rs485) {
            // ESP32-S3 half-duplex mode initializes RTS low (receive).
            // Route it to EN only after that, leaving TX and RX unchanged.
            enabled_ = uart_set_mode(uart_, UART_MODE_RS485_HALF_DUPLEX) == ESP_OK &&
                       uart_set_pin(uart_, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE,
                                    board::kRs485En, UART_PIN_NO_CHANGE) == ESP_OK &&
                       tx_.begin(pins.tx, board::kRs485En);
            if (!enabled_) {
                serial_.end();
                pinMode(pins.tx, INPUT);
            }
        }
        return enabled_;
    }

    void receive() {
        if (!enabled_) return;  // Never execute commands on a failed port.
        for (unsigned i = 0; i < kReadBudget && serial_.available(); ++i) {
            const int byte = serial_.read();
            if (byte < 0) {
                break;
            }
            lastByteMs_ = millis();
            if (link_ == ControlLink::Rs485) lastRxUs_ = micros();
            handle(frame_.feed(static_cast<uint8_t>(byte), lastByteMs_));
        }
        if (!serial_.available()) {
            handle(frame_.finishIfIdle(millis(), guardMs_));
        }
    }

    void transmit() {
        tx_.releaseIfIdle();
        if (!enabled_ || !queued_) {
            return;
        }
        Response &head = responses_[head_];
        // Let the peer release the bus before the first byte. Keep the LF
        // framing rule and refill long responses without inter-chunk delays.
        if (head.sent == 0 && link_ == ControlLink::Rs485 &&
            (serial_.available() || micros() - lastRxUs_ < kRs485TurnaroundUs)) {
            return;
        }
        const uint32_t now = millis();
        if (head.sent == 0 && guardMs_ != 0
            && (frame_.pending() || now - lastByteMs_ < guardMs_
                || static_cast<int32_t>(now - head.readyAtMs) < 0)) {
            return;
        }
        // IDF 4.4.7 uart_tx_chars asserts RTS on FIFO writes in half-duplex
        // mode. Its TX_DONE ISR releases EN after the last stop bit.
        tx_.start();
        const int written = uart_tx_chars(uart_, head.data + head.sent, head.length - head.sent);
        if (written > 0) {
            head.sent += written;
            if (head.sent == head.length) {
                ++responsesSent_;
                head_ = (head_ + 1) % kResponseQueueSize;
                --queued_;
            }
        }
    }

    unsigned requests() const { return requests_; }
    unsigned responses() const { return responsesSent_; }
    unsigned errors() const { return errors_; }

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
            ++errors_;
            std::strcpy(reply, "ERR,FRAME_TOO_LONG");
            break;
        case CommandFrame::Result::BadByte:
            ++errors_;
            std::strcpy(reply, "ERR,BAD_FRAME");
            break;
        case CommandFrame::Result::Line:
            ++requests_;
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
    Rs485Tx tx_;
    unsigned requests_ = 0, responsesSent_ = 0, errors_ = 0;
    uart_port_t uart_;
    ControlLink link_;
    uint32_t guardMs_;
    bool enabled_ = false;
    CommandFrame frame_;
    uint32_t lastByteMs_ = 0;
    uint32_t lastRxUs_ = 0;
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
    holdLow(board::kRs485En);
    holdLow(board::kSpareMotorA);
    holdLow(board::kSpareMotorB);
    for (const auto &pins : {kVertical, kLeft, kRight}) {
        holdLow(pins.a);
        holdLow(pins.b);
    }
#if ROV_LINK_TEST
    // Keep all motor pins at GPIO low, without attaching any PWM channels.
    constexpr bool m1Ready = false, m2Ready = false, m4Ready = false;
#else
    const bool m1Ready = m1.begin();
    const bool m2Ready = m2.begin();
    const bool m4Ready = m4.begin();
#endif
    control.setPwmReady(m1Ready && m2Ready && m4Ready);

    Serial.begin(115200);  // Native USB console.
    esp_log_level_set("*", ESP_LOG_NONE);
    const bool rs485Ready = rs485.begin(board::kRs485);
    if (!rs485Ready) holdLow(board::kRs485En);
    lora.begin(board::kLoRa);
    startSensors(sensors);

    Serial.printf("ROV N16R8 | PWM M1=%u M2=%u M4=%u | M3=%u/%u LOW\n",
                  unsigned(m1Ready), unsigned(m2Ready), unsigned(m4Ready),
                  unsigned(board::kSpareMotorA), unsigned(board::kSpareMotorB));
    Serial.printf("RS485 RX=%u TX=%u EN=%u %s | LoRa RX=%u TX=%u %lu baud | I2C SDA=%u SCL=%u | Range RX=%u TX=%u\n",
                  unsigned(board::kRs485.rx), unsigned(board::kRs485.tx),
                  unsigned(board::kRs485En), rs485Ready ? "HALF_DUPLEX" : "DISABLED",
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
#if ROV_LINK_TEST && defined(ARDUINO_ARCH_ESP32)
    static uint32_t lastReport = 0;
    const uint32_t ms = millis();
    if (ms - lastReport >= 1000) {
        lastReport = ms;
        if (Serial && Serial.availableForWrite() >= 96) {
            Serial.printf("ROV BENCH RS485 req=%u resp=%u err=%u EN%u=%d motors=OFF\n",
                          rs485.requests(), rs485.responses(), rs485.errors(),
                          unsigned(board::kRs485En),
                          gpio_get_level(static_cast<gpio_num_t>(board::kRs485En)));
        }
    }
#endif
    delay(1);
}
