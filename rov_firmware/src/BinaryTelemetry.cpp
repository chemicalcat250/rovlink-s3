#include "BinaryTelemetry.h"

#include <cmath>
#include <cstring>

namespace {

constexpr uint8_t kVersion = 1;
constexpr uint8_t kFrameMarker = 0xA5;
constexpr uint8_t kAttitude = 0x01;
constexpr uint8_t kDepth = 0x02;
constexpr uint8_t kRange = 0x04;
constexpr uint8_t kHasSample = 0x08;
constexpr size_t kRawLimit = kTelemetryWireLimit - 4;  // Three framing bytes and one COBS code byte.
constexpr size_t kCrcBytes = 2;
constexpr size_t kMaxRecordBytes = 22;

struct Writer {
    uint8_t *data;
    size_t size = 0;

    explicit Writer(uint8_t *bytes) : data(bytes) {}

    void byte(uint8_t value) { data[size++] = value; }
    void u16(uint16_t value) {
        byte(uint8_t(value));
        byte(uint8_t(value >> 8));
    }
    void u32(uint32_t value) {
        u16(uint16_t(value));
        u16(uint16_t(value >> 16));
    }
    void append(const Writer &record) {
        std::memcpy(data + size, record.data, record.size);
        size += record.size;
    }
};

uint16_t crc16(const uint8_t *bytes, size_t size) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < size; ++i) {
        crc ^= uint16_t(bytes[i]) << 8;
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0);
        }
    }
    return crc;
}

size_t framePacket(const Writer &packet, char *reply) {
    // With at most 226 raw bytes, a nonzero run cannot reach the COBS 254-byte limit.
    static_assert(kRawLimit < 254, "COBS runs must fit one code byte");
    auto *out = reinterpret_cast<uint8_t *>(reply);
    *out++ = 0;
    *out++ = kFrameMarker;
    uint8_t *code = out++;
    uint8_t run = 1;
    for (size_t i = 0; i < packet.size; ++i) {
        const uint8_t value = packet.data[i];
        if (value == 0) {
            *code = run;
            code = out++;
            run = 1;
        } else {
            *out++ = value;
            ++run;
        }
    }
    *code = run;
    *out++ = 0;
    return out - reinterpret_cast<uint8_t *>(reply);
}

template <typename T>
bool changed(const SensorReading<T> &current, const SensorReading<T> &previous) {
    return current.status != previous.status || current.hasSample != previous.hasSample
        || (current.hasSample && current.sampledAtMs != previous.sampledAtMs);
}

template <typename T>
uint8_t quality(const SensorReading<T> &reading) {
    return uint8_t(reading.status) | (reading.hasSample ? kHasSample : 0);
}

uint8_t age10Ms(uint32_t snapshotMs, uint32_t sampleMs) {
    const uint32_t age = (snapshotMs - sampleMs) / 10;
    return age < UINT8_MAX ? uint8_t(age) : UINT8_MAX;
}

uint16_t pressureCode(double kpa) {
    return uint16_t(std::lround(std::fmax(0.0, std::fmin(kpa, 655.35)) * 100.0));
}

uint16_t signedCode(double value, double scale) {
    const double scaled = std::fmax(-32768.0, std::fmin(value * scale, 32767.0));
    return uint16_t(int16_t(std::lround(scaled)));
}

void writeRecord(const TelemetrySample &frame, const TelemetrySample *previous, uint8_t deltaMs, Writer &record) {
    uint8_t mask = 0;
    if (!previous || changed(frame.attitude, previous->attitude)) mask |= kAttitude;
    if (!previous || changed(frame.depth, previous->depth) || frame.surfaceKpa != previous->surfaceKpa
        || frame.surfaceZeroed != previous->surfaceZeroed || frame.zeroState != previous->zeroState) mask |= kDepth;
    if (!previous || changed(frame.range, previous->range)) mask |= kRange;

    record.byte(deltaMs);
    record.byte(mask);
    if (mask & kAttitude) {
        record.byte(quality(frame.attitude));
        if (frame.attitude.hasSample) {
            record.byte(age10Ms(frame.sampledAtMs, frame.attitude.sampledAtMs));
            for (const float angle : frame.attitude.value) record.u16(signedCode(angle, 1000));
        }
    }
    if (mask & kDepth) {
        const uint8_t state = (frame.surfaceZeroed ? 0x10 : 0) | (uint8_t(frame.zeroState) << 5);
        record.byte(quality(frame.depth) | state);
        record.u16(pressureCode(frame.surfaceKpa));
        if (frame.depth.hasSample) {
            record.byte(age10Ms(frame.sampledAtMs, frame.depth.sampledAtMs));
            record.u16(pressureCode(frame.depth.value.pressure_kpa));
            record.u16(signedCode(frame.depth.value.temperature_c, 100));
        }
    }
    if (mask & kRange) {
        record.byte(quality(frame.range));
        if (frame.range.hasSample) {
            record.byte(age10Ms(frame.sampledAtMs, frame.range.sampledAtMs));
            record.u16(frame.range.value);
        }
    }
}

}  // namespace

size_t writeBinaryTelemetry(const TelemetryBatch &batch, char *reply) {
    uint8_t bytes[kRawLimit];
    Writer packet(bytes);
    packet.byte(kVersion);
    packet.byte(0);  // Filled with the number of records that fit.
    packet.u32(batch.firstSequence);
    packet.u32(batch.count ? batch.samples[0].sampledAtMs : 0);
    uint8_t count = 0;
    const TelemetrySample *previous = nullptr;
    for (size_t i = 0; i < batch.count; ++i) {
        const auto &sample = batch.samples[i];
        const uint32_t delta = previous ? sample.sampledAtMs - previous->sampledAtMs : 0;
        if (delta > UINT8_MAX) break;
        uint8_t recordBytes[kMaxRecordBytes];
        Writer record(recordBytes);
        writeRecord(sample, previous, uint8_t(delta), record);
        if (packet.size + record.size + kCrcBytes > sizeof(bytes)) break;
        packet.append(record);
        ++count;
        previous = &sample;
    }
    bytes[1] = count;
    packet.u16(crc16(bytes, packet.size));
    return framePacket(packet, reply);
}
