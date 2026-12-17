#pragma once

#include <stdint.h>

namespace rc {

// Time of sampling includes the board's reported age plus a conservative
// full request/response time. Expire each sensor independently.
struct Reading {
    float value = 0;
    uint32_t sampled = 0;
    bool valid = false;
    bool fresh(uint32_t now) const { return valid && now - sampled < 2500; }
};

struct Telemetry {
    Reading depth, temperature, range;
    bool zeroed = false;
    void readDepth(const char *line, uint32_t sentAt);
    void readRange(const char *line, uint32_t sentAt);
};
}  // namespace rc
