#include "Telemetry.h"

#include <cmath>
#include <cstdlib>
#include <cstring>

namespace rc {
namespace {
// No sscanf on unsigned age: the protocol uses -1 for missing data.
bool number(const char *&p, float &value, char delimiter) {
    char *end;
    value = std::strtof(p, &end);
    if (p == end || *end != delimiter || !std::isfinite(value)) return false;
    p = end + (delimiter != 0);
    return true;
}

bool header(const char *&p, const char *prefix, uint32_t &sampled) {
    const auto n = std::strlen(prefix);
    if (std::strncmp(p, prefix, n)) return false;
    p += n;
    if (*p < '0' || *p > '9') return false;
    char *end;
    const auto age = std::strtoul(p, &end, 10);
    if (*end != ',' || age >= 2500) return false;
    sampled -= uint32_t(age);
    p = end + 1;
    return true;
}
}  // namespace

void Telemetry::readDepth(const char *p, uint32_t sentAt) {
    depth = temperature = {};
    zeroed = false;
    float pressure, temp, meters, reference;
    if (!header(p, "SENS,DEPTH,0,", sentAt)
        || !number(p, pressure, ',') || !number(p, temp, ',')
        || !number(p, meters, ',') || !number(p, reference, ',')
        || (*p != '0' && *p != '1') || p[1] != ',') return;
    const char *state = p + 2;
    if (std::strcmp(state, "IDLE") && std::strcmp(state, "BUSY")
        && std::strcmp(state, "OK") && std::strcmp(state, "FAILED")) return;
    zeroed = *p == '1';
    depth = {meters, sentAt, true};
    temperature = {temp, sentAt, true};
}

void Telemetry::readRange(const char *p, uint32_t sentAt) {
    range = {};
    float mm;
    if (header(p, "SENS,RANGE,0,", sentAt) && number(p, mm, 0)
        && mm >= 50 && mm <= 8000) range = {mm / 1000, sentAt, true};
}
}  // namespace rc
