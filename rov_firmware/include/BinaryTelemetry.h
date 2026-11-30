#pragma once

#include "SensorReadings.h"

// The DX-LR22 default UART subpacket holds 230 data bytes.
constexpr size_t kTelemetryWireLimit = 230;

size_t writeBinaryTelemetry(const TelemetryBatch &batch, char *reply);
