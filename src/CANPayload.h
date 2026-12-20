#pragma once

#include <math.h>
#include <stdint.h>
#include <string.h>

namespace CANPayload {
static_assert(sizeof(float) == 4, "One CAN requires 32-bit floats");
using Config = float[7];
constexpr uint8_t configFrameBytes = 32;

inline bool decodeAngle(const uint8_t *data, uint8_t length, float &target) {
  if (length != sizeof(float))
    return false;
  float angle;
  memcpy(&angle, data, sizeof(angle));
  if (!isfinite(angle))
    return false;
  target = angle;
  return true;
}

// A full CAN FD frame contains seven floats and four unused bytes.
// Return the number of meaningful fields, or zero to reject the entire update.
inline uint8_t decodeConfig(const uint8_t *data, uint8_t length,
                            Config &config) {
  if (length != 16 && length != configFrameBytes)
    return 0;
  const uint8_t count = length == 16 ? 4 : 7;
  memcpy(config, data, count * sizeof(float));
  for (uint8_t i = 0; i < count; ++i) {
    if (!isfinite(config[i]) || config[i] < 0.0f)
      return 0;
  }
  return count;
}

inline void encodeConfig(uint8_t *data, const Config &config) {
  memcpy(data, config, sizeof(config));
  memset(data + sizeof(config), 0, configFrameBytes - sizeof(config));
}
} // namespace CANPayload
