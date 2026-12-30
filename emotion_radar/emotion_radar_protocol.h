#pragma once

#include <stddef.h>
#include <stdint.h>

namespace emotion_radar_proto {

constexpr uint16_t kPointCloudFrame = 0x0A08;
constexpr uint16_t kRangeFftFrame = 0x0E02;
constexpr uint16_t kSetOutputIntervalFrame = 0x0207;

// The Andar protocol places the 16-bit header fields on the wire in big-endian
// order. Payload structures, as used by the original firmware, are native
// little-endian ESP32 values.
struct __attribute__((packed)) wire_header_t {
    uint8_t sof;
    uint8_t id[2];
    uint8_t len[2];
    uint8_t type[2];
    uint8_t header_checksum;
};

static_assert(sizeof(wire_header_t) == 8, "Andar wire header must be 8 bytes");

inline uint8_t checksum(const uint8_t *data, size_t size)
{
    uint8_t result = 0;
    for (size_t i = 0; i < size; ++i) {
        result ^= data[i];
    }
    return static_cast<uint8_t>(~result);
}

inline uint16_t read_be16(const uint8_t bytes[2])
{
    return static_cast<uint16_t>((static_cast<uint16_t>(bytes[0]) << 8) | bytes[1]);
}

inline void write_be16(uint8_t bytes[2], uint16_t value)
{
    bytes[0] = static_cast<uint8_t>(value >> 8);
    bytes[1] = static_cast<uint8_t>(value & 0xFF);
}

}  // namespace emotion_radar_proto
