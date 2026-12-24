/**
 * @file Protocol.h
 * @brief Communication protocol definitions and COBS/CRC-32 framing helpers
 *        for the XBee link between Rover (STM32) and Controller (AVR).
 */

#ifndef SHARED_PROTOCOL_H
#define SHARED_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#pragma pack(push, 1)

/**
 * @struct ControlPacket
 * @brief Data sent from Controller to Rover.
 */
struct ControlPacket {
  uint16_t throttle;  ///< Forward/Backward speed (0-1000, center 500)
  int16_t steering;   ///< Left/Right steering (-500 to 500, center 0)
  uint8_t mode;       ///< Operational mode
  uint8_t flags;      ///< Utility flags (bit 0 = FAILSAFE_BIT)
  uint32_t checksum;  ///< IEEE 802.3 CRC-32 over bytes 0..5
};

/**
 * @struct TelemetryPacket
 * @brief Data sent from Rover back to Controller.
 */
struct TelemetryPacket {
  float batteryVoltage;  ///< Current battery voltage
  float roll;            ///< IMU Roll angle
  float pitch;           ///< IMU Pitch angle
  float yaw;             ///< IMU Heading/Yaw
  uint32_t encoderL;     ///< Left wheel encoder counts
  uint32_t encoderR;     ///< Right wheel encoder counts
  float temperature;     ///< ECS BME280 temperature
  float pressure;        ///< ECS BME280 pressure
  uint32_t distance;     ///< ToF sensor distance in mm
  uint32_t checksum;     ///< CRC32 checksum for data integrity
};

#pragma pack(pop)

/// ControlPacket.flags bit values.
#define FAILSAFE_BIT 0x01

#ifdef __cplusplus

static_assert(sizeof(ControlPacket) == 10, "ControlPacket must be 10 bytes");
static_assert(offsetof(ControlPacket, checksum) == 6,
              "ControlPacket checksum must be at byte offset 6");

namespace protocol {

/// Wire size of one COBS-encoded ControlPacket plus its trailing 0x00 delimiter.
constexpr size_t kControlFrameSize = sizeof(ControlPacket) + 2;

/// Standard IEEE 802.3 CRC-32 (reflected polynomial 0xEDB88320, bitwise for AVR flash budget).
inline uint32_t crc32(const uint8_t* data, size_t len) {
  if (data == nullptr || len == 0) {
    return 0x00000000UL;
  }
  uint32_t crc = 0xFFFFFFFFUL;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint32_t>(data[i]);
    for (uint8_t bit = 0; bit < 8; ++bit) {
      const uint32_t mask = (crc & 1UL) ? 0xEDB88320UL : 0UL;
      crc = (crc >> 1) ^ mask;
    }
  }
  return ~crc;
}

inline uint32_t computeControlChecksum(const ControlPacket& pkt) {
  uint8_t raw[sizeof(ControlPacket)];
  memcpy(raw, &pkt, sizeof(ControlPacket));
  return crc32(raw, offsetof(ControlPacket, checksum));
}

/// COBS-encodes src[0..len) into dst without a trailing 0x00 delimiter.
/// For len <= 254, writes exactly len + 1 non-zero bytes.
inline size_t cobsEncode(const uint8_t* src, size_t len, uint8_t* dst) {
  if (src == nullptr || dst == nullptr) {
    return 0;
  }
  size_t readIdx = 0;
  size_t writeIdx = 1;
  size_t codeIdx = 0;
  uint8_t code = 1;

  while (readIdx < len) {
    if (src[readIdx] == 0) {
      dst[codeIdx] = code;
      code = 1;
      codeIdx = writeIdx++;
      ++readIdx;
    } else {
      dst[writeIdx++] = src[readIdx++];
      ++code;
      if (code == 0xFF && readIdx < len) {
        dst[codeIdx] = code;
        code = 1;
        codeIdx = writeIdx++;
      }
    }
  }
  dst[codeIdx] = code;
  return writeIdx;
}

/// Decodes a COBS body (without trailing 0x00) into dst[0..dstCap).
/// Returns decoded byte count, or 0 on malformed input or buffer overflow.
inline size_t cobsDecode(const uint8_t* src, size_t len, uint8_t* dst, size_t dstCap) {
  if (src == nullptr || dst == nullptr || len == 0) {
    return 0;
  }
  size_t readIdx = 0;
  size_t writeIdx = 0;

  while (readIdx < len) {
    const uint8_t code = src[readIdx++];
    if (code == 0) {
      return 0;
    }
    const size_t copyCount = static_cast<size_t>(code) - 1;
    if (readIdx + copyCount > len || writeIdx + copyCount > dstCap) {
      return 0;
    }
    for (size_t i = 0; i < copyCount; ++i) {
      const uint8_t b = src[readIdx++];
      if (b == 0) {
        return 0;
      }
      dst[writeIdx++] = b;
    }
    if (code < 0xFF && readIdx < len) {
      if (writeIdx >= dstCap) {
        return 0;
      }
      dst[writeIdx++] = 0;
    }
  }
  return writeIdx;
}

/// Populates checksum, COBS-encodes pkt, and appends the 0x00 frame delimiter.
inline size_t encodeControlFrame(ControlPacket pkt, uint8_t out[kControlFrameSize]) {
  pkt.checksum = computeControlChecksum(pkt);
  uint8_t raw[sizeof(ControlPacket)];
  memcpy(raw, &pkt, sizeof(ControlPacket));
  const size_t encLen = cobsEncode(raw, sizeof(ControlPacket), out);
  out[encLen] = 0x00;
  return encLen + 1;
}

/// Decodes and CRC-verifies a COBS ControlPacket frame (with or without trailing 0x00).
inline bool decodeControlFrame(const uint8_t* frame, size_t len, ControlPacket& out) {
  if (frame == nullptr || len == 0) {
    return false;
  }
  if (frame[len - 1] == 0x00) {
    --len;
  }
  if (len == 0) {
    return false;
  }
  uint8_t raw[sizeof(ControlPacket)];
  if (cobsDecode(frame, len, raw, sizeof(raw)) != sizeof(ControlPacket)) {
    return false;
  }
  ControlPacket pkt;
  memcpy(&pkt, raw, sizeof(ControlPacket));
  if (pkt.checksum != computeControlChecksum(pkt)) {
    return false;
  }
  out = pkt;
  return true;
}

}  // namespace protocol

#endif  // __cplusplus

#endif  // SHARED_PROTOCOL_H
