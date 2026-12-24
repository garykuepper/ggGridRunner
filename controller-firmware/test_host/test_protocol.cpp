#include "Protocol.h"

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace {

void testPacketLayout() {
  assert(sizeof(ControlPacket) == 10);
  assert(offsetof(ControlPacket, checksum) == 6);
  assert(protocol::kControlFrameSize == 12);
}

void testCrc32() {
  const auto* vec = reinterpret_cast<const uint8_t*>("123456789");
  assert(protocol::crc32(vec, 9) == 0xCBF43926u);
  assert(protocol::crc32(nullptr, 0) == 0x00000000u);
}

void assertCobsRoundTrip(const uint8_t* src, size_t len) {
  uint8_t encoded[32] = {0};
  uint8_t decoded[32] = {0};
  const size_t encLen = protocol::cobsEncode(src, len, encoded);
  assert(encLen == len + 1);
  for (size_t i = 0; i < encLen; ++i) {
    assert(encoded[i] != 0x00);
  }
  const size_t decLen = protocol::cobsDecode(encoded, encLen, decoded, sizeof(decoded));
  assert(decLen == len);
  assert(std::memcmp(src, decoded, len) == 0);
}

void testCobsEdgeCases() {
  const uint8_t allZeros[10] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
  const uint8_t leadTrail[4] = {0, 1, 2, 0};
  const uint8_t consecZeros[4] = {1, 0, 0, 2};
  const uint8_t noZeros[10] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};

  assertCobsRoundTrip(allZeros, sizeof(allZeros));
  assertCobsRoundTrip(leadTrail, sizeof(leadTrail));
  assertCobsRoundTrip(consecZeros, sizeof(consecZeros));
  assertCobsRoundTrip(noZeros, sizeof(noZeros));

  // Boundary: 254 consecutive non-zero bytes must encode to exactly 255 bytes (len + 1).
  uint8_t maxBlock[254];
  uint8_t maxEncoded[260] = {0};
  uint8_t maxDecoded[260] = {0};
  std::memset(maxBlock, 0x01, sizeof(maxBlock));
  const size_t maxEncLen = protocol::cobsEncode(maxBlock, sizeof(maxBlock), maxEncoded);
  assert(maxEncLen == 255);
  for (size_t i = 0; i < maxEncLen; ++i) {
    assert(maxEncoded[i] != 0x00);
  }
  const size_t maxDecLen =
      protocol::cobsDecode(maxEncoded, maxEncLen, maxDecoded, sizeof(maxDecoded));
  assert(maxDecLen == sizeof(maxBlock));
  assert(std::memcmp(maxBlock, maxDecoded, sizeof(maxBlock)) == 0);

  // Malformed frames must return 0 without out-of-bounds reads.
  uint8_t out[16] = {0};
  assert(protocol::cobsDecode(out, 0, out, sizeof(out)) == 0);

  const uint8_t embeddedZero[3] = {2, 0, 1};
  assert(protocol::cobsDecode(embeddedZero, sizeof(embeddedZero), out, sizeof(out)) == 0);

  const uint8_t overrunCode[2] = {5, 1};
  assert(protocol::cobsDecode(overrunCode, sizeof(overrunCode), out, sizeof(out)) == 0);

  uint8_t encoded[16] = {0};
  const size_t encLen = protocol::cobsEncode(noZeros, sizeof(noZeros), encoded);
  assert(protocol::cobsDecode(encoded, encLen, out, 5) == 0);
}

void printHex(const char* label, const uint8_t* buf, size_t len) {
  std::printf("%s:", label);
  for (size_t i = 0; i < len; ++i) {
    std::printf(" %02X", buf[i]);
  }
  std::printf("\n");
}

void testControlFrameRoundTrip(const char* label, ControlPacket in) {
  uint8_t frame[protocol::kControlFrameSize] = {0};
  const size_t frameLen = protocol::encodeControlFrame(in, frame);
  assert(frameLen == protocol::kControlFrameSize);
  for (size_t i = 0; i < frameLen - 1; ++i) {
    assert(frame[i] != 0x00);
  }
  assert(frame[frameLen - 1] == 0x00);

  ControlPacket out = {};
  assert(protocol::decodeControlFrame(frame, frameLen, out));
  assert(out.throttle == in.throttle);
  assert(out.steering == in.steering);
  assert(out.mode == in.mode);
  assert(out.flags == in.flags);
  assert(out.checksum == protocol::computeControlChecksum(out));

  // Also accept frame without trailing 0x00 delimiter.
  ControlPacket outNoDelim = {};
  assert(protocol::decodeControlFrame(frame, frameLen - 1, outNoDelim));
  assert(std::memcmp(&out, &outNoDelim, sizeof(ControlPacket)) == 0);

  // Flipping any single bit in the encoded body must fail decoding/CRC.
  for (size_t byteIdx = 0; byteIdx < frameLen - 1; ++byteIdx) {
    for (uint8_t bit = 0; bit < 8; ++bit) {
      uint8_t corrupted[protocol::kControlFrameSize];
      std::memcpy(corrupted, frame, frameLen);
      corrupted[byteIdx] ^= static_cast<uint8_t>(1u << bit);
      ControlPacket bad = {};
      assert(!protocol::decodeControlFrame(corrupted, frameLen, bad));
    }
  }

  printHex(label, frame, frameLen);
}

}  // namespace

int main() {
  testPacketLayout();
  testCrc32();
  testCobsEdgeCases();
  testControlFrameRoundTrip("GOLDEN_FAILSAFE", ControlPacket{500, 0, 1, FAILSAFE_BIT, 0});
  testControlFrameRoundTrip("GOLDEN_ACTIVE", ControlPacket{1000, -500, 1, 0, 0});
  std::printf("test_protocol: PASS\n");
  return 0;
}
