/**
 * @file PS4Logic.h
 * @brief Pure, Arduino-free Hobbytronics PS4BT 14-byte report decoding,
 *        smooth deadzoned stick mapping, and live-link heartbeat tracking.
 */

#ifndef PS4_LOGIC_H
#define PS4_LOGIC_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

constexpr uint8_t kPS4ReportLen = 14;
constexpr uint8_t kPS4StatusOk = 0x00;
constexpr uint8_t kPS4StatusInvalidFrame = 0xFC;
constexpr uint8_t kPS4StatusShortRead = 0xFD;
constexpr uint8_t kPS4StatusTimeout = 0xFE;
constexpr uint8_t kPS4StatusUnpolled = 0xFF;

// Rejects all-0x00 (cleared adapter buffer) and all-0xFF (floating bus ACK)
// frames, neither of which is a valid DualShock 4 HID report.
inline bool isValidPS4RawFrame(const uint8_t raw[kPS4ReportLen]) {
  bool allZero = true;
  bool allFF = true;
  for (uint8_t i = 0; i < kPS4ReportLen; ++i) {
    if (raw[i] != 0x00u) {
      allZero = false;
    }
    if (raw[i] != 0xFFu) {
      allFF = false;
    }
  }
  return !allZero && !allFF;
}

struct PS4Report {
  uint8_t l_joystick_x = 0;
  uint8_t l_joystick_y = 0;
  uint8_t r_joystick_x = 0;
  uint8_t r_joystick_y = 0;
  uint8_t accel_x = 0;
  uint8_t accel_y = 0;
  uint8_t l2 = 0;
  uint8_t r2 = 0;

  uint8_t button_left = 0;
  uint8_t button_down = 0;
  uint8_t button_right = 0;
  uint8_t button_up = 0;
  uint8_t button_square = 0;
  uint8_t button_x = 0;
  uint8_t button_circle = 0;
  uint8_t button_triangle = 0;

  uint8_t button_l1 = 0;
  uint8_t button_r1 = 0;
  uint8_t button_l2 = 0;
  uint8_t button_r2 = 0;
  uint8_t button_share = 0;
  uint8_t button_options = 0;
  uint8_t button_l3 = 0;
  uint8_t button_r3 = 0;

  uint8_t button_ps4 = 0;
  uint8_t button_tpad = 0;

  uint8_t tpad_x = 0;
  uint8_t tpad_y = 0;
  uint8_t battery = 0;
};

inline void decodePS4Report(const uint8_t raw[kPS4ReportLen], PS4Report& out) {
  out.l_joystick_x = raw[0];
  out.l_joystick_y = raw[1];
  out.r_joystick_x = raw[2];
  out.r_joystick_y = raw[3];
  out.accel_x = raw[4];
  out.accel_y = raw[5];
  out.l2 = raw[6];
  out.r2 = raw[7];

  const uint8_t hat = raw[8] & 0x0Fu;
  out.button_left = (hat == 5 || hat == 6 || hat == 7) ? 1u : 0u;
  out.button_down = (hat == 3 || hat == 4 || hat == 5) ? 1u : 0u;
  out.button_right = (hat == 1 || hat == 2 || hat == 3) ? 1u : 0u;
  out.button_up = (hat == 0 || hat == 1 || hat == 7) ? 1u : 0u;

  out.button_square = (raw[8] >> 4) & 0x01u;
  out.button_x = (raw[8] >> 5) & 0x01u;
  out.button_circle = (raw[8] >> 6) & 0x01u;
  out.button_triangle = (raw[8] >> 7) & 0x01u;

  out.button_l1 = raw[9] & 0x01u;
  out.button_r1 = (raw[9] >> 1) & 0x01u;
  out.button_l2 = (raw[9] >> 2) & 0x01u;
  out.button_r2 = (raw[9] >> 3) & 0x01u;
  out.button_share = (raw[9] >> 4) & 0x01u;
  out.button_options = (raw[9] >> 5) & 0x01u;
  out.button_l3 = (raw[9] >> 6) & 0x01u;
  out.button_r3 = (raw[9] >> 7) & 0x01u;

  out.button_ps4 = raw[10] & 0x01u;
  out.button_tpad = (raw[10] >> 1) & 0x01u;

  out.tpad_x = raw[11];
  out.tpad_y = raw[12];
  out.battery = raw[13];
}

// Smooth symmetric rescaling from deadzone edge onto -500..+500 (center 0).
inline int16_t mapAxisSigned500(uint8_t raw, uint8_t deadzone) {
  const int16_t band = static_cast<int16_t>(deadzone);
  const int16_t v = static_cast<int16_t>(raw) - 128;
  if (v >= -band && v <= band) {
    return 0;
  }
  int32_t scaled = 0;
  if (v > band) {
    const int32_t span = 127 - band;
    scaled = (span > 0) ? (static_cast<int32_t>(v - band) * 500L / span) : 500L;
  } else {
    const int32_t span = 128 - band;
    scaled = (span > 0) ? (static_cast<int32_t>(v + band) * 500L / span) : -500L;
  }
  if (scaled < -500) scaled = -500;
  if (scaled > 500) scaled = 500;
  return static_cast<int16_t>(scaled);
}

// Left stick Y: 0 = full up (forward -> 1000), 255 = full down (reverse -> 0).
inline uint16_t mapThrottle(uint8_t rawLeftY, uint8_t deadzone) {
  const int32_t out = 500L - static_cast<int32_t>(mapAxisSigned500(rawLeftY, deadzone));
  if (out < 0) return 0;
  if (out > 1000) return 1000;
  return static_cast<uint16_t>(out);
}

class PS4LinkTracker {
 public:
  explicit PS4LinkTracker(uint32_t staleMs = 400)
      : _staleMs(staleMs),
        _lastChangeMs(0),
        _okCount(0),
        _errCount(0),
        _lastStatus(kPS4StatusUnpolled),
        _hasPrevReport(false),
        _everChanged(false),
        _prevRaw{} {}

  void onValidReport(const uint8_t raw[kPS4ReportLen], uint32_t nowMs) {
    if (!isValidPS4RawFrame(raw)) {
      onError(kPS4StatusInvalidFrame);
      return;
    }
    _lastStatus = kPS4StatusOk;
    _okCount++;
    if (!_hasPrevReport) {
      memcpy(_prevRaw, raw, kPS4ReportLen);
      _hasPrevReport = true;
      return;
    }
    if (memcmp(raw, _prevRaw, kPS4ReportLen) != 0) {
      memcpy(_prevRaw, raw, kPS4ReportLen);
      _lastChangeMs = nowMs;
      _everChanged = true;
    }
  }

  void onError(uint8_t status) {
    _lastStatus = (status == kPS4StatusOk) ? kPS4StatusShortRead : status;
    _errCount++;
    _hasPrevReport = false;
    _everChanged = false;
  }

  bool connected(uint32_t nowMs) const {
    if (_lastStatus != kPS4StatusOk || !_everChanged) {
      return false;
    }
    return (nowMs - _lastChangeMs) <= _staleMs;
  }

  uint8_t lastStatus() const { return _lastStatus; }
  uint32_t okCount() const { return _okCount; }
  uint32_t errCount() const { return _errCount; }

 private:
  uint32_t _staleMs;
  uint32_t _lastChangeMs;
  uint32_t _okCount;
  uint32_t _errCount;
  uint8_t _lastStatus;
  bool _hasPrevReport;
  bool _everChanged;
  uint8_t _prevRaw[kPS4ReportLen];
};

#endif  // PS4_LOGIC_H
