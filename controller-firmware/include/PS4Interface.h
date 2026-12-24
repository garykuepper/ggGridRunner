/**
 * @file PS4Interface.h
 * @brief Self-contained Hobbytronics PS4BT I2C reader that exposes mapped,
 *        deadzoned, failsafed throttle/steering plus a const accessor to the
 *        decoded report state for the diagnostic view.
 */

#ifndef PS4_INTERFACE_H
#define PS4_INTERFACE_H

#include <Arduino.h>

#include "PS4Logic.h"

class PS4Interface {
 public:
  static constexpr uint8_t kDefaultAddr = 0x29;
  static constexpr uint8_t kDeadzone = 10;
  static constexpr uint32_t kStaleMs = 400;

  explicit PS4Interface(uint8_t i2cAddr = kDefaultAddr);

  void begin();

  // Reads + decodes one 14-byte Hobbytronics I2C report with full error checks.
  // Returns true iff the I2C transaction succeeded and delivered all 14 bytes.
  bool poll();

  // True iff the last poll was OK AND at least two distinct reports have been
  // seen, with the most recent change within kStaleMs.
  bool connected() const;

  // True iff the failsafe is currently engaged (i.e. !connected()).
  bool failsafeActive() const { return !connected(); }

  // Mapped, deadzoned, failsafed values for the ControlPacket.
  uint16_t throttle() const;  // 0..1000, center 500
  int16_t steering() const;   // -500..+500, center 0

  // Diagnostic accessors.
  const PS4Report& raw() const { return _report; }
  uint8_t lastStatus() const { return _tracker.lastStatus(); }
  uint32_t okCount() const { return _tracker.okCount(); }
  uint32_t errCount() const { return _tracker.errCount(); }

 private:
  uint8_t _i2cAddr;
  PS4Report _report;
  PS4LinkTracker _tracker;
};

#endif  // PS4_INTERFACE_H
