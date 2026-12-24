#include "PS4Interface.h"

#include <Wire.h>

PS4Interface::PS4Interface(uint8_t i2cAddr)
    : _i2cAddr(i2cAddr), _report{}, _tracker(kStaleMs) {}

void PS4Interface::begin() {
  Wire.begin();
  // Without this, a stuck SDA line (no pull-ups, missing slave, hung peripheral)
  // makes endTransmission() block forever and prevents the USB CDC 1200bps
  // auto-reset path from working — recovery then requires a manual double-tap.
#ifdef WIRE_HAS_TIMEOUT
  Wire.setWireTimeout(3000 /*us*/, true /*reset_with_timeout*/);
#endif
}

bool PS4Interface::poll() {
#ifdef WIRE_HAS_TIMEOUT
  Wire.clearWireTimeoutFlag();
#endif

  Wire.beginTransmission(_i2cAddr);
  Wire.write(static_cast<uint8_t>(0));
  const uint8_t txErr = Wire.endTransmission();

#ifdef WIRE_HAS_TIMEOUT
  if (Wire.getWireTimeoutFlag()) {
    _tracker.onError(kPS4StatusTimeout);
    return false;
  }
#endif
  if (txErr != 0) {
    _tracker.onError(txErr);
    return false;
  }

  const uint8_t requested = Wire.requestFrom(_i2cAddr, kPS4ReportLen);
  uint8_t raw[kPS4ReportLen] = {0};
  uint8_t idx = 0;
  while (Wire.available() > 0) {
    const int byteVal = Wire.read();
    if (byteVal < 0) {
      break;
    }
    if (idx < kPS4ReportLen) {
      raw[idx++] = static_cast<uint8_t>(byteVal);
    }
  }

#ifdef WIRE_HAS_TIMEOUT
  if (Wire.getWireTimeoutFlag()) {
    _tracker.onError(kPS4StatusTimeout);
    return false;
  }
#endif
  if (requested != kPS4ReportLen || idx != kPS4ReportLen) {
    _tracker.onError(kPS4StatusShortRead);
    return false;
  }
  if (!isValidPS4RawFrame(raw)) {
    _tracker.onError(kPS4StatusInvalidFrame);
    return false;
  }

  decodePS4Report(raw, _report);
  _tracker.onValidReport(raw, millis());
  return true;
}

bool PS4Interface::connected() const {
  return _tracker.connected(millis());
}

uint16_t PS4Interface::throttle() const {
  if (!connected()) {
    return 500;
  }
  return mapThrottle(_report.l_joystick_y, kDeadzone);
}

int16_t PS4Interface::steering() const {
  if (!connected()) {
    return 0;
  }
  return mapAxisSigned500(_report.r_joystick_x, kDeadzone);
}
