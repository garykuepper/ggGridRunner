/**
 * @file DiagnosticView.h
 * @brief 4-row 128x32 SSD1306 diagnostic dashboard. Renders PS4 link status,
 *        mapped ControlPacket values, raw sticks, and TX/I2C counters.
 */

#ifndef DIAGNOSTIC_VIEW_H
#define DIAGNOSTIC_VIEW_H

#include <Adafruit_SSD1306.h>

#include "DiagnosticFormat.h"
#include "PS4Interface.h"
#include "Protocol.h"

class DiagnosticView {
 public:
  static constexpr uint8_t kWidth = 128;
  static constexpr uint8_t kHeight = 32;
  static constexpr uint8_t kI2cAddr = 0x3C;

  DiagnosticView();

  // Initializes the OLED without re-running Wire.begin() so the caller's
  // Wire.setWireTimeout() configuration is preserved.
  bool begin();

  // One-shot boot banner; safe to call before the main loop starts.
  void showBoot(const char* msg);

  // Render the 4-row 128x32 diagnostic page.
  void render(const PS4Interface& ps4,
              const ControlPacket& lastTx,
              uint32_t txCount,
              uint16_t txRateHz);

 private:
  Adafruit_SSD1306 _display;
};

#endif  // DIAGNOSTIC_VIEW_H
