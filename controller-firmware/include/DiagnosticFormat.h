/**
 * @file DiagnosticFormat.h
 * @brief Pure, Arduino-free 4-row x 21-col formatter for the 128x32 OLED
 *        diagnostic display.
 */

#ifndef DIAGNOSTIC_FORMAT_H
#define DIAGNOSTIC_FORMAT_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

constexpr size_t kOledRows = 4;
constexpr size_t kOledCols = 21;

struct DiagnosticSnapshot {
  bool connected = false;
  uint8_t lastStatus = 0xFF;
  uint32_t errCount = 0;
  uint8_t battery = 0;
  uint8_t lx = 0;
  uint8_t ly = 0;
  uint8_t rx = 0;
  uint8_t ry = 0;
  uint16_t throttle = 500;
  int16_t steering = 0;
  uint32_t txCount = 0;
  uint16_t txRateHz = 0;
};

inline void formatDiagnosticLines(const DiagnosticSnapshot& snap,
                                  char out[kOledRows][kOledCols + 1]) {
  uint16_t batPct = static_cast<uint16_t>((static_cast<uint16_t>(snap.battery) * 100u) / 255u);
  if (batPct > 100u) {
    batPct = 100u;
  }
  const uint16_t rateClamped = (snap.txRateHz > 99u) ? 99u : snap.txRateHz;
  const uint32_t errClamped = (snap.errCount > 999UL) ? 999UL : snap.errCount;
  const uint32_t pktMod = snap.txCount % 100000UL;

  snprintf(out[0], kOledCols + 1, "PS4:%s BAT:%3u%% TX:%02u",
           snap.connected ? "OK" : "FS",
           static_cast<unsigned>(batPct),
           static_cast<unsigned>(rateClamped));

  snprintf(out[1], kOledCols + 1, "THR:%04u STR:%+05d",
           static_cast<unsigned>(snap.throttle),
           static_cast<int>(snap.steering));

  snprintf(out[2], kOledCols + 1, "L:%03u,%03u R:%03u,%03u",
           static_cast<unsigned>(snap.lx),
           static_cast<unsigned>(snap.ly),
           static_cast<unsigned>(snap.rx),
           static_cast<unsigned>(snap.ry));

  snprintf(out[3], kOledCols + 1, "P:%05lu E:%03lu S:%02X",
           static_cast<unsigned long>(pktMod),
           static_cast<unsigned long>(errClamped),
           static_cast<unsigned>(snap.lastStatus));
}

#endif  // DIAGNOSTIC_FORMAT_H
