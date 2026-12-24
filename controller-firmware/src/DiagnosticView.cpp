#include "DiagnosticView.h"

#include <Wire.h>

DiagnosticView::DiagnosticView()
    : _display(kWidth, kHeight, &Wire, -1) {}

bool DiagnosticView::begin() {
  // periphBegin = false preserves PS4Interface::begin()'s Wire.setWireTimeout(3000, true).
  if (!_display.begin(SSD1306_SWITCHCAPVCC, kI2cAddr, true, false)) {
    return false;
  }
  _display.clearDisplay();
  _display.setTextSize(1);
  _display.setTextColor(SSD1306_WHITE);
  _display.display();
  return true;
}

void DiagnosticView::showBoot(const char* msg) {
  _display.clearDisplay();
  _display.setCursor(0, 0);
  _display.println(F("GridRunner ctrl"));
  _display.println(msg);
  _display.display();
}

void DiagnosticView::render(const PS4Interface& ps4,
                            const ControlPacket& lastTx,
                            uint32_t txCount,
                            uint16_t txRateHz) {
  const PS4Report& p = ps4.raw();
  DiagnosticSnapshot snap{};
  snap.connected = ps4.connected();
  snap.lastStatus = ps4.lastStatus();
  snap.errCount = ps4.errCount();
  snap.battery = p.battery;
  snap.lx = p.l_joystick_x;
  snap.ly = p.l_joystick_y;
  snap.rx = p.r_joystick_x;
  snap.ry = p.r_joystick_y;
  snap.throttle = lastTx.throttle;
  snap.steering = lastTx.steering;
  snap.txCount = txCount;
  snap.txRateHz = txRateHz;

  char lines[kOledRows][kOledCols + 1] = {};
  formatDiagnosticLines(snap, lines);

  _display.clearDisplay();
  _display.setCursor(0, 0);
  for (size_t row = 0; row < kOledRows; ++row) {
    _display.println(lines[row]);
  }
  _display.display();
}
