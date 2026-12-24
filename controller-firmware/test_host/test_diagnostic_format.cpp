#include "DiagnosticFormat.h"

#include <cassert>
#include <cstdio>
#include <cstring>

namespace {

void testNormalSnapshot() {
  DiagnosticSnapshot snap{};
  snap.connected = true;
  snap.lastStatus = 0x00;
  snap.errCount = 0;
  snap.battery = 222;
  snap.lx = 128;
  snap.ly = 128;
  snap.rx = 128;
  snap.ry = 128;
  snap.throttle = 500;
  snap.steering = 0;
  snap.txCount = 1234;
  snap.txRateHz = 20;

  char lines[kOledRows][kOledCols + 1] = {};
  formatDiagnosticLines(snap, lines);

  assert(std::strcmp(lines[0], "PS4:OK BAT: 87% TX:20") == 0);
  assert(std::strcmp(lines[1], "THR:0500 STR:+0000") == 0);
  assert(std::strcmp(lines[2], "L:128,128 R:128,128") == 0);
  assert(std::strcmp(lines[3], "P:01234 E:000 S:00") == 0);
}

void testExtremeFailsafeSnapshot() {
  DiagnosticSnapshot snap{};
  snap.connected = false;
  snap.lastStatus = 0xFE;
  snap.errCount = 99999;
  snap.battery = 255;
  snap.lx = 255;
  snap.ly = 255;
  snap.rx = 255;
  snap.ry = 255;
  snap.throttle = 1000;
  snap.steering = -500;
  snap.txCount = 1234567;
  snap.txRateHz = 150;

  char lines[kOledRows][kOledCols + 1] = {};
  formatDiagnosticLines(snap, lines);

  for (size_t r = 0; r < kOledRows; ++r) {
    assert(std::strlen(lines[r]) <= kOledCols);
  }
  assert(std::strcmp(lines[0], "PS4:FS BAT:100% TX:99") == 0);
  assert(std::strcmp(lines[1], "THR:1000 STR:-0500") == 0);
  assert(std::strcmp(lines[2], "L:255,255 R:255,255") == 0);
  assert(std::strcmp(lines[3], "P:34567 E:999 S:FE") == 0);
}

}  // namespace

int main() {
  testNormalSnapshot();
  testExtremeFailsafeSnapshot();
  std::printf("test_diagnostic_format: PASS\n");
  return 0;
}
