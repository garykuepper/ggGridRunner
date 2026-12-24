#include "PS4Logic.h"

#include <cassert>
#include <cstdint>
#include <cstdio>

namespace {

void testDecodeReport() {
  uint8_t raw[kPS4ReportLen] = {
      10,   // l_joystick_x
      20,   // l_joystick_y
      200,  // r_joystick_x
      210,  // r_joystick_y
      99,   // accel_x
      101,  // accel_y
      50,   // l2
      250,  // r2
      0x08, // d-pad neutral (8) + face buttons clear
      0xA5, // L1=1, R1=0, L2=1, R2=0, SHARE=0, OPT=1, L3=0, R3=1
      0x03, // PS4=1, TPAD=1
      77,   // tpad_x
      88,   // tpad_y
      222,  // battery
  };

  PS4Report rep;
  decodePS4Report(raw, rep);
  assert(rep.l_joystick_x == 10);
  assert(rep.l_joystick_y == 20);
  assert(rep.r_joystick_x == 200);
  assert(rep.r_joystick_y == 210);
  assert(rep.accel_x == 99);
  assert(rep.accel_y == 101);
  assert(rep.l2 == 50);
  assert(rep.r2 == 250);
  assert(rep.button_up == 0 && rep.button_right == 0 && rep.button_down == 0 &&
         rep.button_left == 0);
  assert(rep.button_square == 0 && rep.button_x == 0 && rep.button_circle == 0 &&
         rep.button_triangle == 0);
  assert(rep.button_l1 == 1 && rep.button_r1 == 0 && rep.button_l2 == 1 && rep.button_r2 == 0);
  assert(rep.button_share == 0 && rep.button_options == 1 && rep.button_l3 == 0 &&
         rep.button_r3 == 1);
  assert(rep.button_ps4 == 1 && rep.button_tpad == 1);
  assert(rep.tpad_x == 77 && rep.tpad_y == 88 && rep.battery == 222);

  // Verify all 8 d-pad hat directions + neutral (8) and face buttons.
  const uint8_t expectedDirs[9][4] = {
      // {up, right, down, left}
      {1, 0, 0, 0},  // 0: N
      {1, 1, 0, 0},  // 1: NE
      {0, 1, 0, 0},  // 2: E
      {0, 1, 1, 0},  // 3: SE
      {0, 0, 1, 0},  // 4: S
      {0, 0, 1, 1},  // 5: SW
      {0, 0, 0, 1},  // 6: W
      {1, 0, 0, 1},  // 7: NW
      {0, 0, 0, 0},  // 8: neutral
  };
  for (uint8_t hat = 0; hat <= 8; ++hat) {
    raw[8] = static_cast<uint8_t>(0xF0u | hat);
    decodePS4Report(raw, rep);
    assert(rep.button_up == expectedDirs[hat][0]);
    assert(rep.button_right == expectedDirs[hat][1]);
    assert(rep.button_down == expectedDirs[hat][2]);
    assert(rep.button_left == expectedDirs[hat][3]);
    assert(rep.button_square == 1 && rep.button_x == 1 && rep.button_circle == 1 &&
           rep.button_triangle == 1);
  }
}

void testSmoothSymmetricMapping() {
  constexpr uint8_t kBand = 10;
  for (uint16_t raw = 118; raw <= 138; ++raw) {
    assert(mapAxisSigned500(static_cast<uint8_t>(raw), kBand) == 0);
    assert(mapThrottle(static_cast<uint8_t>(raw), kBand) == 500);
  }
  // Smooth ramp out of deadzone (no +/-42 step jump).
  assert(mapAxisSigned500(139, kBand) == 4);
  assert(mapAxisSigned500(117, kBand) == -4);
  assert(mapThrottle(117, kBand) == 504);
  assert(mapThrottle(139, kBand) == 496);

  // Full symmetric rails.
  assert(mapAxisSigned500(0, kBand) == -500);
  assert(mapAxisSigned500(255, kBand) == 500);
  assert(mapThrottle(0, kBand) == 1000);
  assert(mapThrottle(255, kBand) == 0);
}

void testBootSilenceAndDeadCache() {
  PS4LinkTracker tracker(400);
  assert(!tracker.connected(0));
  assert(!tracker.connected(20));
  assert(tracker.lastStatus() == kPS4StatusUnpolled);
  assert(tracker.okCount() == 0 && tracker.errCount() == 0);

  tracker.onError(2);
  assert(!tracker.connected(20));
  assert(tracker.lastStatus() == 2);
  assert(tracker.errCount() == 1);

  // Repeated identical non-zero cached reports from boot must NEVER unlock connected().
  const uint8_t cached[kPS4ReportLen] = {128, 128, 128, 128, 42, 77, 0, 0, 8, 0, 0, 0, 0, 200};
  for (uint32_t t = 20; t <= 200; t += 20) {
    tracker.onValidReport(cached, t);
    assert(!tracker.connected(t));
  }
  assert(tracker.okCount() == 10);
  assert(tracker.lastStatus() == kPS4StatusOk);

  // Second distinct report proves a live link.
  uint8_t live[kPS4ReportLen] = {128, 128, 128, 128, 43, 77, 0, 0, 8, 0, 0, 0, 0, 200};
  tracker.onValidReport(live, 220);
  assert(tracker.connected(220));
}

void testDeskStillAndImmediateError() {
  PS4LinkTracker tracker(400);
  uint8_t r1[kPS4ReportLen] = {128, 128, 128, 128, 10, 20, 0, 0, 8, 0, 0, 0, 0, 100};
  uint8_t r2[kPS4ReportLen] = {128, 128, 128, 128, 10, 20, 0, 0, 8, 0, 0, 0, 0, 101};

  tracker.onValidReport(r1, 100);
  assert(!tracker.connected(100));

  // Changing only byte 13 (battery) while accel_x/accel_y are unchanged keeps link live.
  tracker.onValidReport(r2, 120);
  assert(tracker.connected(120));

  // Stays connected through exact stale boundary, trips at stale + 1 ms.
  tracker.onValidReport(r2, 520);
  assert(tracker.connected(520));
  assert(!tracker.connected(521));

  // Re-establish live link, then verify any single I2C error drops connected immediately.
  r2[0] = 129;
  tracker.onValidReport(r2, 600);
  assert(tracker.connected(600));
  tracker.onError(kPS4StatusShortRead);
  assert(!tracker.connected(600));
  assert(tracker.lastStatus() == kPS4StatusShortRead);
  assert(tracker.errCount() == 1);
}

void testMillisRollover() {
  PS4LinkTracker tracker(400);
  uint8_t r1[kPS4ReportLen] = {128, 128, 128, 128, 1, 2, 0, 0, 8, 0, 0, 0, 0, 100};
  uint8_t r2[kPS4ReportLen] = {128, 128, 128, 128, 2, 2, 0, 0, 8, 0, 0, 0, 0, 100};

  tracker.onValidReport(r1, 0xFFFFFF00u);
  tracker.onValidReport(r2, 0xFFFFFF64u);
  assert(tracker.connected(0x00000050u));   // 236 ms elapsed <= 400
  assert(!tracker.connected(0x00000100u));  // 412 ms elapsed > 400
}

}  // namespace

int main() {
  testDecodeReport();
  testSmoothSymmetricMapping();
  testBootSilenceAndDeadCache();
  testDeskStillAndImmediateError();
  testMillisRollover();
  std::printf("test_ps4_logic: PASS\n");
  return 0;
}
