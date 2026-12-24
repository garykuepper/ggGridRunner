/**
 * @file main.cpp
 * @brief Controller firmware: 50Hz PS4 poll, 20Hz COBS+CRC32 XBee TX,
 *        5Hz 128x32 OLED render. Boots in FAILSAFE_BIT and remains failsafed
 *        until live changing PS4 reports arrive (see PS4Interface::connected()).
 */

#include <Arduino.h>
#include <Wire.h>

#include "DiagnosticView.h"
#include "PS4Interface.h"
#include "Protocol.h"

namespace {

constexpr uint32_t kPollPeriodMs = 20;     // 50 Hz
constexpr uint32_t kTxPeriodMs = 50;       // 20 Hz
constexpr uint32_t kRenderPeriodMs = 200;  // 5 Hz
constexpr uint32_t kRateWindowMs = 1000;

PS4Interface g_ps4;
DiagnosticView g_view;
bool g_oledReady = false;

ControlPacket g_lastTx = {500, 0, 1, FAILSAFE_BIT, 0};
uint32_t g_txCount = 0;
uint16_t g_txRateHz = 0;

void buildControlPacket() {
  g_lastTx.throttle = g_ps4.throttle();
  g_lastTx.steering = g_ps4.steering();
  g_lastTx.mode = 1;
  g_lastTx.flags = g_ps4.failsafeActive() ? FAILSAFE_BIT : 0;
  g_lastTx.checksum = protocol::computeControlChecksum(g_lastTx);
}

}  // namespace

void setup() {
  Serial1.begin(57600);
  g_ps4.begin();
  buildControlPacket();
  g_oledReady = g_view.begin();
  if (g_oledReady) {
    g_view.showBoot("v0.2 ready");
  }
}

void loop() {
  const uint32_t now = millis();
  static uint32_t lastPoll = 0;
  static uint32_t lastTx = 0;
  static uint32_t lastRender = 0;
  static uint32_t lastRateMark = 0;
  static uint32_t txCountAtMark = 0;

  if (now - lastPoll >= kPollPeriodMs) {
    lastPoll = now;
    g_ps4.poll();
    buildControlPacket();
  }

  if (now - lastTx >= kTxPeriodMs) {
    lastTx = now;
    uint8_t frame[protocol::kControlFrameSize] = {0};
    const size_t frameLen = protocol::encodeControlFrame(g_lastTx, frame);
    Serial1.write(frame, frameLen);
    g_txCount++;
  }

  if (now - lastRateMark >= kRateWindowMs) {
    g_txRateHz = static_cast<uint16_t>(g_txCount - txCountAtMark);
    txCountAtMark = g_txCount;
    lastRateMark = now;
  }

  if (g_oledReady && (now - lastRender >= kRenderPeriodMs)) {
    lastRender = now;
    g_view.render(g_ps4, g_lastTx, g_txCount, g_txRateHz);
  }
}
