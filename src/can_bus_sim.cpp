// can_bus_sim.cpp - instead of can_bus.cpp in the "sim" build: a make-believe car on the CAN bus.
// Works on single CAN frames, so everything above it (multi-frame answers, waiting, refusals) is the real thing.
#include "can_bus.h"

namespace CanBus {
static bool on = false, listen_ = false;
static uint32_t rate_ = 0;
struct Out { CanFrame f; uint32_t at; };
static Out q[40];
static int qh = 0, qt = 0;
static uint8_t msg[300];                 // an answer being sent in parts
static size_t mLen = 0, mAt = 0;
static uint32_t mId = 0;
static uint8_t mSeq = 0;
static int16_t mEa = -1;                // BMW: the byte every frame starts with

static void push(uint32_t id, const uint8_t* d, uint32_t inMs) {
  Out& o = q[qt];
  o.f = CanFrame(); o.f.id = id; o.f.dlc = 8; memcpy(o.f.data, d, 8);
  o.at = millis() + inMs;
  qt = (qt + 1) % 40;
}
static void answer(uint32_t id, const uint8_t* b, size_t n, uint32_t inMs, int16_t ea = -1) {
  uint8_t d[8] = {0};
  const uint8_t o = ea >= 0;
  if (o) d[0] = ea;
  if (n <= 7u - o) { d[o] = n; memcpy(d + o + 1, b, n); push(id, d, inMs); return; }
  memcpy(msg, b, n); mLen = n; mAt = 6 - o; mSeq = 1; mId = id; mEa = ea;
  d[o] = 0x10 | (n >> 8); d[o + 1] = n; memcpy(d + o + 2, b, 6 - o);
  push(id, d, inMs);
}
// rpm goes up and down between 800 and 7000 every 12 s; the rest follows
static float wave() { const float x = (millis() % 12000) / 6000.0f; return x < 1 ? x : 2 - x; }

static void handle(const CanFrame& f) {
  const uint8_t o = f.id == 0x6F1, n = f.data[o] & 15, *r = f.data + o + 1;      // 6F1: a BMW's tester, asking computer data[0]
  const float w = wave();
  const uint16_t rpm = 800 + 6200 * w, kmh = 150 * w;
  if ((f.data[o] >> 4) == 3) {
    if (o != (mEa >= 0) || (o && mId != 0x600u + f.data[0])) return;      // said to the wrong one: nothing more comes           // "send the rest"
    while (mAt < mLen) {
      uint8_t d[8] = {0};
      if (o) d[0] = mEa;
      d[o] = 0x20 | (mSeq++ & 15);
      const size_t k = min((size_t)(7 - o), mLen - mAt);
      memcpy(d + o + 1, msg + mAt, k); mAt += k;
      push(mId, d, 1);
    }
    return;
  }
  uint8_t b[300];
  size_t k = 0;
  if (o) {
    const uint32_t from = 0x600 + f.data[0];
    if (f.data[0] != 0x12 && f.data[0] != 0x29) return;
    const uint16_t did = r[1] << 8 | r[2], s = kmh * 100;
    b[k++] = 0x62; b[k++] = r[1]; b[k++] = r[2];
    if (n == 3 && r[0] == 0x22 && did == 0xDBE4 && from == 0x629) {            // wheel speeds: 11 bytes in two parts
      for (int i = 0; i < 4; i++) { b[k++] = s >> 8; b[k++] = s; }
      const uint8_t other[8] = {0xF2, 3, 0x62, 0xDB, 0xE4};                     // for another tester: not ours
      push(from, other, 1);
      answer(from, b, k, 6, 0xF1);
    } else if (n == 3 && r[0] == 0x22 && did == 0x4408 && from == 0x612) {     // oil 92.5 degrees, after a "wait"
      const uint8_t wait[8] = {0xF1, 3, 0x7F, 0x22, 0x78};
      push(from, wait, 3);
      b[k++] = 925 >> 8; b[k++] = 925 & 255;
      answer(from, b, k, 20, 0xF1);
    } else if (n == 3 && r[0] == 0x22 && did == 0xDC98 && from == 0x629) {     // a long one: 23 bytes
      while (k < 23) { b[k] = k; k++; }
      answer(from, b, k, 6, 0xF1);
    } else if (n == 3 && r[0] == 0x22 && did == 0x4A4B && from == 0x612) {     // exactly one full frame is 6 bytes, this is 7
      while (k < 7) { b[k] = k; k++; }
      answer(from, b, k, 6, 0xF1);
    } else {
      const uint8_t no[] = {0x7F, r[0], 0x31};
      answer(from, no, 3, 5, 0xF1);
    }
  } else if ((f.id == 0x7DF || f.id == 0x7E0) && r[0] == 0x01) {
    b[k++] = 0x41;
    for (int i = 1; i < n; i++) {
      const uint8_t p = r[i];
      switch (p) {
        case 0x00: b[k++] = p; b[k++] = 0x18; b[k++] = 0x3A; b[k++] = 0x80; b[k++] = 0x01; break;      // 04 05 0B 0C 0D 0F 11 20
        case 0x20: b[k++] = p; b[k++] = 0; b[k++] = 0; b[k++] = 0; b[k++] = 0; break;
        case 0x04: b[k++] = p; b[k++] = 40 + 200 * w; break;
        case 0x05: b[k++] = p; b[k++] = 88 + 40; break;
        case 0x0B: b[k++] = p; b[k++] = 30 + 68 * w; break;
        case 0x0C: b[k++] = p; b[k++] = (rpm * 4) >> 8; b[k++] = rpm * 4; break;
        case 0x0D: b[k++] = p; b[k++] = kmh; break;
        case 0x0F: b[k++] = p; b[k++] = 31 + 40; break;
        case 0x11: b[k++] = p; b[k++] = 30 + 220 * w; break;
      }
    }
    if (k > 1) answer(0x7E8, b, k, 8);
  } else if (f.id == 0x7E0 && r[0] == 0x09) {
    const char* vin = "APEXS1M0CAR000001";
    b[k++] = 0x49; b[k++] = 2; b[k++] = 1;
    while (*vin) b[k++] = *vin++;
    answer(0x7E8, b, k, 20);
  } else if (f.id == 0x7E0 && r[0] == 0x03) {
    const uint8_t c[] = {0x43, 2, 0x01, 0x33, 0x04, 0x20};
    answer(0x7E8, c, 6, 12);
  } else if (f.id == 0x5F2 && r[0] == 0x21 && r[1] == 0x04) {       // wheel speeds, first "wait", then 20 bytes
    const uint8_t wait[8] = {3, 0x7F, 0x21, 0x78};
    push(0x6F2, wait, 4);
    b[k++] = 0x61; b[k++] = 4;
    const uint16_t s = kmh / 0.05625f;
    for (int i = 0; i < 4; i++) { b[k++] = s; b[k++] = s >> 8; }
    while (k < 22) b[k++] = 0;
    answer(0x6F2, b, k, 30);
  } else if (f.id == 0x5F0 && r[0] == 0x21 && r[1] == 0x06) {       // a long one
    b[k++] = 0x61; b[k++] = 6;
    while (k < 112) { b[k] = k; k++; }
    answer(0x6F0, b, k, 15);
  } else if (f.id == 0x7E0) {
    const uint8_t no[] = {0x7F, r[0], 0x11};
    answer(0x7E8, no, 3, 6);
  }
}

bool start(uint32_t r, bool l) { on = true; rate_ = r; listen_ = l; return true; }
void stop() { on = false; qh = qt; }
bool running() { return on; }
uint32_t bitrate() { return rate_; }
bool listenOnly() { return listen_; }
bool send(const CanFrame& f, uint32_t) { if (!on || listen_ || rate_ != 500000) return false; delayMicroseconds(300); handle(f); return true; }
bool receive(CanFrame& f, uint32_t waitMs) {
  const uint32_t t0 = millis();
  do {
    if (qh != qt && (int32_t)(millis() - q[qh].at) >= 0) { f = q[qh].f; qh = (qh + 1) % 40; return true; }
    delay(1);
  } while (millis() - t0 < waitMs);
  return false;
}
void flushRx() { qh = qt; }
void listenProbe(uint32_t r, uint32_t ms, uint32_t& frames, uint32_t& errors) { delay(ms); frames = r == 500000 ? 50 : 0; errors = r == 500000 ? 0 : 9; }
void errorCounters(uint32_t& a, uint32_t& b) { a = b = 0; }
}  // namespace CanBus
