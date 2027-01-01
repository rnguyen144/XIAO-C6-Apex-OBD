// can_bus_sim.cpp - instead of can_bus.cpp in the "sim" build: a make-believe car on the CAN bus.
// Works on single CAN frames, so everything above it (multi-frame answers, waiting, refusals) is the real thing.
#include "can_bus.h"

namespace CanBus {
static bool on = false, listen_ = false;
static uint32_t rate_ = 0;
struct Out { CanFrame f; uint32_t at; bool used; };
static Out q[64];
// A computer does one thing at a time: what is asked while it still works on something is lost.
struct Ecu { uint32_t id; uint32_t freeAt; uint8_t msg[300]; size_t len, at; uint8_t seq; int16_t ea; uint8_t in[32]; size_t inLen, inAt; uint8_t inSeq; };
static Ecu ecus[8];
static Ecu& ecu(uint32_t id) { for (Ecu& e : ecus) if (e.id == id || !e.id) { e.id = id; return e; } return ecus[7]; }

static void push(uint32_t id, const uint8_t* d, uint32_t inMs) {
  for (Out& o : q) {
    if (o.used) continue;
    o.f = CanFrame(); o.f.id = id; o.f.dlc = 8; memcpy(o.f.data, d, 8);
    o.at = micros() + inMs * 1000; o.used = true;
    return;
  }
}
static void answer(uint32_t id, const uint8_t* b, size_t n, uint32_t inMs, int16_t ea = -1) {
  uint8_t d[8] = {0};
  const uint8_t o = ea >= 0;
  Ecu& e = ecu(id);
  e.freeAt = millis() + inMs; e.len = e.at = 0;
  if (o) d[0] = ea;
  if (n <= 7u - o) { d[o] = n; memcpy(d + o + 1, b, n); push(id, d, inMs); return; }
  memcpy(e.msg, b, n); e.len = n; e.at = 6 - o; e.seq = 1; e.ea = ea;
  d[o] = 0x10 | (n >> 8); d[o + 1] = n; memcpy(d + o + 2, b, 6 - o);
  push(id, d, inMs);
}
// rpm goes up and down between 800 and 7000 every 12 s; the rest follows
static float wave() { const float x = (millis() % 12000) / 6000.0f; return x < 1 ? x : 2 - x; }

// BMW's engine computer: how many bytes each number brings; 0 = doesn't know it
static size_t dme(uint16_t did, uint16_t rpm, uint8_t* b) {
  switch (did) {
    case 0x4807: b[0] = (rpm * 2) >> 8; b[1] = rpm * 2; return 2;
    case 0x4205: b[0] = 0x32; b[1] = 0x4D; return 2;
    case 0x4A2D: b[0] = 0x2F; b[1] = 0xD2; return 2;
    case 0x4AB0: b[0] = 0x64; b[1] = 0x59; return 2;
    case 0x58BA: b[0] = 0x02; b[1] = 0xBD; return 2;
    case 0x5813: b[0] = 0x2B; return 1;
    case 0x580F: b[0] = 0x9E; return 1;
    case 0x4408: b[0] = 925 >> 8; b[1] = 925 & 255; return 2;
    case 0x4201: for (int i = 0; i < 19; i++) b[i] = 0xA0 + i; return 19;
    case 0x4A4B: b[0] = 3; b[1] = 4; b[2] = 5; b[3] = 6; return 4;       // exactly one full frame is 6 bytes, this makes 7
  }
  return 0;
}
// r: the whole question
static void bmw(uint8_t who, const uint8_t* r, size_t n) {
  const uint32_t from = 0x600 + who;
  const float w = wave();
  const uint16_t rpm = 800 + 6200 * w, s = (uint16_t)(150 * w) * 100, did = r[1] << 8 | r[2];
  uint8_t b[300];
  size_t k = 0;
  if ((who != 0x12 && who != 0x29 && who != 0x18) || (int32_t)(ecu(from).freeAt - millis()) > 0) return;
  b[k++] = 0x62;
  if (who == 0x12 && r[0] == 0x22 && n >= 3 && (n & 1)) {
    if (did == 0x4411) { b[k++] = 0x44; b[k++] = 0x11; b[k++] = 1; answer(from, b, k, 170, 0xF1); ecu(from).freeAt = 0; return; }      // later than anyone waits
    for (size_t i = 1; i < n; i += 2) {
      uint8_t v[20];
      const size_t m = dme(r[i] << 8 | r[i + 1], rpm, v);
      if (!m) { const uint8_t no[] = {0x7F, r[0], 0x31}; answer(from, no, 3, 5, 0xF1); return; }
      b[k++] = r[i]; b[k++] = r[i + 1]; memcpy(b + k, v, m); k += m;
    }
    if (did == 0x4408) { const uint8_t wait[8] = {0xF1, 3, 0x7F, 0x22, 0x78}; push(from, wait, 3); }      // "wait" first
    answer(from, b, k, 20, 0xF1);                               // the same time however many it is asked for, like the real one
  } else if (who == 0x29 && r[0] == 0x22 && n == 3 && did == 0xDBE4) {       // wheel speeds: 11 bytes in two parts
    b[k++] = r[1]; b[k++] = r[2];
    for (int i = 0; i < 4; i++) { b[k++] = s >> 8; b[k++] = s; }
    const uint8_t other[8] = {0xF2, 3, 0x62, 0xDB, 0xE4};                    // for another tester: not ours
    push(from, other, 1);
    answer(from, b, k, 30, 0xF1);
  } else if (who == 0x29 && r[0] == 0x22 && n == 3 && did == 0xDC98) {       // a long one: 23 bytes
    b[k++] = r[1]; b[k++] = r[2];
    while (k < 23) { b[k] = k; k++; }
    answer(from, b, k, 30, 0xF1);
  } else if (who == 0x18 && r[0] == 0x22 && n == 3 && did == 0xDA2A) {
    b[k++] = r[1]; b[k++] = r[2]; b[k++] = 3; b[k++] = 0x20;
    answer(from, b, k, 12, 0xF1);
  } else {
    const uint8_t no[] = {0x7F, r[0], 0x31};
    answer(from, no, 3, 5, 0xF1);
  }
}
static void handle(const CanFrame& f) {
  const uint8_t o = f.id == 0x6F1, n = f.data[o] & 15, *r = f.data + o + 1;      // 6F1: a BMW's tester, asking computer data[0]
  const float w = wave();
  const uint16_t rpm = 800 + 6200 * w, kmh = 150 * w;
  if ((f.data[o] >> 4) == 3) {                                  // "send the rest", said to this computer
    Ecu& e = ecu(o ? 0x600u + f.data[0] : f.id >= 0x7E0 ? f.id + 8 : f.id + 0x100);
    if (o != (e.ea >= 0)) return;
    while (e.at < e.len) {
      uint8_t d[8] = {0};
      if (o) d[0] = e.ea;
      d[o] = 0x20 | (e.seq++ & 15);
      const size_t k = min((size_t)(7 - o), e.len - e.at);
      memcpy(d + o + 1, e.msg + e.at, k); e.at += k;
      push(e.id, d, 1);
    }
    return;
  }
  uint8_t b[300];
  size_t k = 0;
  if (o && (f.data[1] >> 4) == 1) {                             // the first part of a long question: go on, two frames at a time, 2 ms apart
    Ecu& e = ecu(0x600 + f.data[0]);
    if (f.data[0] != 0x12 || (int32_t)(e.freeAt - millis()) > 0) return;
    e.inLen = f.data[2]; memcpy(e.in, f.data + 3, 5); e.inAt = 5; e.inSeq = 1;
    const uint8_t go[8] = {0xF1, 0x30, 2, 2};
    push(e.id, go, 1);
  } else if (o && (f.data[1] >> 4) == 2) {
    Ecu& e = ecu(0x600 + f.data[0]);
    if (!e.inLen || (f.data[1] & 15) != (e.inSeq & 15)) { e.inLen = 0; return; }
    const size_t m = min((size_t)6, e.inLen - e.inAt);
    memcpy(e.in + e.inAt, f.data + 2, m); e.inAt += m; e.inSeq++;
    if (e.inAt >= e.inLen) { const size_t len = e.inLen; e.inLen = 0; bmw(f.data[0], e.in, len); }
    else if (e.inSeq % 2) { const uint8_t go[8] = {0xF1, 0x30, 2, 2}; push(e.id, go, 1); }
  } else if (o) {
    bmw(f.data[0], r, n);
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
void flushRx() { for (Out& o : q) o.used = false; }
void stop() { on = false; flushRx(); }
bool running() { return on; }
uint32_t bitrate() { return rate_; }
bool listenOnly() { return listen_; }
bool send(const CanFrame& f, uint32_t) { if (!on || listen_ || rate_ != 500000) return false; delayMicroseconds(300); handle(f); return true; }
bool receive(CanFrame& f, uint32_t waitMs) {
  const uint32_t t0 = millis();
  do {
    Out* first = nullptr;                                       // in the order of their times; the same time: as they were put in
    for (Out& o : q) if (o.used && (int32_t)(micros() - o.at) >= 0 && (!first || (int32_t)(o.at - first->at) < 0)) first = &o;
    if (first) { f = first->f; first->used = false; return true; }
    if (waitMs) delay(1);
  } while (millis() - t0 < waitMs);
  return false;
}
void listenProbe(uint32_t r, uint32_t ms, uint32_t& frames, uint32_t& errors) { delay(ms); frames = r == 500000 ? 50 : 0; errors = r == 500000 ? 0 : 9; }
void errorCounters(uint32_t& a, uint32_t& b) { a = b = 0; }
}  // namespace CanBus
