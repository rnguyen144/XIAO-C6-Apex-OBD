#include "isotp.h"
#include "can_bus.h"

namespace IsoTp {

// Where a computer listens, from where it answers: 7E8 -> 7E0, 18DAF110 -> 18DA10F1.
static Addr listens(Addr a) {
  Addr r = a;
  if (a.ext) r.id = 0x18DA00F1 | ((a.id & 0xFF) << 8);
  else r.id = a.id - 8;
  return r;
}
static bool isStandard(const CanFrame& f) { return f.ext ? (f.id & 0xFFFFFF00) == 0x18DAF100 : f.id >= 0x7E8 && f.id <= 0x7EF; }

int ask(Addr tx, Addr rx, const uint8_t* req, uint8_t n, uint8_t* out, size_t max, uint32_t& at, Addr* from, uint32_t waitMs) {
  const uint8_t o = tx.ea >= 0 ? 1 : 0;                         // where the frame's own content begins
  if (!n || n > 7 - o) return BROKEN;
  CanBus::flushRx();
  CanFrame f;
  f.id = tx.id; f.ext = tx.ext; f.dlc = 8;
  if (o) f.data[0] = tx.ea;
  f.data[o] = n;
  memcpy(f.data + o + 1, req, n);
  if (!CanBus::send(f)) return NO_ACK;

  uint32_t t0 = millis(), wait = waitMs;
  size_t total = 0, got = 0;
  uint8_t seq = 0;
  bool multi = false;
  uint8_t pending = 0;
  Addr who = rx;
  while (millis() - t0 < wait) {
    CanFrame r;
    if (!CanBus::receive(r, 2)) continue;
    if (who.id ? (r.id != who.id || r.ext != who.ext) : !(isStandard(r) && r.ext == tx.ext)) continue;
    if (o && (r.dlc < 2 || r.data[0] != (uint8_t)rx.ea)) continue;
    const uint8_t* d = r.data + o;
    const uint8_t have = r.dlc > o ? r.dlc - o : 0;             // bytes from d on
    const uint8_t pci = d[0] >> 4;
    if (!multi && pci == 0) {
      const uint8_t len = d[0] & 15;
      if (!len || len >= have) continue;
      if (d[1] == 0x7F && len >= 3) {
        if (d[2] != req[0]) continue;                      // about someone else's question
        if (d[3] == 0x78) {                                // "wait, I'm working on it"
          if (++pending > 10) return TIMEOUT;
          t0 = millis(); wait = 1000;
          continue;
        }
      } else if (d[1] != (uint8_t)(req[0] + 0x40)) continue;
      if (len > max) return BROKEN;
      at = micros();
      memcpy(out, d + 1, len);
      if (from) { from->id = r.id; from->ext = r.ext; }
      return len;
    }
    if (!multi && pci == 1 && r.dlc == 8) {
      if (d[2] != (uint8_t)(req[0] + 0x40)) continue;
      total = ((size_t)(d[0] & 15) << 8) | d[1];
      if (total < 8u - o || total > max) return BROKEN;
      at = micros();
      got = 6 - o;
      memcpy(out, d + 2, got);
      seq = 1; multi = true;
      who.id = r.id; who.ext = r.ext;
      if (from) *from = who;
      CanFrame fc;                                              // "send the rest, no pauses"
      const Addr to = rx.id ? tx : listens(who);
      fc.id = to.id; fc.ext = to.ext; fc.dlc = 8; if (o) fc.data[0] = tx.ea;
      fc.data[o] = 0x30;
      if (!CanBus::send(fc)) return NO_ACK;
      t0 = millis(); wait = 250;
      continue;
    }
    if (multi && pci == 2) {
      if ((d[0] & 15) != (seq & 15)) return BROKEN;        // one was lost
      seq++;
      const size_t k = min((size_t)(7 - o), total - got);
      if (have < k + 1) return BROKEN;
      memcpy(out + got, d + 1, k);
      got += k;
      if (got >= total) return total;
      t0 = millis();
    }
  }
  return TIMEOUT;
}

}  // namespace IsoTp
