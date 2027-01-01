#include "isotp.h"

namespace IsoTp {

// Where a computer listens, from where it answers: 7E8 -> 7E0, 18DAF110 -> 18DA10F1.
static Addr listens(Addr a) {
  Addr r = a;
  if (a.ext) r.id = 0x18DA00F1 | ((a.id & 0xFF) << 8);
  else r.id = a.id - 8;
  return r;
}
static bool isStandard(const CanFrame& f) { return f.ext ? (f.id & 0xFFFFFF00) == 0x18DAF100 : f.id >= 0x7E8 && f.id <= 0x7EF; }

void Talk::start(Addr t, Addr r, const uint8_t* q, uint8_t len, uint32_t waitMs) {
  tx = t; rx = who = r;
  o = tx.ea >= 0 ? 1 : 0;                                       // where the frame's own content begins
  n = len; later = 0; total = got = 0;
  patience = wait = waitMs;
  startUs = micros();
  // to everyone at once only what fits one frame: there is nobody to say when to go on
  const bool all = tx.ext ? tx.id == 0x18DB33F1 : tx.id == 0x7DF;
  if (!n || n > MAX_REQ || (n > 7 - o && (all || !rx.id))) { end(BROKEN); return; }
  memcpy(req, q, n);
  CanFrame f;
  f.id = tx.id; f.ext = tx.ext; f.dlc = 8;
  if (o) f.data[0] = tx.ea;
  if (n <= 7 - o) {
    f.data[o] = n;
    memcpy(f.data + o + 1, req, n);
    state = WAIT;
  } else {
    f.data[o] = 0x10;
    f.data[o + 1] = n;
    sent = 6 - o;
    memcpy(f.data + o + 2, req, sent);
    seq = 1;
    state = ALLOW;
  }
  t0 = millis();
  if (!CanBus::send(f)) { end(NO_ACK); return; }
  t0 = millis();
}

// Does an answer that begins like this belong to our question? One that comes too late must not pass for the next one's.
bool Talk::mine(const uint8_t* d, uint8_t len) const {
  if (d[0] != (uint8_t)(req[0] + 0x40)) return false;
  switch (req[0]) {
    case 0x22:                                                  // may leave out numbers it doesn't know, the first one too
      if (len < 3 || n < 3) return true;
      for (uint8_t i = 1; i + 1 < n; i += 2) if (d[1] == req[i] && d[2] == req[i + 1]) return true;
      return false;
    case 0x01:
      if (len < 2 || n < 2) return true;
      for (uint8_t i = 1; i < n; i++) if (d[1] == req[i]) return true;
      return false;
    case 0x02: case 0x09: case 0x1A: case 0x21:
      return len < 2 || n < 2 || d[1] == req[1];
  }
  return true;
}

bool Talk::feed(const CanFrame& r) {
  if (state == IDLE) return false;
  if (who.id ? (r.id != who.id || r.ext != who.ext) : !(isStandard(r) && r.ext == tx.ext)) return false;
  if (r.dlc < 2 + o || (o && r.data[0] != (uint8_t)rx.ea)) return false;
  const uint8_t* d = r.data + o;
  const uint8_t have = r.dlc - o, pci = d[0] >> 4;              // bytes from d on
  if (pci == 3) {
    if (state != ALLOW) return true;
    const uint8_t what = d[0] & 15;
    if (what == 1) { if (++later > 10) end(TIMEOUT); else t0 = millis(); return true; }       // "not yet"
    if (what) { end(BROKEN); return true; }                     // "too long for me"
    block = have > 1 ? d[1] : 0;
    const uint8_t s = have > 2 ? d[2] : 0;
    gapMs = s <= 127 ? s : s >= 0xF1 && s <= 0xF9 ? 1 : 127;    // F1 to F9: tenths of a millisecond
    partMs = millis() - gapMs;
    state = PARTS;
    return true;
  }
  if (pci == 0 && state != REST) {
    const uint8_t len = d[0] & 15;
    if (!len || len >= have) return true;
    if (d[1] == 0x7F && len >= 3) {
      if (d[2] != req[0]) return true;                          // about another question
      if (d[3] == 0x78) {                                       // "wait, I'm working on it"
        if (++later > 10) { end(TIMEOUT); return true; }
        t0 = millis(); wait = 1000;
        return true;
      }
    } else if (!mine(d + 1, len)) return true;
    began = micros();
    memcpy(out, d + 1, len);
    who.id = r.id; who.ext = r.ext;
    end(len);
    return true;
  }
  if (pci == 1 && state == WAIT && r.dlc == 8) {
    if (!mine(d + 2, 6 - o)) return true;
    total = ((size_t)(d[0] & 15) << 8) | d[1];
    if (total < 8u - o || total > MAX_ANS) { end(BROKEN); return true; }
    began = micros();
    got = 6 - o;
    memcpy(out, d + 2, got);
    seq = 1;
    who.id = r.id; who.ext = r.ext;
    CanFrame fc;                                                // "send the rest, no pauses"
    const Addr to = rx.id ? tx : listens(who);
    // what was asked of everyone goes on with the one that answered
    fc.id = to.id; fc.ext = to.ext; fc.dlc = 8;
    if (!o && (fc.id == 0x7DF || fc.id == 0x18DB33F1)) fc.id = listens(who).id;
    if (o) fc.data[0] = tx.ea;
    fc.data[o] = 0x30;
    state = REST;
    if (!CanBus::send(fc)) { end(NO_ACK); return true; }
    t0 = millis(); wait = 250;
    return true;
  }
  if (pci == 2 && state == REST) {
    if ((d[0] & 15) != (seq & 15)) { end(BROKEN); return true; }     // one was lost
    seq++;
    const size_t k = min((size_t)(7 - o), total - got);
    if (have < k + 1) { end(BROKEN); return true; }
    memcpy(out + got, d + 1, k);
    got += k;
    t0 = millis();
    if (got >= total) end(total);
  }
  return true;
}

void Talk::step() {
  if (state == PARTS) {
    if (gapMs && millis() - partMs <= gapMs) return;
    CanFrame f;
    f.id = tx.id; f.ext = tx.ext; f.dlc = 8;
    if (o) f.data[0] = tx.ea;
    f.data[o] = 0x20 | (seq++ & 15);
    const uint8_t k = min(7 - o, n - sent);
    memcpy(f.data + o + 1, req + sent, k);
    sent += k;
    if (!CanBus::send(f)) { end(NO_ACK); return; }
    partMs = t0 = millis();
    if (sent >= n) { state = WAIT; wait = patience; }
    else if (block && !--block) state = ALLOW;
    return;
  }
  if (state != IDLE && millis() - t0 >= wait) end(TIMEOUT);
}

int ask(Addr tx, Addr rx, const uint8_t* req, uint8_t n, uint8_t* out, size_t max, uint32_t& at, Addr* from, uint32_t waitMs) {
  static Talk t;
  CanBus::flushRx();
  t.start(tx, rx, req, n, waitMs);
  while (t.busy()) {
    CanFrame r;
    if (CanBus::receive(r, 2)) t.feed(r);
    t.step();
  }
  if (t.result() <= 0) return t.result();
  if ((size_t)t.result() > max) return BROKEN;
  memcpy(out, t.data(), t.result());
  at = t.at();
  if (from) *from = t.from();
  return t.result();
}

}  // namespace IsoTp
