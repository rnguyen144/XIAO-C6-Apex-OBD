// isotp.h - questions to the car's computers and their answers, over CAN (ISO 15765-2).
#pragma once
#include <Arduino.h>
#include "can_bus.h"

// ea: BMW puts the address of the computer a frame is for into its first byte (ISO-TP extended addressing); -1 = not used.
struct Addr { uint32_t id = 0; bool ext = false; int16_t ea = -1; };

namespace IsoTp {
enum : int { NO_ACK = -1, TIMEOUT = -2, BROKEN = -3 };
static const uint8_t MAX_REQ = 24;     // service and eleven 2-byte numbers, with a byte to spare
static const size_t MAX_ANS = 512;

// One question and its answer. Several can run side by side as long as each is with another computer:
// start(), then give every frame that comes in to feed() and call step() often until busy() is false; result() then tells.
class Talk {
 public:
  // Up to 7 bytes (with ea: 6) go in one frame, more in several. rx.id 0 = whichever standard engine computer answers first.
  void start(Addr tx, Addr rx, const uint8_t* req, uint8_t n, uint32_t waitMs = 120);
  bool feed(const CanFrame& r);        // true: the frame was part of this talk
  void step();
  void drop() { state = IDLE; }
  bool busy() const { return state != IDLE; }
  int result() const { return res; }   // the answer's length, or one of the errors
  const uint8_t* data() const { return out; }
  uint32_t at() const { return began; }      // micros() when the answer began: that is when the value was read
  uint32_t tookUs() const { return took; }   // from the first frame sent to the last one received
  Addr from() const { return who; }

 private:
  enum : uint8_t { IDLE, ALLOW, PARTS, WAIT, REST } state = IDLE;   // ALLOW: until we may send on; PARTS: sending; WAIT: for the answer; REST: its other frames
  Addr tx, rx, who;
  uint8_t req[MAX_REQ], n = 0, o = 0, sent = 0, seq = 0, later = 0, block = 0, gapMs = 0;
  uint8_t out[MAX_ANS];
  size_t total = 0, got = 0;
  uint32_t t0 = 0, wait = 0, patience = 0, partMs = 0, began = 0, startUs = 0, took = 0;
  int res = 0;
  void end(int r) { res = r; took = micros() - startUs; state = IDLE; }
  bool mine(const uint8_t* d, uint8_t len) const;
};

// The same for a single question, waiting until it is over.
int ask(Addr tx, Addr rx, const uint8_t* req, uint8_t n, uint8_t* out, size_t max, uint32_t& at, Addr* from = nullptr, uint32_t waitMs = 120);
}
