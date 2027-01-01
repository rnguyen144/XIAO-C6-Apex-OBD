// isotp.h - one question to a car computer and its answer, over CAN (ISO 15765-2).
#pragma once
#include <Arduino.h>

// ea: BMW puts the address of the computer a frame is for into its first byte (ISO-TP extended addressing); -1 = not used.
struct Addr { uint32_t id = 0; bool ext = false; int16_t ea = -1; };

namespace IsoTp {
enum : int { NO_ACK = -1, TIMEOUT = -2, BROKEN = -3 };
// Sends 1 to 7 bytes (with ea: 6) to `tx` and waits for the answer from `rx`. rx.id 0 = whichever standard engine
// computer answers first; it is put into `from`. Returns the answer's length, or one of the errors.
// `at` = micros() when the answer began: that is when the value was read.
int ask(Addr tx, Addr rx, const uint8_t* req, uint8_t n, uint8_t* out, size_t max, uint32_t& at, Addr* from = nullptr, uint32_t waitMs = 120);
}
