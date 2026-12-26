#pragma once
#include <Arduino.h>

// Thin wrapper over the ESP32-C6 TWAI (CAN 2.0) controller 0.

struct CanFrame {
  uint32_t id = 0;
  bool     ext = false;   // 29-bit identifier
  uint8_t  dlc = 0;
  uint8_t  data[8] = {0};
};

namespace CanBus {

// (Re)start the controller at `bitrate` (125k/250k/500k/1M). Listen-only
// mode never drives the bus, not even ACK bits. No-op if already running so.
bool start(uint32_t bitrate, bool listenOnly = false);
void stop();
bool running();
uint32_t bitrate();
bool listenOnly();

// Transmit and wait until some node ACKs the frame. If nobody does within
// ackTimeoutMs (wrong bitrate, no ECU, bus fault) the frame is aborted so the
// controller does not keep retransmitting it, and false is returned.
bool send(const CanFrame& f, uint32_t ackTimeoutMs = 50);

bool receive(CanFrame& f, uint32_t timeoutMs);
void flushRx();

// Listen silently at `bitrate` for `ms`; reports frames seen and bus errors.
// Leaves the controller stopped.
void listenProbe(uint32_t bitrate, uint32_t ms, uint32_t& frames, uint32_t& errors);

// TX / RX error counters (for ATCS).
void errorCounters(uint32_t& tec, uint32_t& rec);

}  // namespace CanBus
