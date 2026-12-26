#include "link.h"
#include <WiFi.h>
#include <WiFiUdp.h>
#include "config.h"

namespace Link {
static WiFiUDP udp;
static bool    joined = false;
static uint32_t tryMs = 0;
static uint8_t tries = 0;
static char    buf[1500];
static char    ser[1500];
static size_t  nSer = 0;

static void join() {
  tryMs = millis();
  // straight to the known channel; every third time look on all of them
  WiFi.disconnect();
  if (++tries % 3) WiFi.begin(APEX_SSID, APEX_PASS, APEX_CHANNEL); else WiFi.begin(APEX_SSID, APEX_PASS);
}

void begin() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);
  WiFi.setSleep(false);
  join();
}

bool wifi() { return joined; }
bool up() { return joined || (bool)Serial; }

void poll(void (*onLine)(char*)) {
  const bool now = WiFi.status() == WL_CONNECTED;
  if (now != joined) {
    joined = now;
    if (now) { udp.begin(APEX_PORT); tries = 0; } else { udp.stop(); tryMs = millis(); }
  }
  if (!joined && millis() - tryMs > 7000) join();
  if (joined)
    while (udp.parsePacket() > 0) {
      const int n = udp.read(buf, sizeof(buf) - 1);
      if (n <= 0 || udp.remoteIP() != IPAddress(APEX_IP)) continue;
      buf[n] = 0;
      onLine(buf);
    }
  while (Serial.available()) {
    const char c = Serial.read();
    if (c == '\n' || c == '\r') { if (nSer) { ser[nSer] = 0; nSer = 0; onLine(ser); } }
    else if (nSer < sizeof(ser) - 1) ser[nSer++] = c;
  }
}

void send(const char* s, size_t n) {
  if (Serial && (size_t)Serial.availableForWrite() >= n) Serial.write((const uint8_t*)s, n);
  if (!joined) return;
  if (udp.beginPacket(IPAddress(APEX_IP), APEX_PORT)) { udp.write((const uint8_t*)s, n); udp.endPacket(); }
}
}  // namespace Link
