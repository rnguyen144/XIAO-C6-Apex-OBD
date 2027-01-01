// over_air.h - firmware updates over Wi-Fi, the same file in XIAO-C6-Apex and XIAO-C6-Apex-OBD.
// http://<board>/ shows the version, POST /update (a form with one file) installs firmware.bin.
// Two nets under it: a file made for another kind of board is refused, and new firmware that doesn't get as far as
// working() goes away again: the next start brings the old one back.
#pragma once
#include <Arduino.h>
#include <Update.h>
#include <WebServer.h>
#include <esp_mac.h>
#include <esp_ota_ops.h>

// The core would otherwise call every new firmware good as soon as it starts.
extern "C" bool verifyRollbackLater() { return true; }

namespace OverAir {
static WebServer web(80);
static String page;
static const char *mark;             // text that only this board's firmware contains
static void (*onStart)();
static bool started = false, ok = false, right = false;
static char tail[24];                // the end of the last piece: the mark may lie across two
static size_t nTail = 0;

// The last four digits of the board's serial number: tells boards apart.
static const char *id() {
  static char s[5] = "";
  if (!*s) { uint8_t m[6] = {}; esp_read_mac(m, ESP_MAC_WIFI_STA); snprintf(s, sizeof(s), "%02X%02X", m[4], m[5]); }
  return s;
}

static void look(const uint8_t *b, size_t n) {
  const size_t k = strlen(mark);
  if (right) return;
  uint8_t join[2 * sizeof(tail)];
  const size_t head = min(n, k - 1);
  memcpy(join, tail, nTail);
  memcpy(join + nTail, b, head);
  right = memmem(join, nTail + head, mark, k) || memmem(b, n, mark, k);
  if (n >= k - 1) { nTail = k - 1; memcpy(tail, b + n - nTail, nTail); }
  else { const size_t all = nTail + n, keep = min(all, k - 1); memcpy(tail, join + all - keep, keep); nTail = keep; }
}

static void begin(const char *name, const char *fw, const char *theMark, void (*starting)()) {
  mark = theMark;
  onStart = starting;
  page = String("<!doctype html><meta name=viewport content='width=device-width'><title>") + name + "</title>"
    "<body style='font-family:sans-serif;max-width:420px;margin:40px auto;padding:0 16px'>"
    "<h2>" + name + "</h2><p>Firmware " + fw + "</p><p>Board " + id() + "</p><form method=post action=/update enctype=multipart/form-data>"
    "<input type=file name=f accept=.bin required><p><button>Install update</button></form>"
    "<p>Choose firmware.bin and keep the power on until it says done.";
  web.on("/", HTTP_GET, [] { web.send(200, "text/html", page); });
  web.on("/update", HTTP_POST,
    [] {
      web.sendHeader("Connection", "close");
      if (ok) { web.send(200, "text/plain", "Done. The board is restarting."); delay(500); ESP.restart(); }
      else web.send(500, "text/plain", String("Update failed: ") + (!started ? "no file" : !right ? "this file is not for this board" : Update.errorString()) + ". The old firmware is still in place.");
      started = false;
    },
    [] {
      HTTPUpload &u = web.upload();
      if (u.status == UPLOAD_FILE_START) { ok = right = false; nTail = 0; started = true; if (onStart) onStart(); if (Update.isRunning()) Update.abort(); Update.begin(UPDATE_SIZE_UNKNOWN); }
      else if (u.status == UPLOAD_FILE_WRITE) { look(u.buf, u.currentSize); if (Update.isRunning()) Update.write(u.buf, u.currentSize); }
      else if (u.status == UPLOAD_FILE_END) { if (!right) Update.abort(); else ok = Update.isRunning() && Update.end(true); }
      else if (u.status == UPLOAD_FILE_ABORTED) Update.abort();
    });
  web.begin();
}
static void poll() { web.handleClient(); }

// Call when the board can be reached: this firmware stays.
static void working() {
  static bool done = false;
  if (done) return;
  done = true;
  esp_ota_img_states_t s;
  if (esp_ota_get_state_partition(esp_ota_get_running_partition(), &s) == ESP_OK && s == ESP_OTA_IMG_PENDING_VERIFY) esp_ota_mark_app_valid_cancel_rollback();
}
}  // namespace OverAir
