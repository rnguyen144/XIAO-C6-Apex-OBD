// =============================================================================
// Apex OBD: asks the car's computers for values and passes the answers to the Apex timer.
//
// It knows nothing about what the values mean. The app sends the list of questions ("P..."), the
// board keeps it and asks them by itself from the next power-up on. Lines out:
//   O,age_us,tx,request,answer          all hex; age = how long ago the answer began; empty = no answer
//   # car fw= state= bus= rate= cfg= err= ecu=     once a second
// It only ever reads: any request that could change something in the car is refused.
// =============================================================================
#include <Arduino.h>
#include <Preferences.h>
#include "can_bus.h"
#include "config.h"
#include "isotp.h"
#include "link.h"

struct Item {
  Addr tx, rx;               // tx.id 0 = the engine computer
  char txt[9];               // the address as the app wrote it
  uint8_t req[7], n;
  uint32_t ms;
  uint32_t due;
  uint8_t fails;
};
static const int MAX_ITEMS = 80;
static const char DEFAULT_LIST[] = "0,0,010C0D11,0;0,0,01050F,2000";      // until the app sends its own

static Preferences prefs;
static Item items[MAX_ITEMS];
static int nItems = 0;
static uint32_t cfgSum = 0;
static Item asks[8];         // single questions from the app
static int nAsks = 0;

enum State { WAIT, SEARCH, LIVE };
static State state = WAIT;
static Addr ecuTx, ecuRx;    // the engine computer
static uint32_t rate = 0;    // bus speed
static uint32_t answers = 0, errors = 0, statMs = 0, okMs = 0, waitMs = 0, upMs = 0;
static uint8_t silent = 0, searches = 0;

// ---------------------------------------------------------------- the list
static uint32_t fnv(const char* s) { uint32_t h = 0x811C9DC5; while (*s) h = (h ^ (uint8_t)*s++) * 0x01000193; return h; }

static bool readsOnly(uint8_t sid) {
  // 01 02 current and stored values, 03 07 0A fault codes, 09 vehicle data, 1A 21 22 read by number.
  // Not here on purpose: 04 (clears codes), 10 (sessions), 11 (reset), 2E 2F 30 31 3B (writes and tests), 27 (unlock).
  return sid == 0x01 || sid == 0x02 || sid == 0x03 || sid == 0x07 || sid == 0x09 || sid == 0x0A || sid == 0x1A || sid == 0x21 || sid == 0x22;
}
// 3 digits: 11-bit address, 8: 29-bit, 5: 11-bit and the byte that starts every frame (BMW: 6F112 asks computer 12, 612F1 is its answer)
static bool address(const char* s, Addr& a) {
  const size_t n = strlen(s);
  if (n != 3 && n != 5 && n != 8 && strcmp(s, "0")) return false;
  for (size_t i = 0; i < n; i++) if (!isxdigit((uint8_t)s[i])) return false;
  a.id = strtoul(s, nullptr, 16);
  a.ext = n == 8;
  a.ea = -1;
  if (n == 5) { a.ea = a.id & 0xFF; a.id >>= 8; }
  return a.id < (n != 8 ? 0x800u : 0x20000000u);
}
// "tx,rx,request,ms", changed while it is read
static bool parseItem(char* s, Item& it) {
  char* f[4] = {s, nullptr, nullptr, nullptr};
  int k = 1;
  for (char* p = s; *p && k < 4; p++) if (*p == ',') { *p = 0; f[k++] = p + 1; }
  if (k < 3 || !address(f[0], it.tx) || !address(f[1], it.rx)) return false;
  if (it.tx.id && (!it.rx.id || it.tx.ext != it.rx.ext || (it.tx.ea < 0) != (it.rx.ea < 0))) return false;
  strlcpy(it.txt, f[0], sizeof(it.txt));
  const size_t h = strlen(f[2]);
  if (h < 2 || h > (it.tx.ea < 0 ? 14u : 12u) || (h & 1)) return false;
  it.n = h / 2;
  for (size_t i = 0; i < it.n; i++) {
    if (!isxdigit((uint8_t)f[2][2 * i]) || !isxdigit((uint8_t)f[2][2 * i + 1])) return false;
    const char b[3] = {f[2][2 * i], f[2][2 * i + 1], 0};
    it.req[i] = strtoul(b, nullptr, 16);
  }
  if (!readsOnly(it.req[0])) return false;
  it.ms = k > 3 ? min(strtoul(f[3], nullptr, 10), 600000UL) : 0;
  it.due = millis();
  it.fails = 0;
  return true;
}
static void loadList(const char* text) {
  static char b[1500];
  strlcpy(b, text, sizeof(b));
  cfgSum = fnv(text);
  nItems = 0;
  for (char *save, *p = strtok_r(b, ";", &save); p && nItems < MAX_ITEMS; p = strtok_r(nullptr, ";", &save)) {
    Item it;
    if (parseItem(p, it)) items[nItems++] = it;
  }
}

// ---------------------------------------------------------------- lines
static void statusLine() {
  static char l[200];
  const uint32_t now = millis(), dt = max(1UL, (unsigned long)(now - statMs));
  const char* s = state == LIVE ? "ok" : state == SEARCH ? "search" : "wait";
  int n = snprintf(l, sizeof(l), "# car fw=" OBD_FW " state=%s bus=%lu/%d rate=%lu items=%d cfg=%08lx err=%lu ecu=%lX\n", s, (unsigned long)(rate / 1000), state == LIVE && ecuTx.ext ? 29 : 11,
                   (unsigned long)((answers * 1000 + dt / 2) / dt), nItems, (unsigned long)cfgSum, (unsigned long)errors, (unsigned long)(state == LIVE ? ecuRx.id : 0));
  Link::send(l, n);
  statMs = now;
  answers = errors = 0;
}
static void answerLine(const Item& it, const uint8_t* b, int n, uint32_t at) {
  static char l[1200];
  int k = snprintf(l, sizeof(l), "O,%lu,%s,", (unsigned long)(n > 0 ? micros() - at : 0), it.txt);
  for (int i = 0; i < it.n; i++) k += snprintf(l + k, sizeof(l) - k, "%02X", it.req[i]);
  l[k++] = ',';
  for (int i = 0; i < n && k < (int)sizeof(l) - 4; i++) { l[k++] = "0123456789ABCDEF"[b[i] >> 4]; l[k++] = "0123456789ABCDEF"[b[i] & 15]; }
  l[k++] = '\n';
  Link::send(l, k);
}

static void onLine(char* s) {
  s[strcspn(s, "\r\n")] = 0;
  if (*s == 'X') s++;                                    // as the app writes it to the GPS board
  if (*s == 'P') {                                       // P<checksum>;item;item...
    char* list = strchr(s, ';');
    if (!list) return;
    *list++ = 0;
    if (strtoul(s + 1, nullptr, 16) != fnv(list) || strlen(list) > 1400) { Link::send("# car list damaged, not used\n", 29); return; }
    if (fnv(list) != cfgSum) { loadList(list); prefs.putString("list", list); }
    statusLine();
  } else if (*s == 'Q' && nAsks < 8) {
    Item it;
    if (parseItem(s + 1, it)) asks[nAsks++] = it;
    else Link::send("# car request refused\n", 22);
  } else if (*s == 'h') statusLine();
}

// ---------------------------------------------------------------- finding the car
static const uint8_t REQ_0100[2] = {0x01, 0x00};

static bool findEngine() {
  uint8_t b[64];
  uint32_t at;
  Addr all, any, who;
  all.id = 0x7DF;
  for (int k = 0; k < 2; k++) {
    if (k) { all.id = 0x18DB33F1; all.ext = true; }
    any.ext = all.ext;
    const int n = IsoTp::ask(all, any, REQ_0100, 2, b, sizeof(b), at, &who, 200);
    if (n < 4 || b[0] != 0x41) continue;
    // several may answer; the engine computer is the first address when it is there
    Addr e = who;
    e.id = who.ext ? 0x18DAF110 : 0x7E8;
    Addr t;
    t.ext = e.ext; t.id = e.ext ? 0x18DA10F1 : 0x7E0;
    if (who.id != e.id && IsoTp::ask(t, e, REQ_0100, 2, b, sizeof(b), at) < 4) {
      e = who;
      t.id = who.ext ? 0x18DA00F1 | ((who.id & 0xFF) << 8) : who.id - 8;
    }
    ecuTx = t; ecuRx = e;
    return true;
  }
  return false;
}

static void lookForCar() {
  if (state == WAIT) {
    if (millis() - waitMs < 400) return;
    // Listen without a sound first: a wrong speed on a live bus would disturb the car.
    uint32_t frames, errs, bad = 0;
    rate = 0;
    for (uint32_t r : {500000UL, 250000UL}) {
      CanBus::listenProbe(r, 220, frames, errs);
      if (frames >= 2) { rate = r; break; }
      bad += errs + frames;
    }
    waitMs = millis();
    // Many newer cars keep the diagnostic port quiet until asked: with no sign of life at all, try a question.
    if (!rate) { if (!bad && ++silent >= 5) { silent = 0; rate = 500000; } else return; }
    CanBus::start(rate);
    state = SEARCH;
    searches = 0;
  }
  if (state == SEARCH) {
    if (searches && millis() - waitMs < 1500) return;
    waitMs = millis();
    if (findEngine()) {
      state = LIVE;
      okMs = millis();
      for (int i = 0; i < nItems; i++) { items[i].due = millis(); items[i].fails = 0; }
      statusLine();
    } else if (++searches >= 4) { CanBus::stop(); state = WAIT; }
  }
}

// ---------------------------------------------------------------- asking
static int runItem(Item& it, bool single) {
  static uint8_t b[512];
  uint32_t at = 0;
  const Addr tx = it.tx.id ? it.tx : ecuTx, rx = it.tx.id ? it.rx : ecuRx;
  const int n = IsoTp::ask(tx, rx, it.req, it.n, b, sizeof(b), at);
  const uint32_t now = millis();
  if (n > 0 && b[0] != 0x7F) {
    answers++;
    okMs = now;
    it.fails = 0;
    answerLine(it, b, n, at);
    return n;
  }
  errors++;
  if (n > 0) okMs = now;                                 // a refusal is an answer: the car is awake
  if (single) { answerLine(it, b, max(n, 0), at); return n; }
  // Refused, or silent several times: say so, and ask only now and then.
  const bool busy = n >= 3 && (b[2] == 0x21 || b[2] == 0x22);
  if (it.fails < 255) it.fails++;
  if ((n > 0 && !busy) || it.fails == 3) answerLine(it, b, max(n, 0), at);
  if ((n > 0 && !busy) || it.fails >= 3) it.due = now + 20000;
  return n;
}

void setup() {
  Serial.setTxBufferSize(4096);
  Serial.setRxBufferSize(2048);
  Serial.begin(115200);
  Serial.setTxTimeoutMs(1);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);
  prefs.begin("apexobd", false);
  loadList(prefs.getString("list", DEFAULT_LIST).c_str());
  Link::begin();
  statMs = upMs = millis();
}

void loop() {
  const uint32_t now = millis();
  Link::poll(onLine);
  if (Link::up()) upMs = now;
  // Lit: values are coming in. Fast blinking: linked, no car yet. A short blip: not linked.
  digitalWrite(PIN_LED, (state == LIVE && Link::wifi() ? true : Link::wifi() ? (now / 200) % 2 : now % 2000 < 60) ? LOW : HIGH);
  if (now - statMs >= 1000) statusLine();
  // Nobody listens for a minute: leave the car alone, so that its computers can go to sleep.
  if (now - upMs > 60000) {
    if (state != WAIT) { CanBus::stop(); state = WAIT; }
    delay(20);
    return;
  }
  if (state != LIVE) { lookForCar(); delay(1); return; }

  if (nAsks) {
    Item q = asks[0];
    memmove(asks, asks + 1, sizeof(Item) * --nAsks);
    runItem(q, true);
  }
  Item* next = nullptr;
  for (int i = 0; i < nItems; i++)
    if ((int32_t)(now - items[i].due) >= 0 && (!next || (int32_t)(items[i].due - next->due) < 0)) next = &items[i];
  if (next) {
    next->due = now + next->ms;
    runItem(*next, false);
  } else delay(1);
  if (millis() - okMs > 5000) {                          // ignition off, or unplugged
    CanBus::stop();
    state = WAIT;
    statusLine();
  }
}
