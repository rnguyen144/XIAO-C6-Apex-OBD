// =============================================================================
// Apex OBD: asks the car's computers for values and passes the answers to the Apex timer.
//
// It knows nothing about what the values mean. The app sends the list of questions ("P..."), the
// board keeps it and asks them by itself from the next power-up on. Lines out:
//   O,age_us,tx,request,answer,took     all hex; age = how long ago the answer began; empty = no answer; took: 0.1 ms, decimal
//   # car fw= state= bus= rate= cfg= err= ecu= id= ip=     once a second; ip: where the app can update it
// It only ever reads: any request that could change something in the car is refused.
// =============================================================================
#include <Arduino.h>
#include <Preferences.h>
#include "can_bus.h"
#include "config.h"
#include "isotp.h"
#include "link.h"
#include "over_air.h"
#include <WiFi.h>

struct Item {
  Addr tx, rx;               // tx.id 0 = the engine computer
  char txt[9];               // the address as the app wrote it
  uint8_t req[IsoTp::MAX_REQ], n;
  uint32_t ms;
  uint32_t due;
  uint8_t fails, noes;       // unanswered and refused in a row
  bool ok;                   // has been answered since the car was found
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

// Questions under way: one per computer, different computers at the same time.
struct Slot { IsoTp::Talk talk; Item it; int idx; uint32_t key; };      // idx -1: a single question from the app
static const int SLOTS = 5;
static Slot slots[SLOTS];
static void hangUp() { for (Slot& s : slots) s.talk.drop(); }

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
  const bool all = it.tx.ext ? it.tx.id == 0x18DB33F1 : it.tx.id == 0x7DF;        // asked of everyone: one frame at most
  if (h < 2 || h > (all ? 14u : 2u * IsoTp::MAX_REQ) || (h & 1)) return false;
  it.n = h / 2;
  for (size_t i = 0; i < it.n; i++) {
    if (!isxdigit((uint8_t)f[2][2 * i]) || !isxdigit((uint8_t)f[2][2 * i + 1])) return false;
    const char b[3] = {f[2][2 * i], f[2][2 * i + 1], 0};
    it.req[i] = strtoul(b, nullptr, 16);
  }
  if (!readsOnly(it.req[0])) return false;
  it.ms = k > 3 ? min(strtoul(f[3], nullptr, 10), 600000UL) : 0;
  it.due = millis();
  it.fails = it.noes = 0;
  it.ok = false;
  return true;
}
static void loadList(const char* text) {
  static char b[1500];
  strlcpy(b, text, sizeof(b));
  cfgSum = fnv(text);
  nItems = 0;
  for (Slot& s : slots) if (s.talk.busy() && s.idx >= 0) s.idx = MAX_ITEMS;        // its answer is still passed on
  for (char *save, *p = strtok_r(b, ";", &save); p && nItems < MAX_ITEMS; p = strtok_r(nullptr, ";", &save)) {
    Item it;
    if (parseItem(p, it)) items[nItems++] = it;
  }
}

// ---------------------------------------------------------------- lines
static void statusLine() {
  static char l[260];
  const uint32_t now = millis(), dt = max(1UL, (unsigned long)(now - statMs));
  const char* s = state == LIVE ? "ok" : state == SEARCH ? "search" : "wait";
  int n = snprintf(l, sizeof(l), "# car fw=" OBD_FW " state=%s bus=%lu/%d rate=%lu items=%d cfg=%08lx err=%lu ecu=%lX long=%d id=%s ip=%s\n", s, (unsigned long)(rate / 1000), state == LIVE && ecuTx.ext ? 29 : 11,
                   (unsigned long)((answers * 1000 + dt / 2) / dt), nItems, (unsigned long)cfgSum, (unsigned long)errors, (unsigned long)(state == LIVE ? ecuRx.id : 0), (int)IsoTp::MAX_REQ, OverAir::id(), Link::wifi() ? WiFi.localIP().toString().c_str() : "0");
  Link::send(l, n);
  statMs = now;
  answers = errors = 0;
}
static void answerLine(const Item& it, const uint8_t* b, int n, uint32_t at, uint32_t tookUs) {
  static char l[1200];
  int k = snprintf(l, sizeof(l), "O,%lu,%s,", (unsigned long)(n > 0 ? micros() - at : 0), it.txt);
  for (int i = 0; i < it.n; i++) k += snprintf(l + k, sizeof(l) - k, "%02X", it.req[i]);
  l[k++] = ',';
  for (int i = 0; i < n && k < (int)sizeof(l) - 16; i++) { l[k++] = "0123456789ABCDEF"[b[i] >> 4]; l[k++] = "0123456789ABCDEF"[b[i] & 15]; }
  k += snprintf(l + k, sizeof(l) - k, ",%lu\n", (unsigned long)(tookUs / 100));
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

// A list with nothing but questions in BMW's way: find the car with those. At least one BMW (a 2016 328i GT) stopped
// answering them after a standard question, until the ignition had been off.
static bool makersOnly() {
  for (int i = 0; i < nItems; i++) if (items[i].tx.ea < 0) return false;
  return nItems > 0;
}
static bool findByList() {
  uint8_t b[IsoTp::MAX_ANS];
  uint32_t at;
  int asked[3], k = 0;
  for (int i = 0; i < nItems && k < 3; i++) {
    bool again = false;
    for (int j = 0; j < k; j++) again |= items[asked[j]].rx.id == items[i].rx.id;
    if (again) continue;
    asked[k++] = i;
    if (IsoTp::ask(items[i].tx, items[i].rx, items[i].req, items[i].n, b, sizeof(b), at) <= 0) continue;
    ecuTx = Addr(); ecuRx = Addr();
    ecuTx.id = 0x7E0; ecuRx.id = 0x7E8;
    return true;
  }
  return false;
}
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
    // the standard question only when BMW's own brought nothing for some seconds
    const bool own = makersOnly();
    if (own ? findByList() || (searches == 3 && findEngine()) : findEngine()) {
      state = LIVE;
      okMs = millis();
      for (int i = 0; i < nItems; i++) { items[i].due = millis(); items[i].fails = items[i].noes = 0; items[i].ok = false; }
      statusLine();
    } else if (++searches >= 4) { CanBus::stop(); state = WAIT; }
  }
}

// ---------------------------------------------------------------- asking
// Who answers: questions to the same computer must wait for each other. Only BMW's computers, each behind its own address
// byte, are asked side by side; everything else goes one after the other, as older cars expect it.
static uint32_t keyOf(const Item& it) { return it.tx.id && it.tx.ea >= 0 ? it.rx.id : 1; }
static bool taken(uint32_t key) { for (const Slot& s : slots) if (s.talk.busy() && s.key == key) return true; return false; }

// A question is over: pass the answer on, and decide when it is asked again.
static void finish(Slot& s) {
  const int n = s.talk.result();
  const uint8_t* b = s.talk.data();
  const uint32_t at = s.talk.at(), took = s.talk.tookUs(), now = millis();
  const bool single = s.idx < 0, no = n > 0 && b[0] == 0x7F;
  Item& it = !single && s.idx < nItems ? items[s.idx] : s.it;          // s.it: the list was changed meanwhile
  if (n > 0) okMs = now;                                 // a refusal is an answer too: the car is awake
  if (n > 0 && !no) {
    answers++;
    it.fails = it.noes = 0;
    it.ok = true;
    answerLine(s.it, b, n, at, took);
    return;
  }
  errors++;
  if (single) { answerLine(s.it, b, max(n, 0), at, took); return; }
  if (no && !(n >= 3 && (b[2] == 0x21 || b[2] == 0x22))) {             // refused, and not just "busy"
    // one that has worked gets a second try: this may be the late answer to another question
    if (it.ok && !it.noes++) return;
    answerLine(s.it, b, n, at, took);
    it.due = now + 20000;
    return;
  }
  // Silent several times: say so and ask only now and then. One that has worked comes back soon: cars have short breaks.
  if (it.fails < 255) it.fails++;
  if (it.fails < 3) return;
  const bool soon = it.ok && it.fails < 15;
  if (it.fails == 3 || soon) answerLine(s.it, b, max(n, 0), at, took);
  it.due = now + (soon ? 1000 : 20000);
}
static bool begin(const Item& it, int idx) {
  for (Slot& s : slots) {
    if (s.talk.busy()) continue;
    s.it = it; s.idx = idx; s.key = keyOf(it);
    const Addr tx = it.tx.id ? it.tx : ecuTx, rx = it.tx.id ? it.rx : ecuRx;
    s.talk.start(tx, rx, it.req, it.n);
    if (!s.talk.busy()) finish(s);                       // could not even be sent
    return true;
  }
  return false;
}
// Ask every computer that is free its most overdue question.
static void askNext() {
  for (int i = 0; i < nAsks;) {
    if (taken(keyOf(asks[i]))) { i++; continue; }
    const Item q = asks[i];
    memmove(asks + i, asks + i + 1, sizeof(Item) * (--nAsks - i));
    if (!begin(q, -1)) return;
  }
  for (int k = 0; k < SLOTS; k++) {
    const uint32_t now = millis();
    int next = -1;
    for (int i = 0; i < nItems; i++)
      if ((int32_t)(now - items[i].due) >= 0 && (next < 0 || (int32_t)(items[i].due - items[next].due) < 0) && !taken(keyOf(items[i]))) next = i;
    if (next < 0) return;
    items[next].due = now + items[next].ms;
    if (!begin(items[next], next)) return;
  }
}
static void listen() {
  CanFrame f;
  bool any = false;
  for (const Slot& s : slots) any |= s.talk.busy();
  if (!any) { delay(1); return; }
  // wait for the first frame, then take what else is there
  for (uint32_t w = 1; CanBus::receive(f, w); w = 0)
    for (Slot& s : slots) {
      if (!s.talk.busy() || !s.talk.feed(f)) continue;
      if (!s.talk.busy()) finish(s);
      break;
    }
  for (Slot& s : slots) {
    if (!s.talk.busy()) continue;
    s.talk.step();
    if (!s.talk.busy()) finish(s);
  }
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
  // the car is left alone while an update comes in
  OverAir::begin("Apex OBD", OBD_FW, "# car fw=obd-", [] { hangUp(); CanBus::stop(); state = WAIT; });
  statMs = upMs = millis();
}

void loop() {
  const uint32_t now = millis();
  Link::poll(onLine);
  OverAir::poll();
  static uint32_t alone = 0;
  if (!Link::wifi()) alone = now; else if (now - alone > 5000) OverAir::working();
  if (Link::up()) upMs = now;
  // Lit: values are coming in. Fast blinking: linked, no car yet. A short blip: not linked.
  digitalWrite(PIN_LED, (state == LIVE && Link::wifi() ? true : Link::wifi() ? (now / 200) % 2 : now % 2000 < 60) ? LOW : HIGH);
  if (now - statMs >= 1000) statusLine();
  // Nobody listens for a minute: leave the car alone, so that its computers can go to sleep.
  if (now - upMs > 60000) {
    if (state != WAIT) { hangUp(); CanBus::stop(); state = WAIT; }
    delay(20);
    return;
  }
  if (state != LIVE) { lookForCar(); delay(1); return; }

  askNext();
  listen();
  if (millis() - okMs > 5000) {                          // ignition off, or unplugged
    hangUp();
    CanBus::stop();
    state = WAIT;
    statusLine();
  }
}
