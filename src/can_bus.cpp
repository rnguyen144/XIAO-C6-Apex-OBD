#include "can_bus.h"
#include "config.h"
#include "driver/twai.h"

namespace CanBus {

static bool     s_installed = false;
static uint32_t s_rate = 0;
static bool     s_listen = false;

static const uint32_t ALERTS = TWAI_ALERT_TX_SUCCESS | TWAI_ALERT_TX_FAILED |
                               TWAI_ALERT_BUS_ERROR | TWAI_ALERT_BUS_OFF |
                               TWAI_ALERT_ERR_PASS | TWAI_ALERT_RX_QUEUE_FULL;

static bool install(uint32_t rate, bool listen) {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX,
      listen ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL);
  g.rx_queue_len = 64;
  g.tx_queue_len = 4;
  g.alerts_enabled = ALERTS;

  static const twai_timing_config_t t125 = TWAI_TIMING_CONFIG_125KBITS();
  static const twai_timing_config_t t250 = TWAI_TIMING_CONFIG_250KBITS();
  static const twai_timing_config_t t500 = TWAI_TIMING_CONFIG_500KBITS();
  static const twai_timing_config_t t1m  = TWAI_TIMING_CONFIG_1MBITS();
  const twai_timing_config_t* t;
  switch (rate) {
    case 125000:  t = &t125; break;
    case 250000:  t = &t250; break;
    case 500000:  t = &t500; break;
    case 1000000: t = &t1m;  break;
    default: return false;
  }
  // Accept everything in hardware; the OBD layer filters by ID in software
  // (it has to see arbitrary IDs for ATCRA / ATMA anyway).
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g, t, &f) != ESP_OK) return false;
  if (twai_start() != ESP_OK) {
    twai_driver_uninstall();
    return false;
  }
  s_installed = true;
  s_rate = rate;
  s_listen = listen;
  return true;
}

void stop() {
  if (!s_installed) return;
  twai_status_info_t st;
  if (twai_get_status_info(&st) == ESP_OK && st.state == TWAI_STATE_RUNNING) twai_stop();
  twai_driver_uninstall();
  s_installed = false;
  s_rate = 0;
}

bool start(uint32_t rate, bool listen) {
  if (s_installed && s_rate == rate && s_listen == listen) return true;
  stop();
  return install(rate, listen);
}

bool running() { return s_installed; }
uint32_t bitrate() { return s_rate; }
bool listenOnly() { return s_listen; }

// Bus-off or stopped: reinstall cleanly at the same settings.
static void recoverIfNeeded() {
  twai_status_info_t st;
  if (twai_get_status_info(&st) != ESP_OK) return;
  if (st.state == TWAI_STATE_RUNNING) return;
  uint32_t r = s_rate;
  bool l = s_listen;
  stop();
  install(r, l);
}

bool send(const CanFrame& fr, uint32_t ackTimeoutMs) {
  if (!s_installed || s_listen) return false;
  recoverIfNeeded();
  if (!s_installed) return false;

  uint32_t alerts;
  twai_read_alerts(&alerts, 0);  // discard stale alerts

  twai_message_t m = {};
  m.extd = fr.ext;
  m.identifier = fr.id;
  m.data_length_code = fr.dlc > 8 ? 8 : fr.dlc;
  memcpy(m.data, fr.data, m.data_length_code);
  if (twai_transmit(&m, pdMS_TO_TICKS(10)) != ESP_OK) return false;

  uint32_t t0 = millis();
  while (millis() - t0 < ackTimeoutMs) {
    if (twai_read_alerts(&alerts, pdMS_TO_TICKS(1)) == ESP_OK) {
      if (alerts & TWAI_ALERT_TX_SUCCESS) {

        return true;
      }
      if (alerts & (TWAI_ALERT_TX_FAILED | TWAI_ALERT_BUS_OFF)) break;
    }
  }
  // Nobody ACKed: reset the controller to abort the pending retransmissions.
  uint32_t r = s_rate;
  stop();
  install(r, false);
  return false;
}

bool receive(CanFrame& f, uint32_t timeoutMs) {
  if (!s_installed) {
    delay(timeoutMs);
    return false;
  }
  twai_message_t m;
  if (twai_receive(&m, pdMS_TO_TICKS(timeoutMs)) != ESP_OK) return false;
  if (m.rtr) return false;

  f.id = m.identifier;
  f.ext = m.extd;
  f.dlc = m.data_length_code > 8 ? 8 : m.data_length_code;
  memcpy(f.data, m.data, f.dlc);
  return true;
}

void flushRx() {
  if (s_installed) twai_clear_receive_queue();
}

void listenProbe(uint32_t rate, uint32_t ms, uint32_t& frames, uint32_t& errors) {
  frames = 0;
  errors = 0;
  if (!start(rate, true)) return;
  twai_status_info_t st0;
  twai_get_status_info(&st0);
  uint32_t t0 = millis();
  CanFrame f;
  while (millis() - t0 < ms) {
    if (receive(f, 5)) frames++;
  }
  twai_status_info_t st1;
  twai_get_status_info(&st1);
  errors = st1.bus_error_count - st0.bus_error_count;
  stop();
}

void errorCounters(uint32_t& tec, uint32_t& rec) {
  tec = rec = 0;
  twai_status_info_t st;
  if (s_installed && twai_get_status_info(&st) == ESP_OK) {
    tec = st.tx_error_counter;
    rec = st.rx_error_counter;
  }
}

}  // namespace CanBus
