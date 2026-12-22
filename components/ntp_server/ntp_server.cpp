#include "ntp_server.h"

#ifdef USE_ESP32

#include <cinttypes>
#include <cstring>

#include "esp_timer.h"
#include "esphome/components/network/util.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome::ntp_server {

ESPHOME_LOG_TAG(TAG, "ntp_server");

static constexpr size_t NTP_PACKET_LEN = 48;
static constexpr size_t NTP_TRANSMIT_OFFSET = 40;
static constexpr uint64_t NTP_UNIX_EPOCH_DELTA = 2208988800ULL;  // seconds from 1900-01-01 to 1970-01-01

static constexpr int64_t NMEA_MIN_AGE_US = 20 * 1000;      // sentence cannot be older than its PPS edge by less
static constexpr int64_t NMEA_MAX_AGE_US = 950 * 1000;     // ... or by more (else it may belong to another edge)
static constexpr int64_t PPS_MIN_INTERVAL_US = 500 * 1000;  // ISR ignores edges closer than this (glitches)
static constexpr int64_t PPS_TIMEOUT_US = 2 * 1000 * 1000;  // no edge for this long: not locked
static constexpr int64_t GPS_VALID_US = 3 * 1000 * 1000;    // no NMEA fix/time for this long: not locked
static constexpr int64_t MAX_STEP_US = 100 * 1000;          // PPS-derived offset may not jump more than this
static constexpr uint32_t BIND_RETRY_MS = 5000;
static constexpr uint32_t PUBLISH_INTERVAL_MS = 1000;

// BEGIN pure helpers (also compiled by a host-side test)

/// Days since 1970-01-01 of a proleptic Gregorian date (Howard Hinnant's days_from_civil).
static int64_t days_from_civil(int64_t y, unsigned m, unsigned d) {
  y -= m <= 2;
  const int64_t era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = static_cast<unsigned>(y - era * 400);                          // [0, 399]
  const unsigned doy = (153 * (m > 2 ? m - 3 : m + 9) + 2) / 5 + d - 1;               // [0, 365]
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;                         // [0, 146096]
  return era * 146097 + static_cast<int64_t>(doe) - 719468;
}

static int64_t utc_to_unix(int year, int month, int day, int hour, int minute, int second) {
  return days_from_civil(year, static_cast<unsigned>(month), static_cast<unsigned>(day)) * 86400 + hour * 3600 +
         minute * 60 + second;
}

static void put_be32(uint8_t *dst, uint32_t v) {
  dst[0] = static_cast<uint8_t>(v >> 24);
  dst[1] = static_cast<uint8_t>(v >> 16);
  dst[2] = static_cast<uint8_t>(v >> 8);
  dst[3] = static_cast<uint8_t>(v);
}

/// Write UTC microseconds since the Unix epoch as an 8 byte NTP timestamp (32.32 fixed point, big endian).
static void put_ntp_timestamp(uint8_t *dst, int64_t utc_us) {
  if (utc_us < 0)
    utc_us = 0;
  const uint64_t sec = static_cast<uint64_t>(utc_us) / 1000000ULL;
  const uint64_t us = static_cast<uint64_t>(utc_us) % 1000000ULL;
  put_be32(dst, static_cast<uint32_t>(sec + NTP_UNIX_EPOCH_DELTA));  // wraps in 2036, as NTP era 0 does
  put_be32(dst + 4, static_cast<uint32_t>((us << 32) / 1000000ULL));
}

// END pure helpers

// ---- PPS interrupt ----

void IRAM_ATTR NTPServer::pps_isr_(NTPServer *self) {
  const int64_t t = esp_timer_get_time();  // IRAM resident (esp_timer_impl_get_time), ISR safe
  portENTER_CRITICAL_ISR(&self->pps_mux_);
  if (self->pps_count_ == 0 || t - self->pps_t_us_ >= PPS_MIN_INTERVAL_US) {
    self->pps_t_us_ = t;
    self->pps_count_++;
  }
  portEXIT_CRITICAL_ISR(&self->pps_mux_);
}

// ---- setup / loop ----

void NTPServer::setup() {
  this->pps_pin_->setup();
  this->pps_pin_->attach_interrupt(&NTPServer::pps_isr_, this, gpio::INTERRUPT_RISING_EDGE);
}

void NTPServer::dump_config() {
  ESP_LOGCONFIG(TAG, "NTP server (GPS PPS, stratum 1):");
  LOG_PIN("  PPS pin: ", this->pps_pin_);
  ESP_LOGCONFIG(TAG,
                "  Port: %u\n"
                "  RX delay: %" PRId32 " us\n"
                "  TX delay: %" PRId32 " us\n"
                "  Respond when unsynced: %s\n"
                "  Minimum lock time: %" PRId32 " s\n"
                "  Holdover: %" PRId32 " s",
                this->port_, this->rx_delay_us_, this->tx_delay_us_, YESNO(this->respond_when_unsynced_),
                static_cast<int32_t>(this->min_lock_us_ / 1000000), static_cast<int32_t>(this->holdover_us_ / 1000000));
  LOG_BINARY_SENSOR("  ", "Synced", this->synced_binary_sensor_);
  LOG_SENSOR("  ", "Requests", this->requests_sensor_);
}

NTPServer::ClockState NTPServer::read_clock_() {
  portENTER_CRITICAL(&this->clock_mux_);
  const ClockState c = this->clock_;
  portEXIT_CRITICAL(&this->clock_mux_);
  return c;
}

void NTPServer::publish_clock_(bool update_lock, int64_t now) {
  portENTER_CRITICAL(&this->clock_mux_);
  this->clock_.offset_us = this->offset_us_;
  this->clock_.ref_sec = static_cast<uint32_t>(this->unix_second_);
  this->clock_.have = true;
  if (update_lock)
    this->clock_.last_lock_us = now;
  portEXIT_CRITICAL(&this->clock_mux_);
}

/// Consume PPS edges seen by the ISR: each one advances the known UTC second by one.
void NTPServer::process_pps_() {
  int64_t t;
  uint32_t count;
  portENTER_CRITICAL(&this->pps_mux_);
  t = this->pps_t_us_;
  count = this->pps_count_;
  portEXIT_CRITICAL(&this->pps_mux_);

  const uint32_t delta = count - this->last_count_;
  if (delta == 0)
    return;
  this->last_count_ = count;
  this->last_pps_us_ = t;
  if (!this->have_second_)
    return;

  const int64_t sec = this->unix_second_ + delta;
  const int64_t offset = sec * 1000000LL - t;
  int64_t step = offset - this->offset_us_;
  if (step < 0)
    step = -step;
  if (step > MAX_STEP_US) {
    // Missed or spurious edge (or PPS back after a long gap): do not trust counting until NMEA pairs again.
    ESP_LOGW(TAG, "PPS second count inconsistent (step %" PRId64 " us), waiting for NMEA time", step);
    this->have_second_ = false;
    return;
  }
  this->unix_second_ = sec;
  this->offset_us_ = offset;
  this->publish_clock_(false, 0);
}

void NTPServer::on_update(const gps::GPSData &d) {
  const int64_t now = esp_timer_get_time();
  if (!d.is_updated(gps::GPS_FIELD_TIME))
    return;  // no fix: the parser leaves the time alone
  this->last_gps_valid_us_ = now;
  if (!d.is_updated(gps::GPS_FIELD_DATE))
    return;  // GGA carries no date; pair only with RMC where time and date are from one sentence
  if (d.year < 2024 || d.year > 2099 || d.month < 1 || d.month > 12 || d.day < 1 || d.day > 31)
    return;

  this->process_pps_();  // make last_pps_us_ the newest edge
  if (this->last_count_ == 0)
    return;
  const int64_t age = now - this->last_pps_us_;
  if (age < NMEA_MIN_AGE_US || age > NMEA_MAX_AGE_US) {
    ESP_LOGV(TAG, "NMEA time %" PRId64 " us after PPS, outside pairing window", age);
    return;
  }

  const int64_t sec = utc_to_unix(d.year, d.month, d.day, d.hour, d.minute, d.second);
  if (this->have_second_ && sec != this->unix_second_) {
    ESP_LOGW(TAG, "PPS counting says %" PRId64 " but NMEA says %" PRId64 ", trusting NMEA", this->unix_second_, sec);
  }
  this->unix_second_ = sec;
  this->offset_us_ = sec * 1000000LL - this->last_pps_us_;
  this->have_second_ = true;
  this->publish_clock_(false, 0);
}

void NTPServer::loop() {
  const int64_t now = esp_timer_get_time();
  this->process_pps_();

  if (this->pcb_ == nullptr && network::is_connected()) {
    const uint32_t ms = millis();
    if (this->last_bind_try_ms_ == 0 || ms - this->last_bind_try_ms_ >= BIND_RETRY_MS) {
      this->last_bind_try_ms_ = ms != 0 ? ms : 1;
      this->start_server_();
    }
  }

  const bool gps_ok = this->last_gps_valid_us_ != 0 && now - this->last_gps_valid_us_ <= GPS_VALID_US;
  const bool pps_ok = this->last_count_ != 0 && now - this->last_pps_us_ <= PPS_TIMEOUT_US;
  const bool locked = this->have_second_ && pps_ok && gps_ok;
  if (!locked) {
    this->lock_since_us_ = 0;
  } else if (this->lock_since_us_ == 0) {
    this->lock_since_us_ = now;
  }
  // min_lock_time gates entering the synced state; a dropout shorter than the holdover resumes at once.
  if (locked && (this->serving_ || now - this->lock_since_us_ >= this->min_lock_us_))
    this->publish_clock_(true, now);
  if (locked != this->locked_) {
    this->locked_ = locked;
    ESP_LOGD(TAG, "PPS/GPS lock %s", locked ? "acquired" : "lost (holdover)");
  }

  const ClockState c = this->read_clock_();
  const bool serving = c.have && c.last_lock_us != 0 && now - c.last_lock_us <= this->holdover_us_;
  if (serving != this->serving_) {
    if (serving) {
      ESP_LOGI(TAG, "Synchronized to GPS PPS, serving stratum 1");
    } else {
      ESP_LOGI(TAG, "Lost synchronization, serving stratum 16");
    }
    this->serving_ = serving;
  }
  if (!this->serving_known_ || serving != this->synced_published_) {
    if (this->synced_binary_sensor_ != nullptr)
      this->synced_binary_sensor_->publish_state(serving);
    this->synced_published_ = serving;
    this->serving_known_ = true;
  }

  if (this->requests_sensor_ != nullptr) {
    const uint32_t ms = millis();
    const uint32_t n = this->requests_count_.load(std::memory_order_relaxed);
    if (!this->requests_published_ || (n != this->last_requests_pub_ && ms - this->last_requests_ms_ >= PUBLISH_INTERVAL_MS)) {
      this->requests_sensor_->publish_state(n);
      this->last_requests_pub_ = n;
      this->last_requests_ms_ = ms;
      this->requests_published_ = true;
    }
  }
}

// ---- UDP server (lwIP raw API) ----

void NTPServer::start_server_() {
  LwIPLock lock;  // takes the lwIP core lock (CONFIG_LWIP_TCPIP_CORE_LOCKING is required, see header)
#if LWIP_IPV6
  struct udp_pcb *pcb = udp_new_ip_type(IPADDR_TYPE_V4);
#else
  struct udp_pcb *pcb = udp_new();
#endif
  if (pcb == nullptr) {
    ESP_LOGW(TAG, "udp_new failed, will retry");
    return;
  }
  ip_addr_t any;
  ip_addr_set_any(false, &any);
  const err_t err = udp_bind(pcb, &any, this->port_);
  if (err != ERR_OK) {
    ESP_LOGW(TAG, "udp_bind to port %u failed (err %d), will retry", this->port_, static_cast<int>(err));
    udp_remove(pcb);
    return;
  }
  udp_recv(pcb, &NTPServer::recv_cb_, this);
  this->pcb_ = pcb;
  ESP_LOGI(TAG, "Listening on UDP port %u", this->port_);
}

void NTPServer::stop_server_() {
  LwIPLock lock;
  if (this->pcb_ != nullptr) {
    udp_recv(this->pcb_, nullptr, nullptr);
    udp_remove(this->pcb_);
    this->pcb_ = nullptr;
  }
}

// Runs in the tcpip thread. No logging, no heap use of our own.
void NTPServer::recv_cb_(void *arg, struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *addr, uint16_t port) {
  const int64_t t_rx = esp_timer_get_time();
  if (p == nullptr)
    return;
  static_cast<NTPServer *>(arg)->handle_request_(pcb, p, addr, port, t_rx);
  pbuf_free(p);
}

void NTPServer::handle_request_(struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *addr, uint16_t port,
                                int64_t t_rx) {
  if (p->tot_len < NTP_PACKET_LEN)
    return;
  uint8_t req[NTP_PACKET_LEN];
  if (pbuf_copy_partial(p, req, NTP_PACKET_LEN, 0) != NTP_PACKET_LEN)
    return;
  if ((req[0] & 0x07) != 3)  // only mode 3 (client)
    return;
  const uint8_t vn = (req[0] >> 3) & 0x07;

  // One snapshot of the clock for both timestamps.
  const ClockState c = this->read_clock_();
  const bool serving = c.have && c.last_lock_us != 0 && t_rx - c.last_lock_us <= this->holdover_us_;
  if (!serving && !this->respond_when_unsynced_)
    return;

  uint8_t resp[NTP_PACKET_LEN];
  memset(resp, 0, sizeof(resp));
  resp[0] = static_cast<uint8_t>(((serving ? 0 : 3) << 6) | ((vn == 3 ? 3 : 4) << 3) | 4);  // LI, VN, mode 4 (server)
  resp[1] = serving ? 1 : 16;                                                                // stratum
  resp[2] = req[2];                                                                          // poll (echo)
  resp[3] = static_cast<uint8_t>(-20);                                                       // precision 2^-20 s
  if (serving) {
    put_be32(resp + 8, 66);  // root dispersion 66/65536 s ~= 1 ms (NTP short format)
    resp[12] = 'P';
    resp[13] = 'P';
    resp[14] = 'S';
    put_ntp_timestamp(resp + 16, static_cast<int64_t>(c.ref_sec) * 1000000LL);  // reference timestamp
  }
  memcpy(resp + 24, req + NTP_TRANSMIT_OFFSET, 8);  // origin = client's transmit timestamp, verbatim
  put_ntp_timestamp(resp + 32, t_rx + c.offset_us + this->rx_delay_us_);

  struct pbuf *out = pbuf_alloc(PBUF_TRANSPORT, NTP_PACKET_LEN, PBUF_RAM);
  if (out == nullptr)
    return;
  memcpy(out->payload, resp, NTP_PACKET_LEN);
  // Transmit timestamp last, as close to the send as possible.
  const int64_t t_tx = esp_timer_get_time();
  put_ntp_timestamp(static_cast<uint8_t *>(out->payload) + NTP_TRANSMIT_OFFSET, t_tx + c.offset_us + this->tx_delay_us_);
  if (udp_sendto(pcb, out, addr, port) == ERR_OK)
    this->requests_count_.fetch_add(1, std::memory_order_relaxed);
  pbuf_free(out);
}

}  // namespace esphome::ntp_server

#endif  // USE_ESP32
