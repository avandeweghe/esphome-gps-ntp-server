#pragma once

#include "esphome/core/defines.h"

#ifdef USE_ESP32

#include <sdkconfig.h>
#ifndef CONFIG_LWIP_TCPIP_CORE_LOCKING
#error "ntp_server needs CONFIG_LWIP_TCPIP_CORE_LOCKING (esp32 framework advanced: enable_lwip_tcpip_core_locking)"
#endif

#include <atomic>
#include <cstdint>

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/gps/gps.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/core/component.h"
#include "esphome/core/gpio.h"

#include "freertos/FreeRTOS.h"
#include "lwip/ip_addr.h"
#include "lwip/pbuf.h"
#include "lwip/udp.h"

namespace esphome::ntp_server {

/// Stratum-1 NTP server: a GPS PPS edge (esp_timer timestamp taken in an ISR) labelled with the UTC second from
/// the NMEA time gives esp_timer -> UTC. Requests are answered from the lwIP raw UDP callback.
class NTPServer final : public Component, public gps::GPSListener {
  SUB_BINARY_SENSOR(synced)
  SUB_SENSOR(requests)

 public:
  void set_pps_pin(InternalGPIOPin *pin) { this->pps_pin_ = pin; }
  void set_port(uint16_t port) { this->port_ = port; }
  void set_rx_delay_us(int32_t us) { this->rx_delay_us_ = us; }
  void set_tx_delay_us(int32_t us) { this->tx_delay_us_ = us; }
  void set_respond_when_unsynced(bool respond) { this->respond_when_unsynced_ = respond; }
  void set_min_lock_time_us(int64_t us) { this->min_lock_us_ = us; }
  void set_holdover_us(int64_t us) { this->holdover_us_ = us; }

  ~NTPServer() { this->stop_server_(); }

  void setup() override;
  void loop() override;
  void dump_config() override;

  /// GPS listener, runs in the main loop (from GPS::loop()).
  void on_update(const gps::GPSData &data) override;

 protected:
  /// UTC clock published by the main loop for the lwIP callback.
  struct ClockState {
    int64_t offset_us{0};     ///< UTC microseconds = esp_timer_get_time() + offset_us
    int64_t last_lock_us{0};  ///< esp_timer time when PPS + GPS were last both good
    uint32_t ref_sec{0};      ///< Unix second of the most recent PPS edge
    bool have{false};         ///< offset_us is valid
  };

  static void pps_isr_(NTPServer *self);
  static void recv_cb_(void *arg, struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *addr, uint16_t port);

  void process_pps_();
  void publish_clock_(bool update_lock, int64_t now);
  ClockState read_clock_();
  void start_server_();
  void stop_server_();
  void handle_request_(struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *addr, uint16_t port, int64_t t_rx);

  InternalGPIOPin *pps_pin_{nullptr};
  uint16_t port_{123};
  int32_t rx_delay_us_{0};
  int32_t tx_delay_us_{0};
  // Set from config before setup, read-only afterwards.
  bool respond_when_unsynced_{true};
  int64_t min_lock_us_{0};
  int64_t holdover_us_{30 * 1000 * 1000};
  struct udp_pcb *pcb_{nullptr};

  // Written by the PPS ISR, read by the main loop; guarded by pps_mux_.
  portMUX_TYPE pps_mux_ = portMUX_INITIALIZER_UNLOCKED;
  int64_t pps_t_us_{0};
  uint32_t pps_count_{0};

  // Written by the main loop, read by the lwIP task; guarded by clock_mux_.
  portMUX_TYPE clock_mux_ = portMUX_INITIALIZER_UNLOCKED;
  ClockState clock_;

  // Main-loop only.
  uint32_t last_count_{0};
  int64_t last_pps_us_{0};
  int64_t unix_second_{0};  ///< UTC second labelling the most recent processed PPS edge
  int64_t offset_us_{0};
  bool have_second_{false};
  int64_t last_gps_valid_us_{0};
  uint32_t last_bind_try_ms_{0};
  bool serving_{false};
  bool serving_known_{false};
  bool synced_published_{false};
  bool locked_{false};
  int64_t lock_since_us_{0};  ///< start of the current unbroken PPS + GPS lock, 0 = not locked
  uint32_t last_requests_pub_{0};
  uint32_t last_requests_ms_{0};
  bool requests_published_{false};

  std::atomic<uint32_t> requests_count_{0};
};

}  // namespace esphome::ntp_server

#endif  // USE_ESP32
