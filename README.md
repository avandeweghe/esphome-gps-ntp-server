# esphome-gps-ntp-server

An ESPHome external component (`ntp_server`): a stratum-1 NTP server for ESP32 (ESP-IDF) disciplined by a GPS PPS pulse.

The PPS edge is timestamped in an interrupt with `esp_timer`; the time of day comes from the NMEA `RMC` sentence of the ESPHome `gps` component. Requests are answered from the lwIP raw UDP callback, with the receive timestamp taken first and the transmit timestamp last. If PPS or the fix is lost it keeps answering as stratum 1 for `holdover` (30 s), then replies with LI=3 / stratum 16, or not at all with `respond_when_unsynced: false`. Needs the default `enable_lwip_tcpip_core_locking: true`.

```yaml
external_components:
  - source: github://avandeweghe/esphome-gps-ntp-server@main
    components: [ntp_server]

ntp_server:
  gps_id: my_gps        # required, id of the `gps:` component (the receiver must output RMC)
  pps_pin: GPIO35       # required, internal GPIO input wired to the receiver's PPS output
  port: 123             # optional
  rx_delay: 0us         # optional, added to the receive timestamp (usually slightly negative)
  tx_delay: 0us         # optional, added to the transmit timestamp
  respond_when_unsynced: true  # optional; false = ignore requests while not synced
  min_lock_time: 0s     # optional, unbroken PPS + fix needed before becoming synced (a dropout shorter than holdover resumes at once)
  holdover: 30s         # optional, at least 1s
  synced:               # optional binary_sensor: true while serving as stratum 1
    name: "NTP Synced"
  requests:             # optional sensor: requests answered
    name: "NTP Requests"
```

Check it from a client, for example on Windows: `w32tm /stripchart /computer:<device> /dataonly /samples:5`.
