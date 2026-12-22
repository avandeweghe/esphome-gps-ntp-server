from esphome import pins
import esphome.codegen as cg
from esphome.components import binary_sensor, gps, network, sensor, socket
import esphome.config_validation as cv
from esphome.const import (
    CONF_ID,
    CONF_PORT,
    ICON_COUNTER,
    STATE_CLASS_TOTAL_INCREASING,
)
import esphome.final_validate as fv
from esphome.types import ConfigType

CODEOWNERS = []
AUTO_LOAD = ["socket", "sensor", "binary_sensor"]
DEPENDENCIES = ["network", "gps"]

CONF_PPS_PIN = "pps_pin"
CONF_RX_DELAY = "rx_delay"
CONF_TX_DELAY = "tx_delay"
CONF_SYNCED = "synced"
CONF_REQUESTS = "requests"
CONF_RESPOND_WHEN_UNSYNCED = "respond_when_unsynced"
CONF_MIN_LOCK_TIME = "min_lock_time"
CONF_HOLDOVER = "holdover"

ntp_server_ns = cg.esphome_ns.namespace("ntp_server")
NTPServer = ntp_server_ns.class_("NTPServer", cg.Component, gps.GPSListener)

CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(NTPServer),
            cv.Required(gps.CONF_GPS_ID): cv.use_id(gps.GPS),
            cv.Required(CONF_PPS_PIN): pins.internal_gpio_input_pin_schema,
            cv.Optional(CONF_PORT, default=123): cv.port,
            # Signed on purpose: rx timestamps are taken after the packet arrived,
            # so the usual calibration for rx_delay is negative.
            cv.Optional(CONF_RX_DELAY, default="0us"): cv.time_period_microseconds,
            cv.Optional(CONF_TX_DELAY, default="0us"): cv.time_period_microseconds,
            cv.Optional(CONF_RESPOND_WHEN_UNSYNCED, default=True): cv.boolean,
            cv.Optional(
                CONF_MIN_LOCK_TIME, default="0s"
            ): cv.positive_time_period_microseconds,
            cv.Optional(CONF_HOLDOVER, default="30s"): cv.All(
                cv.positive_time_period_microseconds,
                cv.Range(min=cv.TimePeriod(seconds=1)),
            ),
            cv.Optional(CONF_SYNCED): binary_sensor.binary_sensor_schema(
                icon="mdi:satellite-uplink",
            ),
            cv.Optional(CONF_REQUESTS): sensor.sensor_schema(
                icon=ICON_COUNTER,
                accuracy_decimals=0,
                state_class=STATE_CLASS_TOTAL_INCREASING,
            ),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    network.require_ipv4("ntp_server"),
    socket.consume_sockets(1, "ntp_server", socket.SocketType.UDP),
)


def _final_validate(config: ConfigType) -> ConfigType:
    # The component drives raw lwIP from the main loop, which is only thread-safe
    # with the lwIP core lock (ESPHome's default; same requirement as OTA UDP).
    esp32_conf = fv.full_config.get().get("esp32")
    if esp32_conf is not None:
        advanced = esp32_conf.get("framework", {}).get("advanced", {})
        if not advanced.get("enable_lwip_tcpip_core_locking", True):
            raise cv.Invalid(
                "ntp_server requires esp32 framework advanced: "
                "enable_lwip_tcpip_core_locking: true"
            )
    return config


FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    parent = await cg.get_variable(config[gps.CONF_GPS_ID])
    await gps.register_listener(parent, var)

    pin = await cg.gpio_pin_expression(config[CONF_PPS_PIN])
    cg.add(var.set_pps_pin(pin))
    cg.add(var.set_port(config[CONF_PORT]))
    cg.add(var.set_rx_delay_us(config[CONF_RX_DELAY].total_microseconds))
    cg.add(var.set_tx_delay_us(config[CONF_TX_DELAY].total_microseconds))
    cg.add(var.set_respond_when_unsynced(config[CONF_RESPOND_WHEN_UNSYNCED]))
    cg.add(var.set_min_lock_time_us(config[CONF_MIN_LOCK_TIME].total_microseconds))
    cg.add(var.set_holdover_us(config[CONF_HOLDOVER].total_microseconds))

    if synced_config := config.get(CONF_SYNCED):
        sens = await binary_sensor.new_binary_sensor(synced_config)
        cg.add(var.set_synced_binary_sensor(sens))
    if requests_config := config.get(CONF_REQUESTS):
        sens = await sensor.new_sensor(requests_config)
        cg.add(var.set_requests_sensor(sens))
