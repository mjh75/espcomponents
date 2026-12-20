import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import text_sensor
from esphome.const import ENTITY_CATEGORY_DIAGNOSTIC
from .. import BleElm327Component, BleElm327Device, ble_elm327_ns
from ..const import CONF_BLE_ELM327_ID, CONF_LAST_ERROR, CONF_DTC, CONF_PRE_COMMANDS

DEPENDENCIES = ["ble_elm327"]

BleElm327DtcTextSensor = ble_elm327_ns.class_(
    "BleElm327DtcTextSensor", text_sensor.TextSensor, BleElm327Device
)

# dtc: <kind> -> OBD-II service mode
DTC_MODES = {
    "stored": "03",
    "pending": "07",
    "permanent": "0A",
}

# ── Diagnostic text sensors (component health, not OBD data) ─────────────────

DIAGNOSTIC_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_BLE_ELM327_ID): cv.use_id(BleElm327Component),
        cv.Optional(CONF_LAST_ERROR): text_sensor.text_sensor_schema(
            icon="mdi:alert-outline",
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
    }
)

# ── Trouble code text sensor ─────────────────────────────────────────────────

DTC_SCHEMA = (
    text_sensor.text_sensor_schema(BleElm327DtcTextSensor, icon="mdi:car-wrench")
    .extend(
        {
            cv.GenerateID(CONF_BLE_ELM327_ID): cv.use_id(BleElm327Component),
            cv.Required(CONF_DTC): cv.one_of(*DTC_MODES, lower=True),
            cv.Optional(CONF_PRE_COMMANDS, default=[]): cv.ensure_list(cv.string_strict),
        }
    )
    .extend(cv.polling_component_schema("60s"))
)


def _validate(config):
    """A platform entry is either the diagnostic block (`last_error`) or a DTC sensor (`dtc`)."""
    if isinstance(config, dict) and CONF_DTC in config:
        return DTC_SCHEMA(config)
    return DIAGNOSTIC_SCHEMA(config)


CONFIG_SCHEMA = _validate


async def to_code(config):
    if CONF_DTC in config:
        var = await text_sensor.new_text_sensor(config)
        await cg.register_component(var, config)
        parent = await cg.get_variable(config[CONF_BLE_ELM327_ID])
        cg.add(parent.add_device(var))
        # Trouble code requests are just the mode, without a PID.
        cg.add(var.set_mode(DTC_MODES[config[CONF_DTC]]))
        cg.add(var.set_pid(""))
        for cmd in config[CONF_PRE_COMMANDS]:
            cg.add(var.add_pre_command(cmd))
        return

    parent = await cg.get_variable(config[CONF_BLE_ELM327_ID])
    if CONF_LAST_ERROR in config:
        sens = await text_sensor.new_text_sensor(config[CONF_LAST_ERROR])
        cg.add(parent.set_last_error_text_sensor(sens))
