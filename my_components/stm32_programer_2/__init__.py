from pathlib import Path

from esphome import automation, final_validate as fv, pins
import esphome.codegen as cg
from esphome.components import esp32, shelly_dimmer, uart
import esphome.config_validation as cv
from esphome.const import CONF_FILE, CONF_ID, CONF_RX_BUFFER_SIZE, CONF_UART_ID
from esphome.core import HexInt

DEPENDENCIES = ["esp32", "uart"]

CONF_BOOT0_PIN = "boot0_pin"
CONF_NRST_PIN = "nrst_pin"
CONF_FIRMWARE_DATA_ID = "firmware_data_id"

programmer_ns = cg.esphome_ns.namespace("stm32_programer_2")
STM32Programmer = programmer_ns.class_("STM32Programmer", cg.Component, uart.UARTDevice)
FlashAction = programmer_ns.class_("FlashAction", automation.Action)


def firmware_file(value) -> Path:
    path = cv.file_(value)
    if not path.stat().st_size:
        raise cv.Invalid("STM32 firmware file is empty")
    return path


CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(STM32Programmer),
            cv.GenerateID(CONF_FIRMWARE_DATA_ID): cv.declare_id(cg.uint8),
            cv.Required(CONF_FILE): firmware_file,
            cv.Required(CONF_BOOT0_PIN): pins.internal_gpio_output_pin_schema,
            cv.Required(CONF_NRST_PIN): pins.internal_gpio_output_pin_schema,
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
    .extend(uart.UART_DEVICE_SCHEMA)
)

_validate_uart = uart.final_validate_device_schema(
    "stm32_programer_2",
    baud_rate=115200,
    require_tx=True,
    require_rx=True,
    data_bits=8,
    parity="EVEN",
    stop_bits=1,
)

_validate_uart_buffer = fv.id_declaration_match_schema(
    cv.Schema(
        {cv.Required(CONF_RX_BUFFER_SIZE): cv.int_range(min=256)},
        extra=cv.ALLOW_EXTRA,
    )
)


def FINAL_VALIDATE_SCHEMA(config):
    _validate_uart(config)
    with cv.prepend_path(CONF_UART_ID):
        _validate_uart_buffer(config[CONF_UART_ID])
    return config


async def to_code(config):
    table_path = Path(shelly_dimmer.__file__).with_name("dev_table.h")
    esp32.add_extra_build_file(
        "src/esphome/components/stm32_programer_2/dev_table.h", table_path
    )
    firmware = config[CONF_FILE].read_bytes()
    data = cg.progmem_array(
        config[CONF_FIRMWARE_DATA_ID], [HexInt(byte) for byte in firmware]
    )
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)
    await cg.add_pin(var.set_boot0_pin, config[CONF_BOOT0_PIN])
    await cg.add_pin(var.set_nrst_pin, config[CONF_NRST_PIN])
    cg.add(var.set_firmware(data, len(firmware)))


@automation.register_action(
    "stm32_programer_2.flash",
    FlashAction,
    automation.maybe_simple_id({cv.Required(CONF_ID): cv.use_id(STM32Programmer)}),
    synchronous=True,
)
async def flash_action_to_code(config, action_id, template_arg, args):
    parent = await cg.get_variable(config[CONF_ID])
    return cg.new_Pvariable(action_id, template_arg, parent)