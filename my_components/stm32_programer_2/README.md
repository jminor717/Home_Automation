# STM32 UART programmer for ESPHome

This ESP32 component embeds a local raw STM32 `.bin` in the ESP32 firmware at build time. The STM32 image must be linked for the start of the target's internal flash (usually `0x08000000`), not for an application offset or an external flash address. Rebuild and upload the ESP32 firmware when the BIN changes.

The action **erases all STM32 application flash**, including settings stored there. It writes and reads back the image before rebooting the STM32 into the application. It runs only when triggered, not at ESP32 boot. The action blocks other ESPHome work during programming; don't interrupt power. If erase, write, or verification fails, the target stays in the ROM bootloader so you can retry the action.

Example for a YAML file under `Devices`. Adjust the GPIOs for your ESP32 and use the STM32 USART supported by its factory ROM bootloader (see ST AN2606). Connect ESP32 TX to STM32 RX, ESP32 RX to STM32 TX, and connect ground, BOOT0, and active-low NRST. Use compatible logic levels and configure the STM32 boot pins/option bytes so BOOT0 selects the system bootloader. Use a dedicated UART, not one shared with the logger or another component.

```yaml
external_components:
  - source:
      type: local
      path: ../my_components
    components: [stm32_programer_2]

uart:
  id: stm32_boot_uart
  tx_pin: GPIO17
  rx_pin: GPIO16
  baud_rate: 115200
  data_bits: 8
  parity: EVEN
  stop_bits: 1
  rx_buffer_size: 512

stm32_programer_2:
  id: stm32_target
  uart_id: stm32_boot_uart
  file: firmware/stm32.bin # Relative to the ESPHome YAML file
  boot0_pin: GPIO25
  nrst_pin: GPIO26

button:
  - platform: template
    name: "Flash STM32 firmware"
    on_press:
      - stm32_programer_2.flash: stm32_target
```

The component uses the STM32 bootloader helper and device table from ESPHome's Shelly Dimmer. The detected STM32 must be supported by that table; a detected chip ID and a matching flash size do not prove the BIN is intended for that board.
