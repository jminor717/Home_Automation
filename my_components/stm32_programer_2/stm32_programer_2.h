#pragma once

#include "esphome/components/uart/uart.h"
#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/core/gpio.h"

namespace esphome::stm32_programer_2 {

class STM32Programmer : public Component, public uart::UARTDevice {
 public:
  void set_boot0_pin(InternalGPIOPin *pin) { this->boot0_pin_ = pin; }
  void set_nrst_pin(InternalGPIOPin *pin) { this->nrst_pin_ = pin; }
  void set_firmware(const uint8_t *data, size_t size) {
    this->firmware_ = data;
    this->firmware_size_ = size;
  }
  void setup() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::HARDWARE; }
  void flash();

 protected:
  void reset_(bool bootloader);

  InternalGPIOPin *boot0_pin_;
  InternalGPIOPin *nrst_pin_;
  const uint8_t *firmware_;
  size_t firmware_size_;
};

template<typename... Ts> class FlashAction : public Action<Ts...> {
 public:
  explicit FlashAction(STM32Programmer *parent) : parent_(parent) {}
  void play(const Ts &...x) override { this->parent_->flash(); }

 protected:
  STM32Programmer *parent_;
};

}  // namespace esphome::stm32_programer_2