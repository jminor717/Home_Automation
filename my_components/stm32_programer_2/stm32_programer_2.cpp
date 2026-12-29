#include "stm32_programer_2.h"
#include "stm32flash.h"

#include "esphome/core/application.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#include <algorithm>
#include <cinttypes>
#include <cstring>

namespace esphome::stm32_programer_2 {

ESPHOME_LOG_TAG(TAG, "stm32_programer_2");

void STM32Programmer::setup() {
  this->boot0_pin_->digital_write(false);
  this->nrst_pin_->digital_write(true);
  this->boot0_pin_->setup();
  this->nrst_pin_->setup();
}

void STM32Programmer::dump_config() {
  ESP_LOGCONFIG(TAG, "STM32 Programmer: %zu bytes embedded", this->firmware_size_);
  LOG_PIN("  BOOT0 Pin: ", this->boot0_pin_);
  LOG_PIN("  NRST Pin: ", this->nrst_pin_);
}

void STM32Programmer::reset_(bool bootloader) {
  this->boot0_pin_->digital_write(bootloader);
  this->nrst_pin_->digital_write(false);
  delay(50);
  this->discard_available();
  this->nrst_pin_->digital_write(true);
  delay(50);
}

void STM32Programmer::flash() {
  using namespace shelly_dimmer;

  this->reset_(true);
  const auto stm32 = stm32_init(this, STREAM_SERIAL, 1);
  if (!stm32) {
    this->status_set_error(LOG_STR("STM32 UART bootloader did not initialize"));
    this->reset_(false);
    return;
  }

  const uint32_t start = stm32->dev->fl_start;
  const uint32_t capacity = stm32->dev->fl_end - start;
  // stm32_write_memory pads the final chunk to a four-byte boundary.
  if (this->firmware_size_ == 0 || this->firmware_size_ > (capacity & ~uint32_t{3})) {
    ESP_LOGE(TAG, "Firmware (%zu bytes) does not fit STM32 PID 0x%03x (%" PRIu32 " bytes)",
             this->firmware_size_, stm32->pid, capacity);
    this->status_set_error(LOG_STR("Invalid STM32 firmware size"));
    this->reset_(false);
    return;
  }

  ESP_LOGI(TAG, "Erasing STM32 application flash (PID 0x%03x)", stm32->pid);
  if (stm32_erase_memory(stm32, 0, STM32_MASS_ERASE) != STM32_ERR_OK) {
    this->status_set_error(LOG_STR("STM32 erase failed; target left in bootloader"));
    return;
  }

  constexpr size_t CHUNK_SIZE = STM32_MAX_RX_FRAME;
  for (size_t offset = 0; offset < this->firmware_size_; offset += CHUNK_SIZE) {
    App.feed_wdt();
    const size_t len = std::min(CHUNK_SIZE, this->firmware_size_ - offset);
    const uint32_t address = start + offset;
    if (stm32_write_memory(stm32, address, this->firmware_ + offset, len) != STM32_ERR_OK) {
      ESP_LOGE(TAG, "STM32 write failed at 0x%08" PRIx32, address);
      this->status_set_error(LOG_STR("STM32 write failed; target left in bootloader"));
      return;
    }
  }

  uint8_t readback[CHUNK_SIZE];
  for (size_t offset = 0; offset < this->firmware_size_; offset += CHUNK_SIZE) {
    App.feed_wdt();
    const size_t len = std::min(CHUNK_SIZE, this->firmware_size_ - offset);
    const uint32_t address = start + offset;
    if (stm32_read_memory(stm32, address, readback, len) != STM32_ERR_OK ||
        std::memcmp(readback, this->firmware_ + offset, len) != 0) {
      ESP_LOGE(TAG, "STM32 verification failed at 0x%08" PRIx32, address);
      this->status_set_error(LOG_STR("STM32 verification failed; target left in bootloader"));
      return;
    }
  }

  this->reset_(false);
  this->status_clear_error();
  ESP_LOGI(TAG, "Flashed and verified %zu bytes", this->firmware_size_);
}

}  // namespace esphome::stm32_programer_2