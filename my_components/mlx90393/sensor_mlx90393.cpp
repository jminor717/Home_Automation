#ifndef USE_BK72XX

#include "sensor_mlx90393.h"
#include "esphome/core/log.h"

namespace esphome::mlx90393 {

ESPHOME_LOG_TAG(TAG, "mlx90393");
static constexpr float GAIN_MULTIPLIERS[] = { 5.0f, 4.0f, 3.0f, 2.5f, 2.0f, 1.66666667f, 1.33333333f, 1.0f };

const LogString* settings_to_string(MLX90393Setting setting)
{
  switch (setting) {
    case MLX90393_GAIN_SEL:
      return LOG_STR("gain");
    case MLX90393_RESOLUTION:
      return LOG_STR("resolution");
    case MLX90393_OVER_SAMPLING:
      return LOG_STR("oversampling");
    case MLX90393_DIGITAL_FILTERING:
      return LOG_STR("digital filtering");
    case MLX90393_TEMPERATURE_OVER_SAMPLING:
      return LOG_STR("temperature oversampling");
    case MLX90393_TEMPERATURE_COMPENSATION:
      return LOG_STR("temperature compensation");
    case MLX90393_HALLCONF:
      return LOG_STR("hallconf");
    case MLX90393_LAST:
      return LOG_STR("error");
    default:
      return LOG_STR("unknown");
  }
};

bool MLX90393Cls::transceive(const uint8_t *request, size_t request_size, uint8_t *response, size_t response_size) {
  i2c::ErrorCode e = this->write(request, request_size);
  if (e != i2c::ErrorCode::ERROR_OK) {
    ESP_LOGV(TAG, "i2c failed to write %u", e);
    return false;
  }
  e = this->read(response, response_size);
  if (e != i2c::ErrorCode::ERROR_OK) {
    ESP_LOGV(TAG, "i2c failed to read %u", e);
    return false;
  }
  return true;
}

bool MLX90393Cls::has_drdy_pin() { return this->drdy_pin_ != nullptr; }

bool MLX90393Cls::read_drdy_pin() {
  if (this->drdy_pin_ == nullptr) {
    return false;
  } else {
    return this->drdy_pin_->digital_read();
  }
}
void MLX90393Cls::sleep_millis(uint32_t millis) { delay(millis); }
void MLX90393Cls::sleep_micros(uint32_t micros) { delayMicroseconds(micros); }

uint8_t MLX90393Cls::apply_setting_(MLX90393Setting which) {
  uint8_t ret = -1;
  switch (which) {
    case MLX90393_GAIN_SEL:
      ret = this->mlx_.setGainSel(this->gain_);
      break;
    case MLX90393_RESOLUTION:
      ret = this->mlx_.setResolution(this->resolutions_[0], this->resolutions_[1], this->resolutions_[2]);
      break;
    case MLX90393_OVER_SAMPLING:
      ret = this->mlx_.setOverSampling(this->oversampling_);
      break;
    case MLX90393_DIGITAL_FILTERING:
      ret = this->mlx_.setDigitalFiltering(this->filter_);
      break;
    case MLX90393_TEMPERATURE_OVER_SAMPLING:
      ret = this->mlx_.setTemperatureOverSampling(this->temperature_oversampling_);
      break;
    case MLX90393_TEMPERATURE_COMPENSATION:
      ret = this->mlx_.setTemperatureCompensation(this->temperature_compensation_);
      break;
    case MLX90393_HALLCONF:
      ret = this->mlx_.setHallConf(this->hallconf_);
      break;
    default:
      break;
  }
  if (ret != MLX90393::STATUS_OK) {
    ESP_LOGE(TAG, "failed to apply %s", LOG_STR_ARG(settings_to_string(which)));
  }
  return ret;
}

bool MLX90393Cls::apply_all_settings_() {
  // perform dummy read after reset
  // first one always gets NAK even tough everything is fine
  ESP_LOGI(TAG, "apply_all_settings_");
  uint8_t ignore = 0;
  this->mlx_.getGainSel(ignore);

  uint8_t result = MLX90393::STATUS_OK;
  for (int i = MLX90393_GAIN_SEL; i != MLX90393_LAST; i++) {
    MLX90393Setting stage = static_cast<MLX90393Setting>(i);
    result |= this->apply_setting_(stage);
  }
  return result == MLX90393::STATUS_OK;
}

void MLX90393Cls::setup() {
  // note the two arguments A0 and A1 which are used to construct an i2c address
  // we can hard-code these because we never actually use the constructed address
  // see the transceive function above, which uses the address from I2CComponent
  auto beginResp = this->mlx_.begin_with_hal(this, 0, 0);
  ESP_LOGI(TAG, "begin responce %d.", beginResp);

  this->mlx_.reset();
  ESP_LOGI(TAG, "reset called");

  if (!this->apply_all_settings_()) {
    this->mark_failed(LOG_STR(ESP_LOG_MSG_COMM_FAIL));
  }

  // start verify settings process
  this->set_timeout("verify settings", 3000, [this]() { this->verify_settings_timeout_(MLX90393_GAIN_SEL); });
}

void MLX90393Cls::dump_config()
{
  ESP_LOGCONFIG(TAG, "MLX90393:");
  LOG_I2C_DEVICE(this);

  if (this->is_failed()) {
    ESP_LOGE(TAG, ESP_LOG_MSG_COMM_FAIL);
    return;
  }
  LOG_UPDATE_INTERVAL(this);

  LOG_SENSOR("  ", "X Axis", this->x_sensor_);
  LOG_SENSOR("  ", "Y Axis", this->y_sensor_);
  LOG_SENSOR("  ", "Z Axis", this->z_sensor_);
  LOG_SENSOR("  ", "Temperature", this->t_sensor_);
}

void MLX90393Cls::update()
{
  MLX90393::txyz raw_data;

  uint16_t local_temp_co = 0;
  if (!this->tempCo.has_value()) {
    if (this->mlx_.getTemperatureCompensationValue(local_temp_co) == MLX90393::STATUS_OK) {
      this->tempCo = local_temp_co;
      ESP_LOGI(TAG, "got temp co %d", local_temp_co);
    } else {
      this->tempCo = std::nullopt;
      ESP_LOGE(TAG, "failed to read temp co");
    }
  } else {
    local_temp_co = this->tempCo.value();
  }

  // uint16_t x_offset = 0, y_offset = 0, z_offset = 0;
  // if (this->mlx_.getOffsets(x_offset, y_offset, z_offset) == MLX90393::STATUS_OK) {
  //   ESP_LOGI(TAG, "got offsets X:%d, Y:%d, Z:%d", x_offset, y_offset, z_offset);
  // } else {
  //   this->tempCo = std::nullopt;
  //   ESP_LOGE(TAG, "failed to read offsets");
  // }

  if (this->mlx_.readData(raw_data) == MLX90393::STATUS_OK) {
    const MLX90393::txyzRaw raw {
      static_cast<uint16_t>(raw_data.t), static_cast<uint16_t>(raw_data.x),
      static_cast<uint16_t>(raw_data.y), static_cast<uint16_t>(raw_data.z)
    };
    const MLX90393::txyz data = this->convert_raw_(raw);

    // ESP_LOGI(TAG, "got temp co %d", local_temp_co);
    // ESP_LOGD(TAG, "raw T/X/Y/Z: %d/%d/%d/%d; converted T/X/Y/Z: %.2f/%.2f/%.2f/%.2f uT",
    //     static_cast<uint16_t>(raw.t), static_cast<int16_t>(raw.x), static_cast<int16_t>(raw.y),
    //     static_cast<int16_t>(raw.z), data.t, data.x, data.y, data.z);
    if (this->x_sensor_ != nullptr) {
      this->x_sensor_->publish_state(data.x);
    }
    if (this->y_sensor_ != nullptr) {
      this->y_sensor_->publish_state(data.y);
    }
    if (this->z_sensor_ != nullptr) {
      this->z_sensor_->publish_state(data.z);
    }
    if (this->t_sensor_ != nullptr) {
      this->t_sensor_->publish_state(data.t);
    }
    this->status_clear_warning();
  } else {
    ESP_LOGE(TAG, "failed to read data");
    this->status_set_warning();
  }
}

// sensor output results
// DIV_4 resolutuion
// {after initial power cycle} | raw T/X/Y/Z: 46094/16378/16349/65509; converted T/X/Y/Z: 21.68/-18.00/-105.00/-16.33 uT
// {after running setup again without power cycling the sensor} | raw T/X/Y/Z: 46096/16380/16309/9799; converted T/X/Y/Z: 21.73/-4.80/-90.00/-22233.99 uT
//  DIV_8 resolutuion
// {after initial power cycle} | raw T/X/Y/Z: 46089/16378/16349/65508; converted T/X/Y/Z: 21.57/-18.00/-105.00/-16.94 uT
// {after running setup again without power cycling the sensor} | raw T/X/Y/Z: 46091/16381/16309/4894; converted T/X/Y/Z: 21.62/-3.60/-90.00/-22244.64 uT

// tco off || raw T/X/Y/Z: 46038/16370/16345/16376; converted T/X/Y/Z: 20.44/-16.80/-46.80/-15.49 uT
// tco on  || raw T/X/Y/Z: 46053/62891/62619/62887; converted T/X/Y/Z: 20.77/9036.90/8955.30/14577.60 uT

// 21827
//  85 || 67

MLX90393::txyz MLX90393Cls::convert_raw_(const MLX90393::txyzRaw& raw) const
{
  const float xy_sensitivity = this->hallconf_ == 0 ? 0.196f : 0.150f;
  const float z_sensitivity = this->hallconf_ == 0 ? 0.316f : 0.242f;
  const float gain_factor = GAIN_MULTIPLIERS[this->gain_ & 0x07];

  const auto convert_axis = [this, gain_factor](uint16_t value, uint8_t resolution, float sensitivity) {
    if (this->temperature_compensation_) {
      return (static_cast<float>(value) - 32768.0f) * sensitivity * gain_factor * (1 << resolution);
    }
    float compensation = 1;
    if (this->tempCo.has_value()) {
    }

    switch (resolution) {
    case 0:
    case 1:
      return static_cast<int16_t>(value) * sensitivity * gain_factor * (1 << resolution) * compensation;
    case 2:
      return (static_cast<float>(value) - 32768.0f) * sensitivity * gain_factor * (1 << resolution) * compensation;
    case 3:
      return (static_cast<float>(value) - 16384.0f) * sensitivity * gain_factor * (1 << resolution) * compensation;
    default:
      return 0.0f;
    }
  };

  return {
    25.0f + (static_cast<float>(raw.t) - 46244.0f) / 45.2f,
    convert_axis(raw.x, this->resolutions_[0], xy_sensitivity),
    convert_axis(raw.y, this->resolutions_[1], xy_sensitivity),
    convert_axis(raw.z, this->resolutions_[2], z_sensitivity),
  };
}

bool MLX90393Cls::verify_setting_(MLX90393Setting which)
{
  uint8_t read_value = 0xFF;
  uint8_t expected_value = 0xFF;
  uint8_t read_status = -1;
  char read_back_str[33] = { 0 };

  switch (which) {
    case MLX90393_GAIN_SEL: {
      read_status = this->mlx_.getGainSel(read_value);
      expected_value = this->gain_;
      break;
    }

    case MLX90393_RESOLUTION: {
      uint8_t read_resolutions[3] = { 0xFF };
      read_status = this->mlx_.getResolution(read_resolutions[0], read_resolutions[1], read_resolutions[2]);
      snprintf(read_back_str, sizeof(read_back_str), "%u %u %u expected %u %u %u", read_resolutions[0],
          read_resolutions[1], read_resolutions[2], this->resolutions_[0], this->resolutions_[1],
          this->resolutions_[2]);
      bool is_correct = true;
      for (int i = 0; i < 3; i++) {
        is_correct &= read_resolutions[i] == this->resolutions_[i];
      }
      if (is_correct) {
        // set read_value and expected_value to same number, so the code blow recognizes it is correct
        read_value = 0;
        expected_value = 0;
      } else {
        // set to different numbers, to show incorrect
        read_value = 1;
        expected_value = 0;
      }
      break;
    }
    case MLX90393_OVER_SAMPLING: {
      read_status = this->mlx_.getOverSampling(read_value);
      expected_value = this->oversampling_;
      break;
    }
    case MLX90393_DIGITAL_FILTERING: {
      read_status = this->mlx_.getDigitalFiltering(read_value);
      expected_value = this->filter_;
      break;
    }
    case MLX90393_TEMPERATURE_OVER_SAMPLING: {
      read_status = this->mlx_.getTemperatureOverSampling(read_value);
      expected_value = this->temperature_oversampling_;
      break;
    }
    case MLX90393_TEMPERATURE_COMPENSATION: {
      read_status = this->mlx_.getTemperatureCompensation(read_value);
      expected_value = (bool) this->temperature_compensation_;
      break;
    }
    case MLX90393_HALLCONF: {
      read_status = this->mlx_.getHallConf(read_value);
      expected_value = this->hallconf_;
      break;
    }
    default: {
      return false;
    }
  }
  if (read_status != MLX90393::STATUS_OK) {
    ESP_LOGE(TAG, "verify error: failed to read %s", LOG_STR_ARG(settings_to_string(which)));
    return false;
  }
  if (read_back_str[0] == 0x0) {
    snprintf(read_back_str, sizeof(read_back_str), "%u expected %u", read_value, expected_value);
  }
  bool is_correct = read_value == expected_value;
  if (!is_correct) {
    ESP_LOGW(TAG, "verify failed: read back wrong %s: got %s", LOG_STR_ARG(settings_to_string(which)), read_back_str);
    return false;
  }
  ESP_LOGD(TAG, "verify succeeded for %s. got %s", LOG_STR_ARG(settings_to_string(which)), read_back_str);
  return true;
}

/**
 * Regularly checks that our settings are still applied.
 * Used to catch spurious chip resets.
 *
 * returns true if everything is fine.
 * false if not
 */
void MLX90393Cls::verify_settings_timeout_(MLX90393Setting stage) {
  bool is_setting_ok = this->verify_setting_(stage);

  if (!is_setting_ok) {
    if (this->mlx_.checkStatus(this->mlx_.reset()) != MLX90393::STATUS_OK) {
      this->mark_failed(LOG_STR("Failed to reset device"));
      return;
    }

    if (!this->apply_all_settings_()) {
      this->mark_failed(LOG_STR("Failed to re-apply settings"));
    } else {
      ESP_LOGI(TAG, "reset and re-apply settings completed");
    }
  }

  MLX90393Setting next_stage = static_cast<MLX90393Setting>(static_cast<int>(stage) + 1);
  if (next_stage == MLX90393_LAST) {
    next_stage = static_cast<MLX90393Setting>(0);
  }

  this->set_timeout("verify settings", 3000, [this, next_stage]() { this->verify_settings_timeout_(next_stage); });
}

} // namespace esphome::mlx90393

#endif // USE_BK72XX
