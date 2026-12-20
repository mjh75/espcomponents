#include "ble_elm327_text_sensor.h"
#include "esphome/core/log.h"
#include "../response_parser.h"
#include <cstdlib>

namespace esphome {
namespace ble_elm327 {

static const char *const TAG = "ble_elm327.text_sensor";

void BleElm327DtcTextSensor::dump_config() {
  LOG_TEXT_SENSOR("  ", "BLE ELM327 DTC", this);
  ESP_LOGCONFIG(TAG, "    Mode: %s", mode_.c_str());
}

bool BleElm327DtcTextSensor::on_raw_response(const std::string &response, const std::string &last_sent_command) {
  // Only the reply to this sensor's own request counts.
  if (normalize_command(get_command()) != last_sent_command) return false;

  const uint8_t request_mode = static_cast<uint8_t>(std::strtoul(mode_.c_str(), nullptr, 16));
  DtcResult result = parse_dtc_response(response, last_sent_command, request_mode);
  if (!result.valid) return false;

  std::string text;
  for (const auto &code : result.codes) {
    if (!text.empty()) text += ',';
    text += code;
  }
  if (text.empty()) text = "none";

  ESP_LOGD(TAG, "Mode %s DTCs: %s", mode_.c_str(), text.c_str());
  // Only publish changes, so on_value automations fire when the list changes.
  if (!this->has_state() || this->state != text) this->publish_state(text);
  return true;
}

}  // namespace ble_elm327
}  // namespace esphome
