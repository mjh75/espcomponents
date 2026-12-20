#pragma once

#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/ble_elm327/ble_elm327.h"

namespace esphome {
namespace ble_elm327 {

// Publishes the diagnostic trouble codes reported by the vehicle for Mode 03
// (stored), 07 (pending) or 0A (permanent), e.g. "P0133,P0171" or "none".
// It is a regular BleElm327Device: its request ("03" etc., no PID) goes through
// the shared queue with its own update_interval and pre_commands.
class BleElm327DtcTextSensor : public text_sensor::TextSensor, public BleElm327Device {
 public:
  void dump_config() override;
  bool on_raw_response(const std::string &response, const std::string &last_sent_command) override;
};

}  // namespace ble_elm327
}  // namespace esphome
