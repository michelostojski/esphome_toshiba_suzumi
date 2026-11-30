#include "toshiba_climate.h"
#include "toshiba_climate_mode.h"
#include "esphome/core/log.h"

namespace esphome {
namespace toshiba_suzumi {

using namespace esphome::climate;

/**
 * Hex dump for logs ("02.00.03..."), independent of ESPHome's helpers
 * (format_hex_pretty() returning std::string was removed in ESPHome 2026.11).
 */
static std::string hex_dump(const uint8_t *data, size_t len) {
  static const char HEX_CHARS[] = "0123456789ABCDEF";
  std::string out;
  out.reserve(len * 3 + 8);
  for (size_t i = 0; i < len; i++) {
    out += HEX_CHARS[data[i] >> 4];
    out += HEX_CHARS[data[i] & 0x0F];
    if (i + 1 < len)
      out += '.';
  }
  out += " (" + std::to_string(len) + ")";
  return out;
}
static std::string hex_dump(const std::vector<uint8_t> &data) { return hex_dump(data.data(), data.size()); }

static const int RECEIVE_TIMEOUT = 200;
static const int COMMAND_DELAY = 100;
// Setpoint compensation tuning
static const float COMP_MAX_OFFSET = 5.0f;                // never shift the unit setpoint by more than this
static const uint32_t COMP_MIN_INTERVAL_MS = 5 * 60 * 1000;  // at most one automatic setpoint change per 5 min
static const uint32_t TARGET_PREF_KEY = 0x7051BA01;

/**
 * Checksum is calculated from all bytes excluding start byte.
 * It's (256 - (sum % 256)).
 */
uint8_t checksum(std::vector<uint8_t> data, uint8_t length) {
  uint8_t sum = 0;
  for (size_t i = 1; i < length; i++) {
    sum += data[i];
  }
  return 256 - sum;
}

/**
 * Send the command to UART interface.
 */
void ToshibaClimateUart::send_to_uart(ToshibaCommand command) {
  this->last_command_timestamp_ = millis();
  ESP_LOGV(TAG, "Sending: [%s]", hex_dump(command.payload).c_str());
  this->write_array(command.payload);
}

/**
 * Send starting handshake to initialize communication with the unit.
 */
void ToshibaClimateUart::start_handshake() {
  ESP_LOGCONFIG(TAG, "Sending handshake...");
  enqueue_command_(ToshibaCommand{.cmd = ToshibaCommandType::HANDSHAKE, .payload = HANDSHAKE[0]});
  enqueue_command_(ToshibaCommand{.cmd = ToshibaCommandType::HANDSHAKE, .payload = HANDSHAKE[1]});
  enqueue_command_(ToshibaCommand{.cmd = ToshibaCommandType::HANDSHAKE, .payload = HANDSHAKE[2]});
  enqueue_command_(ToshibaCommand{.cmd = ToshibaCommandType::HANDSHAKE, .payload = HANDSHAKE[3]});
  enqueue_command_(ToshibaCommand{.cmd = ToshibaCommandType::HANDSHAKE, .payload = HANDSHAKE[4]});
  enqueue_command_(ToshibaCommand{.cmd = ToshibaCommandType::HANDSHAKE, .payload = HANDSHAKE[5]});
  enqueue_command_(ToshibaCommand{.cmd = ToshibaCommandType::DELAY, .delay = 2000});
  enqueue_command_(ToshibaCommand{.cmd = ToshibaCommandType::HANDSHAKE, .payload = AFTER_HANDSHAKE[0]});
  enqueue_command_(ToshibaCommand{.cmd = ToshibaCommandType::HANDSHAKE, .payload = AFTER_HANDSHAKE[1]});
}

/**
 * Handle data in RX buffer, validate message for content and checksum.
 * Since we know the format only of some messages (expected length), unknown messages
 * are ended via RECIEVE timeout.
 */
bool ToshibaClimateUart::validate_message_() {
  uint8_t at = this->rx_message_.size() - 1;
  auto *data = &this->rx_message_[0];
  uint8_t new_byte = data[at];

  // Byte 0: HEADER (always 0x02)
  if (at == 0)
    return new_byte == 0x02;

  // always get first three bytes
  if (at < 2) {
    return true;
  }

  // Byte 3
  if (data[2] != 0x03) {
    // Normal commands starts with 0x02 0x00 0x03 and have length between 15-17 bytes.
    // however there are some special unknown handshake commands which has non-standard replies.
    // Since we don't know their format, we can't validate them.
    return true;
  }

  if (at <= 5) {
    // no validation for these fields
    return true;
  }

  // Byte 7: LENGTH
  uint8_t length = 6 + data[6] + 1;  // prefix + data + checksum

  // wait until all data is read
  if (at < length)
    return true;

  // last byte: CHECKSUM
  uint8_t rx_checksum = new_byte;
  uint8_t calc_checksum = checksum(this->rx_message_, at);

  if (rx_checksum != calc_checksum) {
    ESP_LOGW(TAG, "Received invalid message checksum %02X!=%02X DATA=[%s]", rx_checksum, calc_checksum,
             hex_dump(data, length).c_str());
    return false;
  }

  // valid message
  ESP_LOGV(TAG, "Received: DATA=[%s]", hex_dump(data, length).c_str());
  this->parseResponse(this->rx_message_);

  // return false to reset rx buffer
  return false;
}

void ToshibaClimateUart::enqueue_command_(const ToshibaCommand &command) {
  this->command_queue_.push_back(command);
  this->process_command_queue_();
}

void ToshibaClimateUart::sendCmd(ToshibaCommandType cmd, uint8_t value) {
  std::vector<uint8_t> payload = {2, 0, 3, 16, 0, 0, 7, 1, 48, 1, 0, 2};
  payload.push_back(static_cast<uint8_t>(cmd));
  payload.push_back(value);
  payload.push_back(checksum(payload, payload.size()));
  ESP_LOGD(TAG, "Sending ToshibaCommand: %d, value: %d, checksum: %d", cmd, value, payload[14]);
  this->enqueue_command_(ToshibaCommand{.cmd = cmd, .payload = std::vector<uint8_t>{payload}});
}

void ToshibaClimateUart::requestData(ToshibaCommandType cmd) {
  std::vector<uint8_t> payload = {2, 0, 3, 16, 0, 0, 6, 1, 48, 1, 0, 1};
  payload.push_back(static_cast<uint8_t>(cmd));
  payload.push_back(checksum(payload, payload.size()));
  ESP_LOGI(TAG, "Requesting data from sensor %d, checksum: %d", payload[12], payload[13]);
  this->enqueue_command_(ToshibaCommand{.cmd = cmd, .payload = std::vector<uint8_t>{payload}});
}

void ToshibaClimateUart::getInitData() {
  ESP_LOGD(TAG, "Requesting initial data from AC unit");
  this->requestData(ToshibaCommandType::POWER_STATE);
  this->requestData(ToshibaCommandType::MODE);
  this->requestData(ToshibaCommandType::TARGET_TEMP);
  this->requestData(ToshibaCommandType::FAN);
  this->requestData(ToshibaCommandType::POWER_SEL);
  this->requestData(ToshibaCommandType::SWING);
  this->requestData(ToshibaCommandType::ROOM_TEMP);
  this->requestData(ToshibaCommandType::OUTDOOR_TEMP);
  this->requestData(ToshibaCommandType::SPECIAL_MODE);
}

void ToshibaClimateUart::setup() {
  // Restore the user's target temperature (needed because the unit may hold a compensated setpoint)
  this->target_pref_ = global_preferences->make_preference<float>(TARGET_PREF_KEY);
  float saved_target;
  if (this->target_pref_.load(&saved_target) && !std::isnan(saved_target)) {
    this->user_target_ = saved_target;
    ESP_LOGCONFIG(TAG, "Restored user target temperature: %.1f", saved_target);
  }
  // Custom fan modes now live on the climate entity (ESPHome >= 2026.4)
  this->set_supported_custom_fan_modes({CUSTOM_FAN_LEVEL_2, CUSTOM_FAN_LEVEL_4});
  // establish communication
  this->start_handshake();
  // load initial sensor data from the unit
  this->getInitData();

  if (this->wifi_led_disabled_) {
    // Disable Wifi LED
    this->sendCmd(ToshibaCommandType::WIFI_LED, 128);
  }
}

/**
 * Detect RX timeout and send next command in the queue to the unit.
 */
void ToshibaClimateUart::process_command_queue_() {
  uint32_t now = millis();
  uint32_t cmdDelay = now - this->last_command_timestamp_;

  // when we have not processed message and timeout since last received byte has expired,
  // we likely won't receive any more data and there is nothing we can do with the message as it's
  // format is was not recognized by validate_message_ function.
  // Nothing to do - drop the message to free up communication and allow to send next command.
  if (now - this->last_rx_char_timestamp_ > RECEIVE_TIMEOUT) {
    this->rx_message_.clear();
  }

  // when there is no RX message and there is a command to send
  if (cmdDelay > COMMAND_DELAY && !this->command_queue_.empty() && this->rx_message_.empty()) {
    auto newCommand = this->command_queue_.front();
    if (newCommand.cmd == ToshibaCommandType::DELAY && cmdDelay < newCommand.delay) {
      // delay command did not finished yet
      return;
    }
    this->send_to_uart(this->command_queue_.front());
    this->command_queue_.erase(this->command_queue_.begin());
  }
}

/**
 * Handle received byte from UART
 */
void ToshibaClimateUart::handle_rx_byte_(uint8_t c) {
  this->rx_message_.push_back(c);
  if (!validate_message_()) {
    this->rx_message_.clear();
  } else {
    this->last_rx_char_timestamp_ = millis();
  }
}

void ToshibaClimateUart::loop() {
  while (available()) {
    uint8_t c;
    this->read_byte(&c);
    this->handle_rx_byte_(c);
  }
  this->process_command_queue_();
}

void ToshibaClimateUart::parseResponse(std::vector<uint8_t> rawData) {
  uint8_t length = rawData.size();
  ToshibaCommandType sensor;
  uint8_t value;

  switch (length) {
    case 15:  // response to requestData with the actual value of sensor/setting
      sensor = static_cast<ToshibaCommandType>(rawData[12]);
      value = rawData[13];
      break;
    case 16:  // probably ACK for issued command
      ESP_LOGD(TAG, "Received message with length: %d and value %s", length, hex_dump(rawData).c_str());
      return;
    case 17:  // response to requestData with the actual value of sensor/setting
      sensor = static_cast<ToshibaCommandType>(rawData[14]);
      value = rawData[15];
      break;
    default:
      ESP_LOGW(TAG, "Received unknown message with length: %d and value %s", length,
               hex_dump(rawData).c_str());
      return;
  }
  switch (sensor) {
    case ToshibaCommandType::TARGET_TEMP:
      ESP_LOGI(TAG, "Received target temp: %d", value);
      if (this->special_mode_ == SPECIAL_MODE::EIGHT_DEG) {
        // if special mode is EIGHT_DEG, shift the target temperature by SPECIAL_TEMP_OFFSET
        value -= SPECIAL_TEMP_OFFSET;

        ESP_LOGI(TAG, "Note: Special Mode \"%s\" is active, shifting target temp to %d", SPECIAL_MODE_EIGHT_DEG, value);
        this->target_temperature = value;
        break;
      }
      if (this->external_sensor_ == nullptr) {
        // no compensation possible: unit setpoint == user target
        this->target_temperature = value;
        this->unit_setpoint_sent_ = value;
        break;
      }
      if (this->unit_setpoint_sent_ >= 0 && value == this->unit_setpoint_sent_) {
        // echo of the (possibly compensated) setpoint we sent: keep the user's target
        if (!std::isnan(this->user_target_))
          this->target_temperature = this->user_target_;
        ESP_LOGD(TAG, "Unit setpoint %d (user target %.1f)", value, this->target_temperature);
      } else if (this->unit_setpoint_sent_ < 0 && !std::isnan(this->user_target_)) {
        // first read after boot: the unit may hold a compensated setpoint -> restore saved user target
        this->unit_setpoint_sent_ = value;
        this->target_temperature = this->user_target_;
        ESP_LOGI(TAG, "Boot: unit setpoint %d, restored user target %.1f", value, this->user_target_);
      } else {
        // setpoint changed on the unit itself (IR remote): treat it as the new user target
        ESP_LOGI(TAG, "Setpoint changed on the unit to %d, using it as new target", value);
        this->unit_setpoint_sent_ = value;
        this->target_temperature = value;
        this->save_user_target_(value);
      }
      break;

   case ToshibaCommandType::FAN: {
  ESP_LOGI(TAG, "Received FAN reply value: %d", value);

  FAN fan_value = static_cast<FAN>(value);

  switch (fan_value) {
    case FAN::FAN_AUTO:
      ESP_LOGI(TAG, "Received fan mode: AUTO");
      this->set_fan_mode_(CLIMATE_FAN_AUTO);
      break;
    case FAN::FAN_QUIET:
      ESP_LOGI(TAG, "Received fan mode: QUIET");
      this->set_fan_mode_(CLIMATE_FAN_QUIET);
      break;
    case FAN::FAN_LOW:
      ESP_LOGI(TAG, "Received fan mode: LOW");
      this->set_fan_mode_(CLIMATE_FAN_LOW);
      break;
    case FAN::FAN_MEDIUM:
      ESP_LOGI(TAG, "Received fan mode: MEDIUM");
      this->set_fan_mode_(CLIMATE_FAN_MEDIUM);
      break;
    case FAN::FAN_HIGH:
      ESP_LOGI(TAG, "Received fan mode: HIGH");
      this->set_fan_mode_(CLIMATE_FAN_HIGH);
      break;
    default: {
      auto fanMode = IntToCustomFanMode(fan_value);
      ESP_LOGI(TAG, "Received fan mode (custom): %s", fanMode.c_str());
      this->set_custom_fan_mode_(fanMode.c_str());
      break;
    }
  }
  break;
}

    
    
    case ToshibaCommandType::MODE: {
  auto mode = IntToClimateMode(static_cast<MODE>(value));
  if (static_cast<MODE>(value) == MODE::AUTO) {
    ESP_LOGI(TAG, "AUTO mode active: Inverter is running in native AUTO mode.");
  } else {
    ESP_LOGI(TAG, "Received AC mode: %s", climate_mode_to_string(mode));
  }
  if (this->power_state_ == STATE::ON) {
    this->mode = mode;
  }
  break;
}
    
    
   case ToshibaCommandType::ROOM_TEMP:
  ESP_LOGI(TAG, "Received room temp: %d °C", value);
  this->ac_room_temp_ = value;  // AC's own sensor, used for setpoint compensation
  if (this->external_sensor_ != nullptr && !std::isnan(this->external_sensor_->state)) {
    this->current_temperature = this->external_sensor_->state;
    ESP_LOGI(TAG, "Overriding room temp with external sensor value: %f °C", this->external_sensor_->state);
  } else {
    this->current_temperature = value;
  }
  break;
    
    case ToshibaCommandType::OUTDOOR_TEMP:
      if (outdoor_temp_sensor_ != nullptr) {
        ESP_LOGI(TAG, "Received outdoor temp: %d °C", (int8_t) value);
        outdoor_temp_sensor_->publish_state((int8_t) value);
      }
      break;
    case ToshibaCommandType::POWER_SEL: {
      auto pwr_level = IntToPowerLevel(static_cast<PWR_LEVEL>(value));
      ESP_LOGI(TAG, "Received power select: %d", value);
      if (pwr_select_ != nullptr) {
        pwr_select_->publish_state(pwr_level);
      }
      break;
    }
    case ToshibaCommandType::POWER_STATE: {
      auto climateState = static_cast<STATE>(value);
      ESP_LOGI(TAG, "Received AC unit power state: %s", climate_state_to_string(climateState));
      if (climateState == STATE::OFF) {
        // AC unit was just powered off, set mode to OFF
        this->mode = climate::CLIMATE_MODE_OFF;
      } else if (this->mode == climate::CLIMATE_MODE_OFF && climateState == STATE::ON) {
        // AC unit was just powered on, query unit for it's MODE
        this->requestData(ToshibaCommandType::MODE);
      }
      this->power_state_ = climateState;
      break;
    }
    case ToshibaCommandType::SPECIAL_MODE: {
      this->special_mode_ = static_cast<SPECIAL_MODE>(value);
      auto special_mode = IntToSpecialMode(this->special_mode_.value());
      ESP_LOGI(TAG, "Received special mode: %d", value);
      if (special_mode_select_ != nullptr) {
        special_mode_select_->publish_state(special_mode);
      }
      this->publish_state();
      break;
    }
    default:
      ESP_LOGW(TAG, "Unknown sensor: %d with value %d", sensor, value);
      break;
  }
  this->rx_message_.clear();  // message processed, clear buffer
  this->publish_state();      // publish current values to MQTT
}

void ToshibaClimateUart::dump_config() {
  ESP_LOGCONFIG(TAG, "ToshibaClimate:");
  LOG_CLIMATE("", "Thermostat", this);
  if (outdoor_temp_sensor_ != nullptr) {
    LOG_SENSOR("", "Outdoor Temp", this->outdoor_temp_sensor_);
  }
  if (pwr_select_ != nullptr) {
    LOG_SELECT("", "Power selector", this->pwr_select_);
  }
  if (special_mode_select_ != nullptr) {
    LOG_SELECT("", "Special mode selector", this->special_mode_select_);
  }
  ESP_LOGI(TAG, "Min Temp: %d", this->min_temp_);
  ESP_LOGCONFIG(TAG, "Setpoint compensation: %s", this->external_sensor_ != nullptr ? "enabled (external sensor)" : "disabled");
}

/**
 * Periodically request room and outdoor temperature.
 * It servers two purposes - updates data and is like "watchdog" because
 * some people reported that without communication, the unit might stop responding.
 */
 void ToshibaClimateUart::update() {
  ESP_LOGD(TAG, "Update: cur=%.2f, tgt=%.2f, fan=%d, mode=%d, time=%u",
           this->current_temperature,
           this->target_temperature,
           this->fan_mode,
           this->mode,
           this->reached_temp_time_);
  this->requestData(ToshibaCommandType::ROOM_TEMP);
  if (outdoor_temp_sensor_ != nullptr) {
    this->requestData(ToshibaCommandType::OUTDOOR_TEMP);
  }

  // --- Setpoint compensation (rate-limited) ---
  this->apply_setpoint_compensation_(false);

  // --- Fan speed adjustment logic (direction-aware) ---
  // "demand" = how far we still are from the target, in the direction that matters:
  //   HEAT: target - current   (positive = room still too cold)
  //   COOL: current - target   (positive = room still too warm)
  // When demand <= 0 the target is reached or overshot -> slow the fan down.
  constexpr float HIGH_FAN_DEMAND = 1.75;  // above this -> HIGH
  constexpr float MED_FAN_DEMAND = 0.75;   // above this -> MEDIUM
  constexpr float LOW_FAN_DEMAND = 0.0;    // above this -> LOW, otherwise QUIET

  bool is_heat = this->mode == climate::CLIMATE_MODE_HEAT;
  bool is_cool = this->mode == climate::CLIMATE_MODE_COOL;

  if (this->power_state_ != STATE::ON || !(is_heat || is_cool) || std::isnan(this->current_temperature) ||
      std::isnan(this->target_temperature)) {
    // Only manage the fan in HEAT/COOL with valid temperatures; leave the user's choice alone otherwise
    this->reached_temp_time_ = 0;
    return;
  }

  float demand = is_heat ? (this->target_temperature - this->current_temperature)
                         : (this->current_temperature - this->target_temperature);

  auto fan_rank = [](climate::ClimateFanMode m) -> int {
    switch (m) {
      case CLIMATE_FAN_QUIET: return 0;
      case CLIMATE_FAN_LOW: return 1;
      case CLIMATE_FAN_MEDIUM: return 2;
      case CLIMATE_FAN_HIGH: return 3;
      default: return -1;  // AUTO or custom level: treat as unknown
    }
  };

  climate::ClimateFanMode wanted;
  FAN wanted_cmd;
  if (demand > HIGH_FAN_DEMAND) {
    wanted = CLIMATE_FAN_HIGH;   wanted_cmd = FAN::FAN_HIGH;
  } else if (demand > MED_FAN_DEMAND) {
    wanted = CLIMATE_FAN_MEDIUM; wanted_cmd = FAN::FAN_MEDIUM;
  } else if (demand > LOW_FAN_DEMAND) {
    wanted = CLIMATE_FAN_LOW;    wanted_cmd = FAN::FAN_LOW;
  } else {
    wanted = CLIMATE_FAN_QUIET;  wanted_cmd = FAN::FAN_QUIET;
  }

  int cur_rank = this->fan_mode.has_value() ? fan_rank(*this->fan_mode) : -1;
  int want_rank = fan_rank(wanted);

  ESP_LOGD(TAG, "Fan logic: mode=%s cur=%.2f tgt=%.2f demand=%.2f fan_rank=%d wanted_rank=%d",
           is_heat ? "HEAT" : "COOL", this->current_temperature, this->target_temperature, demand, cur_rank,
           want_rank);

  if (want_rank == cur_rank) {
    this->reached_temp_time_ = 0;
    return;
  }

  if (want_rank > cur_rank) {
    // More demand: speed up immediately
    ESP_LOGI(TAG, "Demand %.2f -> raising fan (rank %d -> %d)", demand, cur_rank, want_rank);
    this->set_fan_mode_(wanted);
    this->sendCmd(ToshibaCommandType::FAN, static_cast<uint8_t>(wanted_cmd));
    this->reached_temp_time_ = 0;
    this->publish_state();
    return;
  }

  // Less demand: slow down only after fan_speed_delay seconds, to avoid flapping
  if (this->reached_temp_time_ == 0) {
    this->reached_temp_time_ = millis();
    ESP_LOGI(TAG, "Demand %.2f -> will lower fan in %u s", demand, (unsigned) this->fan_speed_delay_);
  } else if (millis() - this->reached_temp_time_ >= this->fan_speed_delay_ * 1000UL) {
    ESP_LOGI(TAG, "Demand %.2f -> lowering fan (rank %d -> %d)", demand, cur_rank, want_rank);
    this->set_fan_mode_(wanted);
    this->sendCmd(ToshibaCommandType::FAN, static_cast<uint8_t>(wanted_cmd));
    this->reached_temp_time_ = 0;
    this->publish_state();
  }
}

  void ToshibaClimateUart::control(const climate::ClimateCall &call) {
  if (call.get_mode().has_value()) {
    ClimateMode mode = *call.get_mode();
    ESP_LOGD(TAG, "Setting mode to %s", climate_mode_to_string(mode));

    ESP_LOGD(TAG, "Update: cur=%.2f, tgt=%.2f, fan=%d, time=%u", this->current_temperature, this->target_temperature, this->fan_mode, this->reached_temp_time_);
    // Handle AUTO/HEAT_COOL mode
    if (mode == climate::CLIMATE_MODE_HEAT_COOL) { // Use namespace or correct enum
      ESP_LOGI(TAG, "Setting AC mode to native AUTO (HEAT_COOL)");
      if (this->mode == climate::CLIMATE_MODE_OFF) { // Use correct enum
        this->sendCmd(ToshibaCommandType::POWER_STATE, static_cast<uint8_t>(STATE::ON));
      }
      this->sendCmd(ToshibaCommandType::MODE, static_cast<uint8_t>(MODE::AUTO)); // Use correct value
      this->mode = mode;
      // If you have an 'action' member, set it. If not, remove or implement correctly.
      // this->action = climate::CLIMATE_ACTION_OFF;
      this->publish_state();
      return;
    }

    if (this->mode == climate::CLIMATE_MODE_OFF && mode != climate::CLIMATE_MODE_OFF) {
      ESP_LOGD(TAG, "Setting AC unit power state to ON.");
      this->sendCmd(ToshibaCommandType::POWER_STATE, static_cast<uint8_t>(STATE::ON));
    }
    if (mode == climate::CLIMATE_MODE_OFF) {
      ESP_LOGD(TAG, "Setting AC unit power state to OFF.");
      this->sendCmd(ToshibaCommandType::POWER_STATE, static_cast<uint8_t>(STATE::OFF));
    } else {
      auto requestedMode = ClimateModeToInt(mode);
      this->sendCmd(ToshibaCommandType::MODE, static_cast<uint8_t>(requestedMode));
    }

    this->mode = mode;
  }
  


  if (call.get_target_temperature().has_value()) {
    auto target_temp = *call.get_target_temperature();
    uint8_t newTargetTemp = (uint8_t) target_temp;
    bool special_mode_changed = false;
    if (newTargetTemp >= MIN_TEMP_STANDARD && this->special_mode_ == SPECIAL_MODE::EIGHT_DEG) {
      // if target temp is above MIN_TEMP_STANDARD and special mode is EIGHT_DEG, change to Standard mode
      this->special_mode_ = SPECIAL_MODE::STANDARD;
      special_mode_changed = true;
      ESP_LOGD(TAG, "Changing to Standard Mode");
    } else if (newTargetTemp < MIN_TEMP_STANDARD && this->special_mode_ != SPECIAL_MODE::EIGHT_DEG) {
      // if target temp is below MIN_TEMP_STANDARD and special mode is not EIGHT_DEG, change to FrostGuard mode
      this->special_mode_ = SPECIAL_MODE::EIGHT_DEG;
      special_mode_changed = true;
      ESP_LOGD(TAG, "Changing to FrostGuard Mode");
    }
    if (special_mode_changed) {
      // send command to change special mode and update HA frontend
      this->sendCmd(ToshibaCommandType::SPECIAL_MODE, static_cast<uint8_t>(this->special_mode_.value()));
      special_mode_select_->publish_state(IntToSpecialMode(this->special_mode_.value()));
    }

    ESP_LOGD(TAG, "Setting target temp to %d", newTargetTemp);
    if (this->special_mode_ == SPECIAL_MODE::EIGHT_DEG) {
      newTargetTemp += SPECIAL_TEMP_OFFSET;
      ESP_LOGD(TAG, "Note: Special Mode \"%s\" active, shifting setpoint temp to %d", SPECIAL_MODE_EIGHT_DEG,
               newTargetTemp);
    }
    // set the target temperature from HA to Climate component
    this->target_temperature = target_temp;
    if (this->special_mode_ == SPECIAL_MODE::EIGHT_DEG || this->external_sensor_ == nullptr) {
      // send command to set the target temperature to the unit
      // (which will be shifted by SPECIAL_TEMP_OFFSET if special mode is active)
      this->sendCmd(ToshibaCommandType::TARGET_TEMP, newTargetTemp);
      this->unit_setpoint_sent_ = -1;
    } else {
      this->save_user_target_(target_temp);
      // compensated setpoint is sent at the end of control()
    }
  }

  if (call.get_fan_mode().has_value()) {
    auto fan_mode = *call.get_fan_mode();
    if (fan_mode == CLIMATE_FAN_AUTO) {
      ESP_LOGD(TAG, "Setting fan mode to %s", climate_fan_mode_to_string(fan_mode));
      this->set_fan_mode_(fan_mode);
      this->sendCmd(ToshibaCommandType::FAN, static_cast<uint8_t>(FAN::FAN_AUTO));
    } else if (fan_mode == CLIMATE_FAN_QUIET) {
      ESP_LOGD(TAG, "Setting fan mode to %s", climate_fan_mode_to_string(fan_mode));
      this->set_fan_mode_(fan_mode);
      this->sendCmd(ToshibaCommandType::FAN, static_cast<uint8_t>(FAN::FAN_QUIET));
    } else if (fan_mode == CLIMATE_FAN_LOW) {
      ESP_LOGD(TAG, "Setting fan mode to %s", climate_fan_mode_to_string(fan_mode));
      this->set_fan_mode_(fan_mode);
      this->sendCmd(ToshibaCommandType::FAN, static_cast<uint8_t>(FAN::FAN_LOW));
    } else if (fan_mode == CLIMATE_FAN_MEDIUM) {
      ESP_LOGD(TAG, "Setting fan mode to %s", climate_fan_mode_to_string(fan_mode));
      this->set_fan_mode_(fan_mode);
      this->sendCmd(ToshibaCommandType::FAN, static_cast<uint8_t>(FAN::FAN_MEDIUM));
    } else if (fan_mode == CLIMATE_FAN_HIGH) {
      ESP_LOGD(TAG, "Setting fan mode to %s", climate_fan_mode_to_string(fan_mode));
      this->set_fan_mode_(fan_mode);
      this->sendCmd(ToshibaCommandType::FAN, static_cast<uint8_t>(FAN::FAN_HIGH));
    }
  }

  if (call.has_custom_fan_mode()) {
    auto fan_mode = call.get_custom_fan_mode();
    auto payload = StringToFanLevel(std::string(fan_mode.c_str(), fan_mode.size()));
    if (payload.has_value()) {
      ESP_LOGD(TAG, "Setting fan mode to custom: %s", fan_mode.c_str());
      this->set_custom_fan_mode_(fan_mode);
      this->sendCmd(ToshibaCommandType::FAN, static_cast<uint8_t>(payload.value()));
    }
  }

  if (call.get_swing_mode().has_value()) {
    auto swing_mode = *call.get_swing_mode();
    auto function_value = ClimateSwingModeToInt(swing_mode);
    ESP_LOGD(TAG, "Setting swing mode to %s", climate_swing_mode_to_string(swing_mode));
    this->swing_mode = swing_mode;
    this->sendCmd(ToshibaCommandType::SWING, static_cast<uint8_t>(function_value));
  }

  // send (compensated) setpoint right away after a user change
  if (this->special_mode_ != SPECIAL_MODE::EIGHT_DEG && this->external_sensor_ != nullptr &&
      this->mode != climate::CLIMATE_MODE_OFF) {
    this->apply_setpoint_compensation_(true);
  }

  this->publish_state();
}

/**
 * Compensation is active in HEAT/COOL when both the AC sensor and the external sensor have values.
 */
bool ToshibaClimateUart::compensation_active_() {
  return this->external_sensor_ != nullptr && !std::isnan(this->external_sensor_->state) &&
         !std::isnan(this->ac_room_temp_) && this->special_mode_ != SPECIAL_MODE::EIGHT_DEG &&
         (this->mode == climate::CLIMATE_MODE_HEAT || this->mode == climate::CLIMATE_MODE_COOL);
}

/**
 * Setpoint to send to the unit. With compensation: target + (AC sensor - room sensor),
 * e.g. target 19, AC sensor 21, room 19.9 -> offset +1.1 -> unit setpoint 20.
 */
uint8_t ToshibaClimateUart::compute_unit_setpoint_() {
  float sp = this->target_temperature;
  if (this->compensation_active_()) {
    float offset = this->ac_room_temp_ - this->external_sensor_->state;
    if (offset > COMP_MAX_OFFSET) offset = COMP_MAX_OFFSET;
    if (offset < -COMP_MAX_OFFSET) offset = -COMP_MAX_OFFSET;
    sp += offset;
  }
  long rounded = lroundf(sp);
  if (rounded < MIN_TEMP_STANDARD) rounded = MIN_TEMP_STANDARD;
  if (rounded > MAX_TEMP) rounded = MAX_TEMP;
  return static_cast<uint8_t>(rounded);
}

void ToshibaClimateUart::apply_setpoint_compensation_(bool force) {
  if (this->external_sensor_ == nullptr || this->special_mode_ == SPECIAL_MODE::EIGHT_DEG ||
      this->mode == climate::CLIMATE_MODE_OFF || std::isnan(this->target_temperature))
    return;
  uint8_t sp = this->compute_unit_setpoint_();
  if (static_cast<int16_t>(sp) == this->unit_setpoint_sent_)
    return;
  uint32_t now = millis();
  if (!force && this->unit_setpoint_time_ != 0 && now - this->unit_setpoint_time_ < COMP_MIN_INTERVAL_MS)
    return;
  ESP_LOGI(TAG, "Setpoint compensation: user target %.1f, room %.2f, AC sensor %.0f -> unit setpoint %d",
           this->target_temperature, this->external_sensor_->state, this->ac_room_temp_, sp);
  this->sendCmd(ToshibaCommandType::TARGET_TEMP, sp);
  this->unit_setpoint_sent_ = sp;
  this->unit_setpoint_time_ = now;
}

void ToshibaClimateUart::save_user_target_(float t) {
  if (this->user_target_ == t)
    return;
  this->user_target_ = t;
  this->target_pref_.save(&t);
}

ClimateTraits ToshibaClimateUart::traits() {
  auto traits = climate::ClimateTraits();
  traits.set_supported_modes({climate::CLIMATE_MODE_OFF, climate::CLIMATE_MODE_HEAT_COOL, climate::CLIMATE_MODE_COOL,
                              climate::CLIMATE_MODE_HEAT, climate::CLIMATE_MODE_DRY, climate::CLIMATE_MODE_FAN_ONLY});
  if (this->horizontal_swing_) {
    traits.set_supported_swing_modes({climate::CLIMATE_SWING_OFF, climate::CLIMATE_SWING_VERTICAL,
                                      climate::CLIMATE_SWING_HORIZONTAL, climate::CLIMATE_SWING_BOTH});
  } else {
    traits.set_supported_swing_modes({climate::CLIMATE_SWING_OFF, climate::CLIMATE_SWING_VERTICAL});
  }
  traits.add_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_TEMPERATURE);

  // Toshiba AC has more FAN levels that standard climate component, we have to use custom.
  traits.add_supported_fan_mode(CLIMATE_FAN_AUTO);
  traits.add_supported_fan_mode(CLIMATE_FAN_QUIET);
  traits.add_supported_fan_mode(CLIMATE_FAN_LOW);
  traits.add_supported_fan_mode(CLIMATE_FAN_MEDIUM);
  traits.add_supported_fan_mode(CLIMATE_FAN_HIGH);

  traits.set_visual_temperature_step(1);
  traits.set_visual_min_temperature(this->min_temp_);
  traits.set_visual_max_temperature(MAX_TEMP);

  return traits;
}

void ToshibaClimateUart::on_set_pwr_level(const std::string &value) {
  ESP_LOGD(TAG, "Setting power level to %s", value.c_str());
  auto pwr_level = StringToPwrLevel(value);
  this->sendCmd(ToshibaCommandType::POWER_SEL, static_cast<uint8_t>(pwr_level.value()));
  pwr_select_->publish_state(value);
}

void ToshibaClimateUart::on_set_special_mode(const std::string &value) {
  auto new_special_mode = SpecialModeToInt(value);
  ESP_LOGD(TAG, "Setting special mode to %s", value.c_str());
  this->sendCmd(ToshibaCommandType::SPECIAL_MODE, static_cast<uint8_t>(new_special_mode.value()));
  special_mode_select_->publish_state(value);
  if (new_special_mode != this->special_mode_) {
    if (this->special_mode_ == SPECIAL_MODE::EIGHT_DEG && this->target_temperature < this->min_temp_) {
      // when switching from FrostGuard to Standard mode, set target temperature to default for Standard mode
      this->target_temperature = NORMAL_MODE_DEF_TEMP;
    }
    this->special_mode_ = new_special_mode;
    if (new_special_mode == SPECIAL_MODE::EIGHT_DEG && this->target_temperature >= this->min_temp_) {
      // when switching from Standard to FrostGuard mode, set target temperature to default for FrostGuard mode
      this->target_temperature = SPECIAL_MODE_EIGHT_DEG_DEF_TEMP;
    }
    // update Climate component in HA with new target temperature
    this->publish_state();
  }
}

void ToshibaPwrModeSelect::control(const std::string &value) { parent_->on_set_pwr_level(value); }
void ToshibaSpecialModeSelect::control(const std::string &value) { parent_->on_set_special_mode(value); }

/**
 * Scan all statuses from 128 to 255 in order to find unknown features.
 */
void ToshibaClimateUart::scan() {
  ESP_LOGI(TAG, "Scan started.");
  for (uint8_t i = 128; i < 255; i++) {
    this->requestData(static_cast<ToshibaCommandType>(i));
  }
}

}  // namespace toshiba_suzumi
}  // namespace esphome
