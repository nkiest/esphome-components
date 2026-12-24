#include "mitsubishi_itp.h"

namespace esphome {
namespace mitsubishi_itp {

// Packet Receivers
void MitsubishiUART::receive_packet(const Packet &packet) {
  ESP_LOGI(TAG, "Generic unhandled packet type %x received.", packet.get_packet_type());
  ESP_LOGD(TAG, "%s", packet.to_string().c_str());
}

void MitsubishiUART::receive_packet(const CapabilitiesResponsePacket &packet) {
  ESP_LOGV(TAG, "Processing %s", packet.to_string().c_str());
  ESP_LOGI(TAG, "Received heat pump identification packet.");
}

void MitsubishiUART::receive_packet(const SettingsGetResponsePacket &packet) {
  ESP_LOGV(TAG, "Processing %s", packet.to_string().c_str());

  float packet_temp = packet.get_target_temp();
  const optional<ClimateState> call_outcome = call_outcome_(packet);

  // Mode
  const climate::ClimateMode old_mode = mode;
  if (packet.get_power()) {
    switch (packet.get_mode()) {
      case 0x01:
      case 0x09:  // i-see
      case 0x21:  // unsure when 0x21 or 0x23 would ever be sent, as they seem to be Kumo exclusive, but let's handle
                  // them anyways.
        if (mode != climate::CLIMATE_MODE_HEAT_COOL) {
         set_mode(climate::CLIMATE_MODE_HEAT);
        }
        break;
      case 0x02:
      case 0x0A:  // i-see
        set_mode(climate::CLIMATE_MODE_DRY);
        break;
      case 0x03:
      case 0x0B:  // i-see
      case 0x23:  // unsure when 0x21 or 0x23 would ever be sent, as they seem to be Kumo exclusive, but let's handle
                  // them anyways.
        if (mode != climate::CLIMATE_MODE_HEAT_COOL) {
          set_mode(climate::CLIMATE_MODE_COOL);
        }
        break;
      case 0x07:
        set_mode(climate::CLIMATE_MODE_FAN_ONLY);
        break;
      case 0x08:  // Auto
        // Override built-in auto with HEAT_COOL
        set_mode(climate::CLIMATE_MODE_HEAT_COOL);
        break;
      default:
        set_mode(climate::CLIMATE_MODE_OFF);
    }
  } else {
    set_mode(climate::CLIMATE_MODE_OFF);
  }

  if (old_mode != mode) {
    // If the mode has changed, mark for publishing recalculate action
    publish_on_update_ = true;
    update_action_();
    // Tell thermostat if we're in auto mode or not, as for a mode from Home Assistant
    if (thermostat_) {
      thermostat_->set_auto_mode(mode == climate::CLIMATE_MODE_HEAT_COOL ? 0x01 : 0x00);
    }
  }

  if (call_outcome.has_value()) {
    show_climate_state_(*call_outcome);
  }

  // Temperature
  switch (packet.get_mode()) {
    case 0x02:  // Dry
    case 0x0A:  // i-See Dry
    case 0x03:  // Cool
    case 0x0B:  // i-See Cool
    case 0x23:  // Auto-Cool (not sure this will ever be returned outside Kumo)
      if (cool_setpoint_ != packet_temp) {
        set_cool_setpoint(packet_temp);
        if (thermostat_) {
          thermostat_->set_cooldry_setpoint(cool_setpoint_);
        }
        publish_on_update_ = true;
      }
      break;
    case 0x01:  // Heat
    case 0x09:  // i-See Heat
    case 0x21:  // Auto-Heat (not sure this will ever be returned outside Kumo)
      if (heat_setpoint_ != packet_temp) {
        set_heat_setpoint(packet_temp);
        if (thermostat_) {
          thermostat_->set_heat_setpoint(heat_setpoint_);
        }
        publish_on_update_ = true;
      }
      break;
    case 0x07:  // Fan
                // Do nothing, setpoint for fan isn't really valid/tracked
    case 0x08:  // Auto
      // Do nothing, this mode is fleeting
      break;
    default:
      break;
  }

  if (open_calls_.has_value() && open_calls_->under_way_since.has_value()) {
    show_climate_state_(open_calls_->calls.back().wanted);
  }

  // Fan
  bool fan_changed = false;
  switch (packet.get_fan()) {
    case 0x00:
      fan_changed = set_fan_mode_(climate::CLIMATE_FAN_AUTO);
      break;
    case 0x01:
      fan_changed = set_fan_mode_(climate::CLIMATE_FAN_QUIET);
      break;
    case 0x02:
      fan_changed = set_fan_mode_(climate::CLIMATE_FAN_LOW);
      break;
    case 0x03:
      fan_changed = set_fan_mode_(climate::CLIMATE_FAN_MEDIUM);
      break;
    case 0x05:
      fan_changed = set_fan_mode_(climate::CLIMATE_FAN_HIGH);
      break;
    case 0x06:
      fan_changed = set_custom_fan_mode_(FAN_MODE_VERYHIGH);
      break;
  }

  publish_on_update_ |= fan_changed;

  send_early_call_(packet);
}

bool MitsubishiUART::thermostat_does_changeover_() const {
  // Use the presense of ThermostatStateUploadPacket as a proxy for an auto-capable thermostat being attached
  const auto age = itp_sys_state_.get_thermostat_cache_age<ThermostatStateUploadPacket>();
  return age && age < 900000;
}

void MitsubishiUART::receive_packet(const CurrentTempGetResponsePacket &packet) {
  ESP_LOGV(TAG, "Processing %s", packet.to_string().c_str());

  float packet_temp = packet.get_current_temp();

  // This will be the same as the remote temperature if we're using a remote sensor, otherwise the internal temp
  const float old_current_temperature = current_temperature;
  current_temperature = packet.get_current_temp();

  publish_on_update_ |= (old_current_temperature != current_temperature);

  if (mode == climate::CLIMATE_MODE_HEAT_COOL && !thermostat_does_changeover_()) {
    if (are_setpoints_unstable_()) {
      return;  // update() moves them apart
    }
    if (itp_sys_state_.is_heatpump_on_heat() && current_temperature >= cool_setpoint_) {
      ESP_LOGV(TAG, "No enhanced thermostat detected, changing over to COOL");
      // If we're on heat, but the temperature has hit the high-setpoint, switch to COOL
      ClimateCommand cmd = ClimateCommand();
      cmd.mode(itp_packet::SettingsSetRequestPacket::ModeByte::MODE_BYTE_COOL)
          .target_temperature_degC(cool_setpoint_);
      remember_changeover_(itp_packet::SettingsSetRequestPacket::ModeByte::MODE_BYTE_COOL, cool_setpoint_);
      heatpump_.send_command(cmd);
    } else if (itp_sys_state_.is_heatpump_on_cool() && current_temperature <= heat_setpoint_) {
      ESP_LOGV(TAG, "No enhanced thermostat detected, changing over to HEAT");
      // If we're on cool, but the temperature has hit the low-setpoint, switch to HEAT
      ClimateCommand cmd = ClimateCommand();
      cmd.mode(itp_packet::SettingsSetRequestPacket::ModeByte::MODE_BYTE_HEAT)
          .target_temperature_degC(heat_setpoint_);
      remember_changeover_(itp_packet::SettingsSetRequestPacket::ModeByte::MODE_BYTE_HEAT, heat_setpoint_);
      heatpump_.send_command(cmd);
    }
  }
}

void MitsubishiUART::receive_packet(const StatusGetResponsePacket &packet) {
  ESP_LOGV(TAG, "Processing %s", packet.to_string().c_str());

  // Update our local operating_ state
  set_operating(packet.get_operating());
}

void MitsubishiUART::update_action_() {
  const climate::ClimateAction old_action = action;

  // If mode is off, action is off
  if (mode == climate::CLIMATE_MODE_OFF) {
    action = climate::CLIMATE_ACTION_OFF;
  }
  // If mode is fan only, packet.getOperating() may be false, but the fan is running
  else if (mode == climate::CLIMATE_MODE_FAN_ONLY) {
    action = climate::CLIMATE_ACTION_FAN;
  }
  // If mode is anything other than off or fan, and the unit is operating, determine the action
  else if (operating_) {
    switch (mode) {
      case climate::CLIMATE_MODE_HEAT:
        action = climate::CLIMATE_ACTION_HEATING;
        break;
      case climate::CLIMATE_MODE_COOL:
        action = climate::CLIMATE_ACTION_COOLING;
        break;
      case climate::CLIMATE_MODE_DRY:
        action = climate::CLIMATE_ACTION_DRYING;
        break;
      case climate::CLIMATE_MODE_HEAT_COOL:
        if (itp_sys_state_.is_heatpump_on_cool()) {
          action = climate::CLIMATE_ACTION_COOLING;
        } else if (itp_sys_state_.is_heatpump_on_heat()) {
          action = climate::CLIMATE_ACTION_HEATING;
        }
        // This is a little wishy-washy because we have to assume that a GetSettingsResponse was cached
        // just before this to ensure the heat pump's state is correctly known, but it should either happen that way
        // or will be corrected within one update cycle
        break;
      default:
        ESP_LOGW(TAG, "Unhandled mode %i.", mode);
        break;
    }
  }
  // If we're not operating (but not off or in fan mode), we're idle
  // Should be relatively safe to fall through any unknown modes into showing IDLE
  else {
    action = climate::CLIMATE_ACTION_IDLE;
  }

  publish_on_update_ |= (old_action != action);
}

void MitsubishiUART::receive_packet(const RemoteTemperatureSetRequestPacket &packet) {
  ESP_LOGV(TAG, "Processing %s", packet.to_string().c_str());

  // Report the temperature only if the thermostat isn't requesting internal
  if (!packet.get_use_internal_temperature()) {
    float t = packet.get_remote_temperature();
    temperature_source_report(TEMPERATURE_SOURCE_THERMOSTAT, t);
  }
}

void MitsubishiUART::receive_packet(const ThermostatSensorStatusPacket &packet) {
  ESP_LOGV(TAG, "Processing %s", packet.to_string().c_str());

  if (!climate_traits_.has_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_HUMIDITY)) {
    return;
  }

  const uint8_t humidity = packet.get_indoor_humidity_percent();
  if (humidity == 0 || humidity > 100) {
    return;  // Not a usable reading
  }

  humidity_timestamp_ = millis();
  // Also true when current_humidity is NAN
  if (current_humidity != humidity) {
    current_humidity = humidity;
    publish_on_update_ = true;
  }
}

// Does the wall thermostat want something else than the setpoint held for the first settings report? Then it wins. If it
// only repeats ours (an MHK2 takes over a setpoint set elsewhere and reports it back), that one still has to be sent.
static bool is_other_setpoint(const optional<float> &early, float from_thermostat) {
  return early.has_value() && !is_same_half_degree(*early, from_thermostat);
}

// The thermostat's own command, on its way to the heat pump
void MitsubishiUART::receive_packet(const SettingsSetRequestPacket &packet) {
  if (packet.get_flags() & 0x03) {  // Power or mode
    early_mode_ = {};
  }
  if (packet.get_flags() & 0x04) {  // Target temperature
    if (is_other_setpoint(early_heat_setpoint_.value, packet.get_target_temp())) {
      early_heat_setpoint_ = {};
    }
    if (is_other_setpoint(early_cool_setpoint_.value, packet.get_target_temp())) {
      early_cool_setpoint_ = {};
    }
  }
}

// An enhanced thermostat takes over what we show, and may report it back only after we've had to undo the call. It's only
// an echo if all of it is.
bool MitsubishiUART::is_late_echo_(const ThermostatStateUploadPacket &packet) const {
  if (!may_be_late_()) {
    return false;
  }
  const ClimateState &wanted = open_calls_->calls.back().wanted;
  const auto is_echo = [this](const float from_thermostat, const float setpoint) {
    // The correction there and back doesn't always give the same value
    return is_same_half_degree(from_thermostat, thermostat_->mhk_fahrenheit_correction_is_on()
                                                    ? mhk_temp_from_actual(setpoint)
                                                    : setpoint);
  };
  const uint8_t flags = packet.get_flags();
  return (flags & 0x1C) != 0 &&
         (!(flags & 0x04) || (packet.get_auto_mode() > 0x00) == (wanted.mode == climate::CLIMATE_MODE_HEAT_COOL)) &&
         (!(flags & 0x08) || is_echo(packet.get_heat_setpoint(), wanted.heat_setpoint)) &&
         (!(flags & 0x10) || is_echo(packet.get_cool_setpoint(), wanted.cool_setpoint));
}

// Something else was chosen at the wall while calls are open, so don't undo that
void MitsubishiUART::thermostat_changes_mode_(const bool auto_mode) {
  if (before_early_call_.has_value() && !auto_mode && mode == climate::CLIMATE_MODE_HEAT_COOL) {
    before_early_call_ = {};
  }
  if (!open_calls_.has_value() || auto_mode == (mode == climate::CLIMATE_MODE_HEAT_COOL)) {
    return;
  }
  if (!auto_mode || open_calls_->undone_at.has_value()) {
    open_calls_ = {};
  } else if (open_calls_->reported.power) {
    open_calls_->before.mode = climate::CLIMATE_MODE_HEAT_COOL;
  }
}

void MitsubishiUART::thermostat_changes_setpoint_(float ClimateState::*setpoint, const float from_thermostat) {
  if (before_early_call_.has_value()) {
    (*before_early_call_).*setpoint = from_thermostat;
  }
  if (!open_calls_.has_value()) {
    return;
  }
  if (open_calls_->undone_at.has_value()) {
    open_calls_ = {};
    return;
  }
  open_calls_->before.*setpoint = from_thermostat;
  for (auto &call : open_calls_->calls) {
    call.wanted.*setpoint = from_thermostat;
  }
}

void MitsubishiUART::receive_packet(const ThermostatStateUploadPacket &packet) {
  if (is_late_echo_(packet)) {
    ESP_LOGD(TAG, "Ignoring thermostat state from a call the heat pump didn't take");
    tell_thermostat_climate_state_();  // The echo is already in what it's told next
    return;
  }

  if (packet.get_flags() & 0x04) {
    if (packet.get_auto_mode() > 0x00) {
      thermostat_changes_mode_(true);
      set_mode(climate::CLIMATE_MODE_HEAT_COOL);
      publish_on_update_ = true;
    } else {
      thermostat_changes_mode_(false);
      // If the MHK2 is turning auto off, assume we're back in the last reported mode
      const optional<SettingsGetResponsePacket> last_settings =
          itp_sys_state_.check_heatpump_cache<SettingsGetResponsePacket>(90000U);
      if (last_settings.has_value()) {
        if (last_settings->get_power()) {
          switch (last_settings->get_mode()) {
            case 0x02:  // Dry
            case 0x0A:  // i-See Dry
              set_mode(climate::CLIMATE_MODE_DRY);
              break;
            case 0x03:  // Cool
            case 0x0B:  // i-See Cool
            case 0x23:  // Auto-Cool (not sure this will ever be returned outside Kumo)
              set_mode(climate::CLIMATE_MODE_COOL);
              break;
            case 0x01:  // Heat
            case 0x09:  // i-See Heat
            case 0x21:  // Auto-Heat (not sure this will ever be returned outside Kumo)
              set_mode(climate::CLIMATE_MODE_HEAT);
              break;
            case 0x07:  // Fan
              set_mode(climate::CLIMATE_MODE_FAN_ONLY);
              break;
            case 0x08:  // Auto
              // Do nothing, this mode is fleeting
              break;
            default:
              set_mode(climate::CLIMATE_MODE_OFF);
              break;
          }
        } else {
          // Power is off, mode is OFF
          set_mode(climate::CLIMATE_MODE_OFF);
        }

      } else {
        // We have no idea what state the heat pump is in (it hasn't reported in 90+ seconds), just report state as off.
        set_mode(climate::CLIMATE_MODE_OFF);
      }
      publish_on_update_ = true;
    }
  }
  if (packet.get_flags() & 0x08) {
    float new_low = thermostat_->mhk_fahrenheit_correction_is_on() ? mhk_temp_to_actual(packet.get_heat_setpoint())
                                                                   : packet.get_heat_setpoint();
    if (thermostat_->mhk_fahrenheit_correction_is_on()) {
      ESP_LOGD(TAG, "StateUpload Fahrenheit Conversion %f -> %f", packet.get_heat_setpoint(),
               mhk_temp_to_actual(packet.get_heat_setpoint()));
    }
    if (is_other_setpoint(early_heat_setpoint_.value, new_low)) {
      early_heat_setpoint_ = {};
    }
    if (heat_setpoint_ != new_low) {
      if (!is_same_half_degree(heat_setpoint_, new_low)) {
        thermostat_changes_setpoint_(&ClimateState::heat_setpoint, new_low);
      }
      set_heat_setpoint(new_low);
      publish_on_update_ = true;
    }
  }
  if (packet.get_flags() & 0x10) {
    float new_high = thermostat_->mhk_fahrenheit_correction_is_on() ? mhk_temp_to_actual(packet.get_cool_setpoint())
                                                                    : packet.get_cool_setpoint();
    if (thermostat_->mhk_fahrenheit_correction_is_on()) {
      ESP_LOGD(TAG, "StateUpload Fahrenheit Conversion %f -> %f", packet.get_cool_setpoint(),
               mhk_temp_to_actual(packet.get_cool_setpoint()));
    }
    if (is_other_setpoint(early_cool_setpoint_.value, new_high)) {
      early_cool_setpoint_ = {};
    }
    if (cool_setpoint_ != new_high) {
      if (!is_same_half_degree(cool_setpoint_, new_high)) {
        thermostat_changes_setpoint_(&ClimateState::cool_setpoint, new_high);
      }
      set_cool_setpoint(new_high);
      publish_on_update_ = true;
    }
  }
}

}  // namespace mitsubishi_itp
}  // namespace esphome
