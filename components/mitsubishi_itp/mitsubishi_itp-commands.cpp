#include "mitsubishi_itp.h"

namespace esphome {
namespace mitsubishi_itp {

// Remembers what a call before the first settings report asks for. A setpoint that's the same as before only counts in a
// call with a mode: Home Assistant always sends both, and the other one is just what we remembered, maybe older than what
// was set at the wall.
void MitsubishiUART::hold_early_call_(const climate::ClimateCall &call, float old_heat_setpoint,
                                      float old_cool_setpoint) {
  const auto asked = [&call](const optional<float> &in_call, float old_setpoint, float setpoint) {
    const bool changed = setpoint != old_setpoint && !(std::isnan(setpoint) && std::isnan(old_setpoint));
    return changed || (in_call.has_value() && call.get_mode().has_value());
  };
  if (asked(call.get_target_temperature_low(), old_heat_setpoint, heat_setpoint_)) {
    early_heat_setpoint_ = {heat_setpoint_, millis()};
  }
  if (asked(call.get_target_temperature_high(), old_cool_setpoint, cool_setpoint_)) {
    early_cool_setpoint_ = {cool_setpoint_, millis()};
  }
  if (call.get_mode().has_value()) {
    early_mode_ = {call.get_mode().value(), millis()};
  }
}

// Called with the first settings report, once that has been taken over
void MitsubishiUART::send_early_call_(const SettingsGetResponsePacket &report) {
  const auto still_wanted = [](const auto &early) {
    return millis() - early.asked_at <= EARLY_MAX_AGE_MS ? early.value : decltype(early.value){};
  };
  const optional<float> heat = still_wanted(early_heat_setpoint_);
  const optional<float> cool = still_wanted(early_cool_setpoint_);
  const optional<climate::ClimateMode> early_mode = still_wanted(early_mode_);
  early_heat_setpoint_ = {};
  early_cool_setpoint_ = {};
  early_mode_ = {};
  const optional<ClimateState> before_early_call = before_early_call_;
  before_early_call_ = {};

  if (early_mode.has_value()) {
    // The report is about a heat pump that was in HEAT_COOL. In case it doesn't take this call, go on from there.
    const uint8_t base_mode = report.get_mode() & 0x07;
    if (before_early_call.has_value() && before_early_call->mode == climate::CLIMATE_MODE_HEAT_COOL &&
        report.get_power() && (base_mode == 0x01 || base_mode == 0x03)) {
      ClimateState before = *before_early_call;
      (base_mode == 0x01 ? before.heat_setpoint : before.cool_setpoint) = report.get_target_temp();
      show_climate_state_(before);
    }
    climate::ClimateCall call = make_call();
    call.set_mode(*early_mode);
    if (heat.has_value()) {
      call.set_target_temperature_low(*heat);
    }
    if (cool.has_value()) {
      call.set_target_temperature_high(*cool);
    }
    control(call);
    return;
  }

  // Without a mode, put back only the setpoint the report has just replaced: the one of the heat pump's own mode. Send
  // only that too. Power and mode aren't ours to decide here, and the room temperature HEAT_COOL would need isn't known.
  float target = NAN;
  switch (report.get_mode()) {
    case 0x01:  // Heat
    case 0x09:  // i-See Heat
    case 0x21:  // Auto-Heat
      if (heat.has_value() && *heat != heat_setpoint_) {
        target = *heat;
        set_heat_setpoint(target);
        if (thermostat_) {
          thermostat_->set_heat_setpoint(target);
        }
      }
      break;
    case 0x02:  // Dry
    case 0x0A:  // i-See Dry
    case 0x03:  // Cool
    case 0x0B:  // i-See Cool
    case 0x23:  // Auto-Cool
      if (cool.has_value() && *cool != cool_setpoint_) {
        target = *cool;
        set_cool_setpoint(target);
        if (thermostat_) {
          thermostat_->set_cooldry_setpoint(target);
        }
      }
      break;
    default:
      break;
  }
  if (std::isnan(target)) {
    return;
  }
  publish_on_update_ = true;
  if (report.get_power()) {
    ClimateCommand cmd = ClimateCommand();
    cmd.target_temperature_degC(target);
    heatpump_.send_command(cmd);
    climate_command_at_ = millis();
  }
}

bool MitsubishiUART::HeatPumpSettings::matches(const SettingsGetResponsePacket &report) const {
  // The i-See (0x09-0x0B) and Kumo (0x21, 0x23) variants of a mode share its low bits
  return power == (report.get_power() != 0) && (!mode.has_value() || (*mode & 0x07) == (report.get_mode() & 0x07)) &&
         (!target_temperature.has_value() || is_same_half_degree(*target_temperature, report.get_target_temp()));
}

// Called once a call is shown, before its command is sent
void MitsubishiUART::remember_call_(const ClimateState &before, const HeatPumpSettings &asked) {
  const optional<SettingsGetResponsePacket> report =
      itp_sys_state_.check_heatpump_cache<SettingsGetResponsePacket>(UINT32_MAX);
  if (!report.has_value()) {
    return;
  }

  // Settled by now? A command that didn't change anything at the heat pump never gets a report of its own. With more than
  // one open call the report may still be from before them all.
  if (open_calls_.has_value()) {
    const bool report_is_new = open_calls_->calls.size() == 1 || !climate_command_at_.has_value() ||
                               millis() - *climate_command_at_ >= CLIMATE_COMMAND_SETTLE_MS;
    if ((report_is_new && open_calls_->calls.back().asked.matches(*report)) ||
        (open_calls_->undone_at.has_value() && !may_be_late_())) {
      open_calls_ = {};
    }
  }

  if (!open_calls_.has_value()) {
    open_calls_ = OpenCalls{};
    open_calls_->before = before;
    open_calls_->reported.power = report->get_power() != 0;
    open_calls_->reported.mode = report->get_mode();
    open_calls_->reported.target_temperature = report->get_target_temp();
  }
  open_calls_->heat_cool |=
      before.mode == climate::CLIMATE_MODE_HEAT_COOL || mode == climate::CLIMATE_MODE_HEAT_COOL;
  open_calls_->undone_at = {};
  open_calls_->under_way_since = {};

  SentCall call{};
  call.wanted.mode = mode;
  call.wanted.heat_setpoint = heat_setpoint_;
  call.wanted.cool_setpoint = cool_setpoint_;
  call.asked = asked;
  if (open_calls_->calls.size() >= MAX_OPEN_CALLS) {
    open_calls_->calls.erase(open_calls_->calls.begin());
  }
  open_calls_->calls.push_back(call);
  climate_command_at_ = millis();
}

// Our own changeover changes what the heat pump reports, but not what we show
void MitsubishiUART::remember_changeover_(const uint8_t mode_byte, const float target_temperature) {
  ClimateState shown{};
  shown.mode = mode;
  shown.heat_setpoint = heat_setpoint_;
  shown.cool_setpoint = cool_setpoint_;
  HeatPumpSettings asked{};
  asked.power = true;
  asked.mode = mode_byte;
  asked.target_temperature = target_temperature;
  remember_call_(shown, asked);
}

// Returns the state to go on from when the report shows that calls weren't taken, or that the last one was after all.
optional<MitsubishiUART::ClimateState> MitsubishiUART::call_outcome_(const SettingsGetResponsePacket &report) {
  if (!open_calls_.has_value()) {
    return {};
  }
  std::vector<SentCall> &calls = open_calls_->calls;

  if (calls.back().asked.matches(report)) {
    // Taken. If we'd already gone back, show it again.
    optional<ClimateState> state;
    if (may_be_late_()) {
      state = calls.back().wanted;
    }
    open_calls_ = {};
    return state;
  }

  // Has the heat pump got as far as an earlier call? The rest may still follow.
  for (size_t i = calls.size() - 1; i-- > 0;) {
    if (calls[i].asked.matches(report)) {
      open_calls_->before = calls[i].wanted;
      open_calls_->reported = calls[i].asked;
      calls.erase(calls.begin(), calls.begin() + i + 1);
      open_calls_->undone_at = {};
      if (open_calls_->heat_cool) {
        open_calls_->under_way_since = millis();
      }
      return {};
    }
  }

  if (open_calls_->reported.matches(report) && open_calls_->heat_cool) {
    // Nothing has changed at the heat pump. Either it didn't take the command, or something else made it report before
    // the command got through.
    if (open_calls_->undone_at.has_value()) {
      return {};
    }
    open_calls_->undone_at = millis();
    open_calls_->under_way_since = {};
    return open_calls_->before;
  }

  // Someone else has set the heat pump, or it's a plain call that wasn't taken
  open_calls_ = {};
  return {};
}

void MitsubishiUART::show_climate_state_(const ClimateState &state) {
  if (!std::isnan(state.heat_setpoint)) {
    set_heat_setpoint(state.heat_setpoint);
  }
  if (!std::isnan(state.cool_setpoint)) {
    set_cool_setpoint(state.cool_setpoint);
  }
  set_mode(state.mode);
  tell_thermostat_climate_state_();
  publish_on_update_ = true;
}

void MitsubishiUART::tell_thermostat_climate_state_() {
  if (thermostat_) {
    thermostat_->set_heat_setpoint(heat_setpoint_);
    thermostat_->set_cooldry_setpoint(cool_setpoint_);
    thermostat_->set_auto_mode(mode == climate::CLIMATE_MODE_HEAT_COOL ? 0x01 : 0x00);
  }
}

// Called to instruct a change of the climate controls
void MitsubishiUART::control(const climate::ClimateCall &call) {
  ClimateCommand cmd = ClimateCommand();

  // Apply fan settings
  // Prioritize a custom fan mode if it's set.
  if (call.has_custom_fan_mode()) {
    if (call.get_custom_fan_mode() == FAN_MODE_VERYHIGH) {
      set_custom_fan_mode_(FAN_MODE_VERYHIGH);
      cmd.fan_speed(SettingsSetRequestPacket::FAN_4);
    }
  } else if (call.get_fan_mode().has_value()) {
    switch (call.get_fan_mode().value()) {
      case climate::CLIMATE_FAN_QUIET:
        set_fan_mode_(climate::CLIMATE_FAN_QUIET);
        cmd.fan_speed(SettingsSetRequestPacket::FAN_QUIET);
        break;
      case climate::CLIMATE_FAN_LOW:
        set_fan_mode_(climate::CLIMATE_FAN_LOW);
        cmd.fan_speed(SettingsSetRequestPacket::FAN_1);
        break;
      case climate::CLIMATE_FAN_MEDIUM:
        set_fan_mode_(climate::CLIMATE_FAN_MEDIUM);
        cmd.fan_speed(SettingsSetRequestPacket::FAN_2);
        break;
      case climate::CLIMATE_FAN_HIGH:
        set_fan_mode_(climate::CLIMATE_FAN_HIGH);
        cmd.fan_speed(SettingsSetRequestPacket::FAN_3);
        break;
      case climate::CLIMATE_FAN_AUTO:
        set_fan_mode_(climate::CLIMATE_FAN_AUTO);
        cmd.fan_speed(SettingsSetRequestPacket::FAN_AUTO);
        break;
      default:
        ESP_LOGW(TAG, "Unhandled fan mode %i!", call.get_fan_mode().value());
        break;
    }
  }

  // Target Temperature

  // Home Assistant tends to send both low and high targets even if only one has changed, so we need to track which
  // changed to know which one to keep if they're too close
  bool low_changed = false;
  bool high_changed = false;
  const ClimateState before{mode, heat_setpoint_, cool_setpoint_};

  // Set the low/high target temperatures
  if (call.get_target_temperature_low().has_value()) {
    low_changed = call.get_target_temperature_low().value() != heat_setpoint_;
    set_heat_setpoint(call.get_target_temperature_low().value());
    if (thermostat_) {
      thermostat_->set_heat_setpoint(heat_setpoint_);
    }
  }

  if (call.get_target_temperature_high().has_value()) {
    high_changed = call.get_target_temperature_high().value() != cool_setpoint_;
    set_cool_setpoint(call.get_target_temperature_high().value());
    if (thermostat_) {
      thermostat_->set_cooldry_setpoint(cool_setpoint_);
    }
  }

  // Only HEAT_COOL uses both setpoints, so only it keeps them apart. Without an enhanced MHK2, MITP's own changeover
  // (CurrentTempGetResponsePacket handler) switches at each setpoint, so the gap is its deadband. Other modes store
  // both as sent, even equal or inverted, like ESPHome's thermostat. `mode` is still the mode before this call here.
  const climate::ClimateMode new_mode = call.get_mode().has_value() ? call.get_mode().value() : mode;
  if (new_mode == climate::CLIMATE_MODE_HEAT_COOL &&
      cool_setpoint_ - heat_setpoint_ < MITP_HEAT_COOL_MIN_SETPOINT_GAP) {
    separate_heat_cool_setpoints_(heat_cool_keeps_high_setpoint_(mode, low_changed, high_changed));
  }

  // Mode

  if (call.get_mode().has_value()) {
    set_mode(call.get_mode().value());

    // Tell thermostat if we're in auto mode or not
    if (mode == climate::CLIMATE_MODE_HEAT_COOL) {
      if (thermostat_) {
        thermostat_->set_auto_mode(0x01);  // 0x01 for now (is 0x02 the other of heat vs cool?)
      }
    } else {
      if (thermostat_) {
        thermostat_->set_auto_mode(0x00);
      }
    }
  }

  /* Based on our mode (just updated above), send the appropriate command.
     Because we're tracking two targets now, any mode change potentially requires
     a target command in case the underlying mode switched on the heat pump. Set point
     changes only *require* a mode command in some HEAT_COOL circumstances, but for consistency
     since the command may or may not have also contained a mode switch, we'll set mode
     every time.
  */

  // Until the first settings report `mode` is only a guess (OFF by default, or a restored HEAT_COOL), and that report
  // overwrites both mode and setpoint. So only send the fan now, and the rest after the report: send_early_call_().
  const bool settings_reported =
      itp_sys_state_.check_heatpump_cache<SettingsGetResponsePacket>(UINT32_MAX).has_value();
  if (!settings_reported) {
    if (!before_early_call_.has_value()) {
      before_early_call_ = before;
    }
    hold_early_call_(call, before.heat_setpoint, before.cool_setpoint);
  }

  // Without a mode in the call, leave the heat pump's power alone if it's off. The mode decides which setpoint to send,
  // so that leaves the fan.
  if (!settings_reported || (!call.get_mode().has_value() && mode == climate::CLIMATE_MODE_OFF)) {
    if (call.has_custom_fan_mode() || call.get_fan_mode().has_value()) {
      heatpump_.send_command(cmd);
    }
    do_publish_();
    return;
  }

  HeatPumpSettings asked{.power = mode != climate::CLIMATE_MODE_OFF};
  const auto ask = [&](const SettingsSetRequestPacket::ModeByte mode_byte, const float target_temperature) {
    asked.mode = mode_byte;
    cmd.power(true).mode(mode_byte);
    if (!std::isnan(target_temperature)) {
      asked.target_temperature = target_temperature;
      cmd.target_temperature_degC(target_temperature);
    }
  };

  switch (mode) {
    case climate::CLIMATE_MODE_HEAT_COOL:
      // If we've just changed to (or already were in) HEAT_COOL and the
      // current_temperature calls for immediate action, do that.
      if (current_temperature >= cool_setpoint_) {
        ask(SettingsSetRequestPacket::MODE_BYTE_COOL, cool_setpoint_);
      } else if (current_temperature <= heat_setpoint_) {
        ask(SettingsSetRequestPacket::MODE_BYTE_HEAT, heat_setpoint_);
      } else {
        // Current temperature is somewhere in between setpoints so current heat
        // pump mode (and therefore target) is undefined

        // If it's currently on heat or cool, just reiterate the current mode
        // and pass on the appropriate (maybe just updated) target. NOTE: This could potentially
        // read a value from an "OFF" heatpump since it retains its mode, and it would resume
        // in whatever mode it was last in rather than using the midpoint.
        if (itp_sys_state_.is_heatpump_on_cool()){
          ask(SettingsSetRequestPacket::MODE_BYTE_COOL, cool_setpoint_);
        } else if (itp_sys_state_.is_heatpump_on_heat()) {
          ask(SettingsSetRequestPacket::MODE_BYTE_HEAT, heat_setpoint_);
        } else {
          // Otherwise set the mode and target based on the midpoint
          const float target_temperature_midpoint = (heat_setpoint_ + cool_setpoint_)/2;
          if (current_temperature >= target_temperature_midpoint) {
            ask(SettingsSetRequestPacket::MODE_BYTE_COOL, cool_setpoint_);
          } else {
            ask(SettingsSetRequestPacket::MODE_BYTE_HEAT, heat_setpoint_);
          }
        }
      }
      break;
    case climate::CLIMATE_MODE_COOL:
      ask(SettingsSetRequestPacket::MODE_BYTE_COOL, cool_setpoint_);
      break;
    case climate::CLIMATE_MODE_HEAT:
      ask(SettingsSetRequestPacket::MODE_BYTE_HEAT, heat_setpoint_);
      break;
    case climate::CLIMATE_MODE_FAN_ONLY:
      ask(SettingsSetRequestPacket::MODE_BYTE_FAN, NAN);
      // Don't change target as its a noop in this mode
      break;
    case climate::CLIMATE_MODE_DRY:
      ask(SettingsSetRequestPacket::MODE_BYTE_DRY, cool_setpoint_);
      break;
    case climate::CLIMATE_MODE_OFF:
    default:
      cmd.power(false);
      break;
  }

  remember_call_(before, asked);

  // We're assuming that every climate call *does* make some change worth sending to the heat pump
  heatpump_.send_command(cmd);

  // Publish state and any sensor changes (shouldn't be any a result of this function, but
  // since they lazy-publish, no harm in trying)
  do_publish_();
}

void MitsubishiUART::separate_heat_cool_setpoints_(const bool keep_high) {
  if (keep_high) {
    ITP_LOGW(TAG, "HEAT_COOL setpoints must be %.1f°C apart: keeping high %.1f, moving low %.1f -> %.1f",
             MITP_HEAT_COOL_MIN_SETPOINT_GAP, cool_setpoint_, heat_setpoint_,
             cool_setpoint_ - MITP_HEAT_COOL_MIN_SETPOINT_GAP);
    set_heat_setpoint(cool_setpoint_ - MITP_HEAT_COOL_MIN_SETPOINT_GAP);
    if (thermostat_) {
      thermostat_->set_heat_setpoint(heat_setpoint_);
    }
  } else {
    ITP_LOGW(TAG, "HEAT_COOL setpoints must be %.1f°C apart: keeping low %.1f, moving high %.1f -> %.1f",
             MITP_HEAT_COOL_MIN_SETPOINT_GAP, heat_setpoint_, cool_setpoint_,
             heat_setpoint_ + MITP_HEAT_COOL_MIN_SETPOINT_GAP);
    set_cool_setpoint(heat_setpoint_ + MITP_HEAT_COOL_MIN_SETPOINT_GAP);
    if (thermostat_) {
      thermostat_->set_cooldry_setpoint(cool_setpoint_);
    }
  }
}

bool MitsubishiUART::are_setpoints_unstable_() const {
  // Counted in half degrees, like the reports
  return std::round(cool_setpoint_ * 2.0f) - std::round(heat_setpoint_ * 2.0f) <
         MITP_HEAT_COOL_UNSTABLE_SETPOINT_GAP * 2.0f;
}

bool MitsubishiUART::heat_cool_keeps_high_setpoint_(const climate::ClimateMode prev_mode, const bool low_changed,
                                                    const bool high_changed) {
  // If the call changed just one setpoint (e.g. dragging one handle of Home Assistant's HEAT_COOL card), keep it.
  if (low_changed != high_changed) {
    return high_changed;
  }

  // Switching into HEAT_COOL: keep the setpoint the previous mode was using, so entering HEAT_COOL doesn't move the
  // target the heat pump was just working towards. (ESPHome's thermostat does the same, but only checks for COOL.)
  switch (prev_mode) {
    case climate::CLIMATE_MODE_HEAT:
      return false;
    case climate::CLIMATE_MODE_COOL:
    case climate::CLIMATE_MODE_DRY:
      return true;
    case climate::CLIMATE_MODE_OFF:
    case climate::CLIMATE_MODE_FAN_ONLY:
      // Neither setpoint is in use, so keep the one for the heat pump's last reported mode. When the unit is off, its
      // settings report still holds the mode it last ran in. In fan mode it reports fan instead, so coming from
      // FAN_ONLY this only helps if the unit hasn't reported since switching to fan. is_heatpump_on_heat/cool() don't
      // recognize dry or the i-See/Kumo variants yet, so those fall through to the previous behavior.
      if (itp_sys_state_.is_heatpump_on_heat()) {
        return false;
      }
      if (itp_sys_state_.is_heatpump_on_cool()) {
        return true;
      }
      break;
    default:
      // Already in HEAT_COOL (or an unknown mode): fall through to the previous behavior
      break;
  }

  // Previous behavior: keep the high setpoint if it changed (so also when both changed), otherwise keep the low one.
  return high_changed;
}

bool MitsubishiUART::select_vane_position(const std::string &state) {
  ClimateCommand cmd = ClimateCommand();

  // NOTE: Annoyed that C++ doesn't have switches for strings, but since this is going to be called
  // infrequently, this is probably a better solution than over-optimizing via maps or something

  if (state == "Auto") {
    cmd.vane(SettingsSetRequestPacket::VANE_AUTO);
  } else if (state == "1") {
    cmd.vane(SettingsSetRequestPacket::VANE_1);
  } else if (state == "2") {
    cmd.vane(SettingsSetRequestPacket::VANE_2);
  } else if (state == "3") {
    cmd.vane(SettingsSetRequestPacket::VANE_3);
  } else if (state == "4") {
    cmd.vane(SettingsSetRequestPacket::VANE_4);
  } else if (state == "5") {
    cmd.vane(SettingsSetRequestPacket::VANE_5);
  } else if (state == "Swing") {
    cmd.vane(SettingsSetRequestPacket::VANE_SWING);
  } else {
    ESP_LOGW(TAG, "Unknown vane position %s", state.c_str());
    return false;
  }

  heatpump_.send_command(cmd);

  return true;
}

bool MitsubishiUART::select_horizontal_vane_position(const std::string &state) {
  ClimateCommand cmd = ClimateCommand();

  // NOTE: Annoyed that C++ doesn't have switches for strings, but since this is going to be called
  // infrequently, this is probably a better solution than over-optimizing via maps or something

  if (state == "Auto") {
    cmd.horizontal_vane(SettingsSetRequestPacket::HV_AUTO);
  } else if (state == "<<") {
    cmd.horizontal_vane(SettingsSetRequestPacket::HV_LEFT_FULL);
  } else if (state == "<") {
    cmd.horizontal_vane(SettingsSetRequestPacket::HV_LEFT);
  } else if (state == "|") {
    cmd.horizontal_vane(SettingsSetRequestPacket::HV_CENTER);
  } else if (state == ">") {
    cmd.horizontal_vane(SettingsSetRequestPacket::HV_RIGHT);
  } else if (state == ">>") {
    cmd.horizontal_vane(SettingsSetRequestPacket::HV_RIGHT_FULL);
  } else if (state == "<>") {
    cmd.horizontal_vane(SettingsSetRequestPacket::HV_SPLIT);
  } else if (state == "Swing") {
    cmd.horizontal_vane(SettingsSetRequestPacket::HV_SWING);
  } else {
    ESP_LOGW(TAG, "Unknown horizontal vane position %s", state.c_str());
    return false;
  }

  heatpump_.send_command(cmd);

  return true;
}

}  // namespace mitsubishi_itp
}  // namespace esphome
