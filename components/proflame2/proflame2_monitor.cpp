// OEM-remote handling: SYNC and RELAY modes (docs/remote-monitor.md).
//
// Radio ownership, in priority order:
//   1. learn-mode (pairing)  — owns RX outright; we stay out of the way
//   2. pending/active TX     — drop RX, reinit the radio, let TX run
//   3. remote listener       — RX whenever the radio would otherwise be idle
//
// Classification, conflict policy and relay/lockout rules live in
// proflame2_sync.{h,cpp} (pure logic, host-tested). This file is the
// ESPHome glue.

#include "proflame2_cc1101.h"
#include "proflame2_climate.h"
#include "proflame2_entities.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome {
namespace proflame2 {

static const char *const TAG_MON = "proflame2.remote";

namespace {

// NVS blob: the remote's last-known state, so the first heartbeat after a
// reboot isn't misread as a fresh press. Keyed to the serial we listen for;
// a blob from a different remote/pairing is ignored.
struct RemoteStateBlob {
  static constexpr uint8_t kVersion = 1;
  uint8_t version;
  uint8_t cmd1;
  uint8_t cmd2;
  uint8_t reserved;
  uint32_t serial;
} __attribute__((packed));

const char *action_name(SyncAction a) {
  switch (a) {
    case SyncAction::kNone: return "none";
    case SyncAction::kAdopt: return "adopt";
    case SyncAction::kReassert: return "reassert";
    case SyncAction::kForward: return "forward";
    case SyncAction::kBlock: return "block";
  }
  return "unknown";
}

}  // namespace

// ---- identities -----------------------------------------------------------

WireState ProFlame2Component::local_wire_() const {
  FireplaceFields f;
  f.pilot_cpi = this->current_state_.pilot_cpi;
  f.light_level = this->current_state_.light_level;
  f.thermostat = this->current_state_.thermostat;
  f.power = this->current_state_.power;
  f.secondary_flame = this->current_state_.secondary_flame;
  f.fan_level = this->current_state_.fan_level;
  f.aux_power = this->current_state_.aux_power;
  f.flame_level = this->current_state_.flame_level;
  return WireState{f.cmd1(), f.cmd2()};
}

PairingIdentity ProFlame2Component::listen_identity_() const {
  if (this->is_relay_mode()) {
    return this->remote_id_;
  }
  PairingIdentity id;
  id.serial = this->serial_number_ & 0x00FFFFFFu;
  id.c1 = this->ecc_c1_;
  id.d1 = this->ecc_d1_;
  id.c2 = this->ecc_c2_;
  id.d2 = this->ecc_d2_;
  return id;
}

void ProFlame2Component::load_remote_identity_() {
  // Same blob layout + CRC as the TX identity, separate key.
  this->pref_remote_id_ =
      global_preferences->make_preference<ProFlame2LearnedState>(
          fnv1_hash("proflame2_remote_id_v1"));
  ProFlame2LearnedState blob{};
  if (!this->pref_remote_id_.load(&blob) ||
      blob.version != ProFlame2LearnedState::kCurrentVersion ||
      (blob.flags & ProFlame2LearnedState::kFlagValid) == 0) {
    return;
  }
  const size_t crc_len = sizeof(ProFlame2LearnedState) - sizeof(uint32_t);
  if (crc32_iso_(reinterpret_cast<const uint8_t *>(&blob), crc_len) !=
      blob.crc32) {
    ESP_LOGW(TAG_MON, "Stored OEM-remote identity failed CRC; ignoring");
    return;
  }
  this->set_remote_identity(blob.serial, blob.c1, blob.d1, blob.c2, blob.d2);
  ESP_LOGI(TAG_MON, "OEM remote identity from NVS: serial=0x%06X",
           static_cast<unsigned>(this->remote_id_.serial));
}

bool ProFlame2Component::save_remote_identity_(const PairingIdentity &id) {
  ProFlame2LearnedState blob{};
  blob.version = ProFlame2LearnedState::kCurrentVersion;
  blob.flags = ProFlame2LearnedState::kFlagValid;
  blob.serial = id.serial & 0x00FFFFFFu;
  blob.c1 = id.c1 & 0x0F;
  blob.d1 = id.d1 & 0x0F;
  blob.c2 = id.c2 & 0x0F;
  blob.d2 = id.d2 & 0x0F;
  const size_t crc_len = sizeof(ProFlame2LearnedState) - sizeof(uint32_t);
  blob.crc32 =
      crc32_iso_(reinterpret_cast<const uint8_t *>(&blob), crc_len);
  if (!this->pref_remote_id_.save(&blob)) {
    return false;
  }
  global_preferences->sync();
  return true;
}

// ---- remote state persistence ---------------------------------------------

void ProFlame2Component::load_remote_state_() {
  this->pref_remote_ = global_preferences->make_preference<RemoteStateBlob>(
      fnv1_hash("proflame2_remote_state_v1"));
  RemoteStateBlob blob{};
  if (!this->pref_remote_.load(&blob) ||
      blob.version != RemoteStateBlob::kVersion) {
    return;
  }
  if ((blob.serial & 0x00FFFFFFu) != this->listen_identity_().serial) {
    ESP_LOGD(TAG_MON, "Stored remote state is for another remote; ignoring");
    return;
  }
  this->remote_sync_.restore_remote_state(WireState{blob.cmd1, blob.cmd2});
  ESP_LOGI(TAG_MON, "Restored remote's last state: cmd1=0x%02X cmd2=0x%02X",
           blob.cmd1, blob.cmd2);
}

void ProFlame2Component::save_remote_state_(WireState w) {
  // Only called on a PRESS (remote state changed) — a handful of writes a
  // day at most, so flash wear is a non-issue.
  RemoteStateBlob blob{};
  blob.version = RemoteStateBlob::kVersion;
  blob.cmd1 = w.cmd1;
  blob.cmd2 = w.cmd2;
  blob.serial = this->listen_identity_().serial;
  this->pref_remote_.save(&blob);
}

// ---- entities -------------------------------------------------------------

void ProFlame2Component::publish_command_source_(const char *source) {
  if (this->last_command_source_sensor_ != nullptr) {
    this->last_command_source_sensor_->publish_state(source);
  }
}

void ProFlame2Component::set_remote_lockout(bool on) {
  this->remote_sync_.set_lockout(on);
  ESP_LOGI(TAG_MON, "Remote lockout %s", on ? "ON" : "OFF");
}

void ProFlame2RemoteLockoutSwitch::setup() {
  auto initial = this->get_initial_state_with_restore_mode();
  const bool on = initial.has_value() ? *initial : false;
  if (this->parent_ != nullptr) {
    this->parent_->set_remote_lockout(on);
  }
  this->publish_state(on);
}

void ProFlame2RemoteLockoutSwitch::write_state(bool state) {
  if (this->parent_ != nullptr) {
    this->parent_->set_remote_lockout(state);
  }
  this->publish_state(state);
}

void ProFlame2Component::apply_remote_state_(WireState w) {
  const auto f = FireplaceFields::from_wire(w.cmd1, w.cmd2);

  // Reuse the normal setters so every entity (switches, numbers, light) is
  // published exactly as if the user had changed it in HA — but with
  // queue_send() suppressed. In SYNC the fireplace already obeyed the
  // remote; in RELAY the caller schedules the transmit itself.
  this->applying_remote_ = true;

  if (f.power) {
    this->set_power(true);  // restores remembered light/secondary first...
  }
  this->set_pilot_mode(f.pilot_cpi);
  this->set_thermostat(f.thermostat);
  this->set_aux_power(f.aux_power);
  this->set_flame_level(f.flame_level);
  this->set_fan_level(f.fan_level);
  if (f.power) {
    // ...then the remote's actual values win.
    this->set_light_level(f.light_level);
    this->set_secondary_flame(f.secondary_flame);
  } else {
    this->set_power(false);
    // Keep the remote's remembered preferences for the next HA power-on.
    if (f.light_level != 0) {
      this->remembered_light_level_ = f.light_level;
    }
    this->remembered_secondary_flame_ = f.secondary_flame;
  }

  this->applying_remote_ = false;
  this->buffer_dirty_ = false;
}

void ProFlame2Component::schedule_send_(const char *source, uint32_t delay_ms) {
  // Slides with every call so we transmit only after the remote has
  // finished talking.
  this->deferred_send_pending_ = true;
  this->deferred_send_at_ms_ = millis() + delay_ms;
  this->deferred_send_source_ = source;
}

// ---- packet handling ------------------------------------------------------

void ProFlame2Component::on_monitor_packet_(const DecodedPacket &p) {
  if (this->is_relay_mode() && !this->remote_id_valid_) {
    ESP_LOGD(TAG_MON,
             "Relay: heard serial 0x%06X but no OEM remote identity is set "
             "yet — press Pair Remote to learn it",
             static_cast<unsigned>(p.serial));
    return;
  }

  const uint32_t now = millis();
  const SyncResult r = this->remote_sync_.on_packet(
      p, this->listen_identity_(), this->local_wire_(), now);

  switch (r.verdict) {
    case RemoteVerdict::kForeign:
      ESP_LOGD(TAG_MON, "Ignoring ProFlame packet from serial 0x%06X (not ours)",
               static_cast<unsigned>(p.serial));
      return;
    case RemoteVerdict::kBadEcc:
      ESP_LOGW(TAG_MON,
               "Packet with our serial but ECC that doesn't fit the pairing "
               "(cmd1=0x%02X cmd2=0x%02X chk1=0x%02X chk2=0x%02X) — ignored",
               p.cmd1, p.cmd2, p.chk1, p.chk2);
      return;
    case RemoteVerdict::kDuplicate:
      ESP_LOGV(TAG_MON, "Duplicate (burst repeat)");
      return;
    default:
      break;
  }

  const auto f = FireplaceFields::from_wire(p.cmd1, p.cmd2);
  ESP_LOGI(TAG_MON,
           "Remote %s → %s: power=%d flame=%u fan=%u light=%u sec=%d aux=%d "
           "pilot=%s thermostat=%d",
           verdict_name(r.verdict), action_name(r.action), f.power,
           f.flame_level, f.fan_level, f.light_level, f.secondary_flame,
           f.aux_power, f.pilot_cpi ? "CPI" : "IPI", f.thermostat);

  if (r.verdict == RemoteVerdict::kPress) {
    this->save_remote_state_(this->remote_sync_.remote_state());
    // A human just used the remote: their intent beats any reassert queued
    // against an earlier heartbeat.
    if (r.action != SyncAction::kForward) {
      this->deferred_send_pending_ = false;
    }
  }

  switch (r.action) {
    case SyncAction::kAdopt:
      this->apply_remote_state_(WireState{p.cmd1, p.cmd2});
      break;
    case SyncAction::kReassert:
      this->schedule_send_("home_assistant_reassert", kReassertDelayMs);
      break;
    case SyncAction::kForward:
      this->apply_remote_state_(WireState{p.cmd1, p.cmd2});
      this->schedule_send_("remote", kRelayForwardDelayMs);
      break;
    case SyncAction::kBlock:
      ESP_LOGW(TAG_MON, "Remote lockout: refused to light the fireplace");
      this->publish_command_source_("remote_blocked");
      break;
    case SyncAction::kNone:
      break;
  }

  if (r.verdict == RemoteVerdict::kPress && r.action != SyncAction::kBlock) {
    // In RELAY, "remote" is published when the forward actually transmits.
    if (r.action != SyncAction::kForward) {
      this->publish_command_source_("remote");
    }
    // A thermostat running in HA would immediately fight a manual remote
    // change. Hand control to the human: drop the climate to OFF (state
    // only — this must not transmit).
    if (this->climate_ != nullptr &&
        this->climate_->mode != climate::CLIMATE_MODE_OFF) {
      ESP_LOGI(TAG_MON, "Remote used while climate active — climate → OFF");
      this->climate_->mode = climate::CLIMATE_MODE_OFF;
      this->climate_->action = climate::CLIMATE_ACTION_OFF;
      this->climate_->publish_state();
    }
  } else if (r.verdict == RemoteVerdict::kHeartbeatConflict &&
             r.action == SyncAction::kAdopt) {
    this->publish_command_source_("remote_heartbeat");
  }

  this->remote_command_callback_.call(std::string(verdict_name(r.verdict)),
                                      std::string(action_name(r.action)));
}

// ---- loop service ---------------------------------------------------------

void ProFlame2Component::service_monitor_() {
  if (!this->monitor_enabled_) {
    return;
  }
  const uint32_t now = millis();

  // Quiet line after a burst: no closing edge will arrive, so frame on time.
  if (this->rx_active_ && this->learn_state_ == LearnState::kIdle &&
      this->monitor_decoder_.has_pending_chips()) {
    if (this->monitor_decoder_.flush(micros()) ==
        ProFlame2Decoder::Status::kPacketReady) {
      this->on_monitor_packet_(this->monitor_decoder_.get_packet());
    }
  }

  if (this->deferred_send_pending_ &&
      static_cast<int32_t>(now - this->deferred_send_at_ms_) >= 0) {
    this->deferred_send_pending_ = false;
    ESP_LOGI(TAG_MON, "Transmitting (%s): power=%s",
             this->deferred_send_source_,
             this->current_state_.power ? "ON" : "OFF");
    this->next_tx_source_ = this->deferred_send_source_;
    this->queue_send();
  }

  // Learn-mode owns the radio while it runs; its exit paths reinit the
  // radio, after which we resume below.
  if (this->learn_state_ != LearnState::kIdle) {
    return;
  }

  const bool tx_busy =
      this->tx_state_ == TX_RUNNING || this->tx_repeat_left_ > 0;

  if (this->send_pending_ && this->rx_active_) {
    // Hand the radio to TX. Full reinit, not just a register-table swap: the
    // RX table leaves FOCCFG / AGCCTRL2/1/0 at envelope-detector values the
    // TX table doesn't reset, and the IFC can't decode what comes out
    // (same reason learn_cancel/learn_confirm reinit).
    this->stop_rx_capture(false);
    this->reinit_radio_();
    return;  // loop() transmits on its next pass
  }

  if (!this->rx_active_ && !this->send_pending_ && !tx_busy &&
      this->tx_state_ != TX_ERROR &&
      static_cast<uint32_t>(now - this->last_transmission_) >=
          kMonitorResumeMs) {
    this->start_rx_capture(false);
  }
}

}  // namespace proflame2
}  // namespace esphome
