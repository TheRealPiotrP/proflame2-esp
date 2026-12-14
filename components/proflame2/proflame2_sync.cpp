#include "proflame2_sync.h"

namespace esphome {
namespace proflame2 {

FireplaceFields FireplaceFields::from_wire(uint8_t cmd1, uint8_t cmd2) {
  FireplaceFields f;
  f.pilot_cpi = (cmd1 & 0x80) != 0;
  f.light_level = static_cast<uint8_t>((cmd1 >> 4) & 0x07);
  f.thermostat = (cmd1 & 0x02) != 0;
  f.power = (cmd1 & 0x01) != 0;
  f.secondary_flame = (cmd2 & 0x80) != 0;
  f.fan_level = static_cast<uint8_t>((cmd2 >> 4) & 0x07);
  f.aux_power = (cmd2 & 0x08) != 0;
  f.flame_level = static_cast<uint8_t>(cmd2 & 0x07);
  // Level 7 is not a legal ProFlame value; clamp so a marginal decode can
  // never push an out-of-range level into HA.
  if (f.light_level > 6) f.light_level = 6;
  if (f.fan_level > 6) f.fan_level = 6;
  if (f.flame_level > 6) f.flame_level = 6;
  return f;
}

uint8_t FireplaceFields::cmd1() const {
  return static_cast<uint8_t>((this->pilot_cpi ? 0x80 : 0x00) |
                              ((this->light_level & 0x07) << 4) |
                              (this->thermostat ? 0x02 : 0x00) |
                              (this->power ? 0x01 : 0x00));
}

uint8_t FireplaceFields::cmd2() const {
  return static_cast<uint8_t>((this->secondary_flame ? 0x80 : 0x00) |
                              ((this->fan_level & 0x07) << 4) |
                              (this->aux_power ? 0x08 : 0x00) |
                              (this->flame_level & 0x07));
}

bool same_effective_state(WireState a, WireState b) {
  const auto fa = FireplaceFields::from_wire(a.cmd1, a.cmd2);
  const auto fb = FireplaceFields::from_wire(b.cmd1, b.cmd2);
  if (fa.power != fb.power || fa.pilot_cpi != fb.pilot_cpi ||
      fa.thermostat != fb.thermostat || fa.aux_power != fb.aux_power) {
    return false;
  }
  if (!fa.power) {
    return true;
  }
  return fa.flame_level == fb.flame_level && fa.fan_level == fb.fan_level &&
         fa.light_level == fb.light_level &&
         fa.secondary_flame == fb.secondary_flame;
}

SyncAction RemoteSync::relay_press_action_(WireState pkt,
                                           WireState local) const {
  if (same_effective_state(pkt, local)) {
    return SyncAction::kNone;
  }
  const auto p = FireplaceFields::from_wire(pkt.cmd1, pkt.cmd2);
  const auto l = FireplaceFields::from_wire(local.cmd1, local.cmd2);
  // Lockout only bites while the fireplace is off: it blocks lighting the
  // main burner and switching the pilot to continuous (CPI lights a standing
  // flame). Anything that keeps it off, and anything while it's already
  // running — including turning it off — goes through.
  if (this->lockout_ && !l.power &&
      (p.power || (p.pilot_cpi && !l.pilot_cpi))) {
    return SyncAction::kBlock;
  }
  return SyncAction::kForward;
}

const char *verdict_name(RemoteVerdict v) {
  switch (v) {
    case RemoteVerdict::kForeign: return "foreign";
    case RemoteVerdict::kBadEcc: return "bad_ecc";
    case RemoteVerdict::kDuplicate: return "duplicate";
    case RemoteVerdict::kPress: return "press";
    case RemoteVerdict::kHeartbeat: return "heartbeat";
    case RemoteVerdict::kHeartbeatConflict: return "heartbeat_conflict";
  }
  return "unknown";
}

void RemoteSync::reset() {
  this->remote_known_ = false;
  this->remote_state_ = WireState{};
  this->have_last_ = false;
  this->last_wire_ = WireState{};
  this->last_ms_ = 0;
}

SyncResult RemoteSync::on_packet(const DecodedPacket &p,
                                 const PairingIdentity &id, WireState local,
                                 uint32_t now_ms) {
  SyncResult r;

  if ((p.serial & 0x00FFFFFFu) != (id.serial & 0x00FFFFFFu)) {
    r.verdict = RemoteVerdict::kForeign;
    return r;
  }
  // The IFC validates ECC against its pairing; so do we. A packet with our
  // serial that fails this was either corrupted in a way parity missed or
  // came from a differently-paired transmitter — the IFC ignored it too.
  if (p.chk1 != ProFlame2Decoder::compute_checksum(p.cmd1, id.c1, id.d1) ||
      p.chk2 != ProFlame2Decoder::compute_checksum(p.cmd2, id.c2, id.d2)) {
    r.verdict = RemoteVerdict::kBadEcc;
    return r;
  }

  const WireState pkt{p.cmd1, p.cmd2};

  // Burst repeats / settle bursts. Only swallowed while the fireplace and
  // the ESP agree — if HA changed something in the middle of a remote burst,
  // the late repeats just overrode HA, and that must not be hidden.
  if (this->have_last_ && pkt == this->last_wire_ &&
      static_cast<uint32_t>(now_ms - this->last_ms_) < this->dedup_ms_ &&
      same_effective_state(pkt, local)) {
    this->last_ms_ = now_ms;  // sliding window
    r.verdict = RemoteVerdict::kDuplicate;
    return r;
  }
  this->have_last_ = true;
  this->last_wire_ = pkt;
  this->last_ms_ = now_ms;

  if (!this->remote_known_ || pkt != this->remote_state_) {
    this->remote_known_ = true;
    this->remote_state_ = pkt;
    r.verdict = RemoteVerdict::kPress;
    if (this->mode_ == RemoteMode::kRelay) {
      r.action = this->relay_press_action_(pkt, local);
    } else {
      r.action = same_effective_state(pkt, local) ? SyncAction::kNone
                                                  : SyncAction::kAdopt;
    }
    return r;
  }

  // Same bytes the remote sent last time: a heartbeat (or a late repeat).
  if (same_effective_state(pkt, local)) {
    r.verdict = RemoteVerdict::kHeartbeat;
    return r;
  }

  r.verdict = RemoteVerdict::kHeartbeatConflict;
  if (this->mode_ == RemoteMode::kRelay) {
    // The IFC isn't paired to the remote, so this never reached the
    // fireplace. Dropping it is the whole point of relay mode.
    return r;
  }
  if (!this->local_known_) {
    r.action = SyncAction::kAdopt;
    return r;
  }
  const auto local_f = FireplaceFields::from_wire(local.cmd1, local.cmd2);
  switch (this->policy_) {
    case ConflictPolicy::kAdopt:
      r.action = SyncAction::kAdopt;
      break;
    case ConflictPolicy::kReassert:
      r.action = SyncAction::kReassert;
      break;
    case ConflictPolicy::kReassertOffOnly:
      r.action = local_f.power ? SyncAction::kAdopt : SyncAction::kReassert;
      break;
  }
  return r;
}

}  // namespace proflame2
}  // namespace esphome
