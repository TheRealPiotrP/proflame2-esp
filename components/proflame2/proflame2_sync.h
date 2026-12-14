#pragma once

// Remote handling for the two OEM-remote modes (docs/remote-monitor.md):
//
//   SYNC  — ESP and OEM remote share one pairing identity (cloned). Both
//           talk to the IFC directly; we listen and keep HA in step.
//   RELAY — the IFC is paired to the ESP's own identity only. The OEM remote
//           can no longer reach the fireplace; the ESP decodes its packets
//           and re-transmits the ones it accepts. Man-in-the-middle.
//
// Pure logic, zero ESPHome dependencies (same rule as proflame2_decode.h) so
// it is unit-tested on the host — see test/test_sync.cpp.
//
// Facts this is built on (docs/pairing.md, docs/protocol.md):
//   * The IFC never transmits. The only thing observable over the air is the
//     OEM remote (and us).
//   * The IFC obeys any packet with the paired serial + valid ECC, last
//     writer wins. So the moment we decode a remote packet, the fireplace is
//     already doing what that packet says.
//   * The OEM remote is stateful: it sends its full state on every button
//     press (5 repeats per burst, sometimes more than one burst per press),
//     AND re-broadcasts the same full state on a timer (~9.5 min) with no
//     button press.
//
// Classification that falls out of those facts:
//   * Remote packet differs from the remote's last-known state   -> PRESS
//     (a human pressed something, or the remote's own thermostat cycled).
//   * Remote packet equals the remote's last-known state         -> HEARTBEAT
//       - and matches what HA/ESP last commanded                 -> harmless
//       - and contradicts what HA/ESP last commanded             -> CONFLICT:
//         the remote just undid an HA change (SYNC: policy decides adopt vs
//         reassert). In RELAY the IFC never heard it, so it is simply dropped.
//
// The first remote packet seen after boot has no history; it is treated as a
// PRESS (adopt) because the IFC has just obeyed it regardless.

#include <cstdint>

#include "proflame2_decode.h"

namespace esphome {
namespace proflame2 {

// Bit layout of the two command bytes — the single source of truth used by
// both the TX packet builder and the RX sync path.
//   cmd1: [7]=pilot CPI  [6:4]=light 0-6  [3:2]=0  [1]=thermostat  [0]=power
//   cmd2: [7]=secondary  [6:4]=fan 0-6    [3]=aux  [2:0]=flame 0-6
struct FireplaceFields {
  bool pilot_cpi{false};
  uint8_t light_level{0};
  bool thermostat{false};
  bool power{false};
  bool secondary_flame{false};
  uint8_t fan_level{0};
  bool aux_power{false};
  uint8_t flame_level{0};

  static FireplaceFields from_wire(uint8_t cmd1, uint8_t cmd2);
  uint8_t cmd1() const;
  uint8_t cmd2() const;
};

struct WireState {
  uint8_t cmd1{0};
  uint8_t cmd2{0};
  bool operator==(const WireState &o) const {
    return cmd1 == o.cmd1 && cmd2 == o.cmd2;
  }
  bool operator!=(const WireState &o) const { return !(*this == o); }
};

// "Is the fireplace doing the same thing?" Power, pilot mode, thermostat bit
// and aux always count. Flame / fan / light / secondary only count while
// power is on — the component zeroes light + secondary on power-off and the
// remote keeps sending its remembered levels, so a byte compare would flag
// a conflict that isn't one.
bool same_effective_state(WireState a, WireState b);

struct PairingIdentity {
  uint32_t serial{0};
  uint8_t c1{0}, d1{0}, c2{0}, d2{0};
};

// What to do when a remote heartbeat contradicts HA's last command.
enum class ConflictPolicy : uint8_t {
  kAdopt,            // the remote wins; HA entities follow the fireplace
  kReassert,         // HA wins; re-send HA's state right away
  kReassertOffOnly,  // HA wins only if HA wanted OFF (safe default)
};

enum class RemoteVerdict : uint8_t {
  kForeign,            // different serial: not our remote
  kBadEcc,             // our serial, ECC doesn't fit our pairing: drop
  kDuplicate,          // repeat of the packet we just handled
  kPress,              // remote state changed: a human used the remote
  kHeartbeat,          // periodic re-broadcast that agrees with HA
  kHeartbeatConflict,  // periodic re-broadcast that undid an HA change
};

enum class RemoteMode : uint8_t {
  kSync,
  kRelay,
};

enum class SyncAction : uint8_t {
  kNone,      // nothing to do
  kAdopt,     // SYNC: mirror the packet into HA entities, do NOT transmit
  kReassert,  // SYNC: transmit our current state to override the remote
  kForward,   // RELAY: mirror into HA AND transmit it under our identity
  kBlock,     // RELAY: a press we refuse to forward (remote lockout)
};

struct SyncResult {
  RemoteVerdict verdict{RemoteVerdict::kForeign};
  SyncAction action{SyncAction::kNone};
};

const char *verdict_name(RemoteVerdict v);

class RemoteSync {
 public:
  // Repeats of one burst arrive within ~200 ms; the remote sometimes sends a
  // second "settle" burst after a press. 2.5 s comfortably covers both while
  // staying far below the ~9.5 min heartbeat period. The window slides: every
  // duplicate extends it.
  static constexpr uint32_t kDefaultDedupMs = 2500;

  void set_mode(RemoteMode m) { this->mode_ = m; }
  RemoteMode mode() const { return this->mode_; }

  // RELAY only. While set and the fireplace is off, remote presses that
  // would light it (power ON, or pilot → CPI) are blocked. While it's
  // running everything is forwarded, OFF included: the remote must never be
  // unable to stop a fire.
  void set_lockout(bool on) { this->lockout_ = on; }
  bool lockout() const { return this->lockout_; }

  void set_policy(ConflictPolicy p) { this->policy_ = p; }
  ConflictPolicy policy() const { return this->policy_; }
  void set_dedup_ms(uint32_t ms) { this->dedup_ms_ = ms; }

  // `local` is what the ESP last commanded / believes the fireplace is doing.
  SyncResult on_packet(const DecodedPacket &p, const PairingIdentity &id,
                       WireState local, uint32_t now_ms);

  // Forget everything we know about the remote (call after re-pairing).
  void reset();

  // Whether `local` passed to on_packet reflects a real command. False after
  // boot until the ESP transmits something: current_state_ is then only a
  // default, and "re-asserting" it would e.g. switch off a fire someone lit
  // with the remote just because the ESP rebooted. While false, conflicts
  // are always adopted.
  void set_local_known(bool known) { this->local_known_ = known; }
  bool local_known() const { return this->local_known_; }

  // Seed the remote's last-known state from NVS at boot. Without this, the
  // first heartbeat after a reboot has no history and is misread as a press
  // (adopted), which would let a stale heartbeat silently undo an HA "off".
  void restore_remote_state(WireState s) {
    this->remote_known_ = true;
    this->remote_state_ = s;
  }

  bool remote_known() const { return this->remote_known_; }
  WireState remote_state() const { return this->remote_state_; }

 private:
  SyncAction relay_press_action_(WireState pkt, WireState local) const;

  RemoteMode mode_{RemoteMode::kSync};
  bool lockout_{false};
  ConflictPolicy policy_{ConflictPolicy::kReassertOffOnly};
  uint32_t dedup_ms_{kDefaultDedupMs};

  bool local_known_{false};
  bool remote_known_{false};
  WireState remote_state_{};

  bool have_last_{false};
  WireState last_wire_{};
  uint32_t last_ms_{0};
};

}  // namespace proflame2
}  // namespace esphome
