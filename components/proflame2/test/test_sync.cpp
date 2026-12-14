// Host tests for proflame2_sync (remote monitor classification).
// Same no-dependency harness style as test_decode.cpp.

#include "proflame2_decode.h"
#include "proflame2_sync.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

using namespace esphome::proflame2;

#define EXPECT(cond, fmt, ...)                                                 \
  do {                                                                         \
    if (!(cond)) {                                                             \
      std::fprintf(stderr, "FAIL %s:%d: %s — " fmt "\n", __FILE__, __LINE__,   \
                   #cond, ##__VA_ARGS__);                                      \
      std::exit(1);                                                            \
    }                                                                          \
  } while (0)

static int g_test_count = 0;

#define TEST(name)                                                             \
  static void name();                                                          \
  static struct Reg_##name {                                                   \
    Reg_##name() {                                                             \
      name();                                                                  \
      ++g_test_count;                                                          \
      std::printf("PASS %s\n", #name);                                         \
    }                                                                          \
  } reg_##name;                                                                \
  static void name()

namespace {

const PairingIdentity kId{0x320A02u, 0x8, 0xE, 0xB, 0x7};

WireState wire(const FireplaceFields &f) { return WireState{f.cmd1(), f.cmd2()}; }

FireplaceFields off_state() {
  FireplaceFields f;
  f.power = false;
  f.flame_level = 6;
  f.fan_level = 6;
  return f;
}

FireplaceFields on_state(uint8_t flame = 6, uint8_t fan = 6, uint8_t light = 0) {
  FireplaceFields f;
  f.power = true;
  f.flame_level = flame;
  f.fan_level = fan;
  f.light_level = light;
  f.secondary_flame = true;
  return f;
}

DecodedPacket packet(const PairingIdentity &id, WireState w) {
  DecodedPacket p{};
  p.serial = id.serial;
  p.cmd1 = w.cmd1;
  p.cmd2 = w.cmd2;
  p.chk1 = ProFlame2Decoder::compute_checksum(w.cmd1, id.c1, id.d1);
  p.chk2 = ProFlame2Decoder::compute_checksum(w.cmd2, id.c2, id.d2);
  ProFlame2Decoder::invert_checksum(p.cmd1, p.chk1, p.c1, p.d1);
  ProFlame2Decoder::invert_checksum(p.cmd2, p.chk2, p.c2, p.d2);
  return p;
}

// ---- RF-level helpers (mirror of test_decode.cpp) ------------------------
void encode_word_chips(uint8_t data, bool pad, std::vector<bool> &out) {
  const uint8_t parity = ProFlame2Decoder::parity_9(
      static_cast<uint16_t>(data) | (pad ? 0x100u : 0u));
  const uint16_t bits12 =
      static_cast<uint16_t>((1u << 11) | (static_cast<uint16_t>(data) << 3) |
                            (pad ? (1u << 2) : 0u) |
                            (static_cast<uint16_t>(parity) << 1) | 1u);
  out.push_back(true);
  out.push_back(true);
  for (int i = 11; i >= 0; --i) {
    const bool b = (bits12 >> i) & 1u;
    out.push_back(b);
    out.push_back(!b);
  }
}

std::vector<bool> packet_chips(const PairingIdentity &id, WireState w) {
  std::vector<bool> chips;
  encode_word_chips(static_cast<uint8_t>((id.serial >> 16) & 0xFF), true, chips);
  encode_word_chips(static_cast<uint8_t>((id.serial >> 8) & 0xFF), false, chips);
  encode_word_chips(static_cast<uint8_t>(id.serial & 0xFF), false, chips);
  encode_word_chips(w.cmd1, false, chips);
  encode_word_chips(w.cmd2, false, chips);
  encode_word_chips(ProFlame2Decoder::compute_checksum(w.cmd1, id.c1, id.d1), false, chips);
  encode_word_chips(ProFlame2Decoder::compute_checksum(w.cmd2, id.c2, id.d2), false, chips);
  return chips;
}

}  // namespace

// ==========================================================================

TEST(fields_round_trip_all_legal_values) {
  for (int pilot = 0; pilot < 2; pilot++)
    for (int light = 0; light <= 6; light++)
      for (int th = 0; th < 2; th++)
        for (int pw = 0; pw < 2; pw++)
          for (int sec = 0; sec < 2; sec++)
            for (int fan = 0; fan <= 6; fan++)
              for (int aux = 0; aux < 2; aux++)
                for (int flame = 0; flame <= 6; flame++) {
                  FireplaceFields f;
                  f.pilot_cpi = pilot;
                  f.light_level = static_cast<uint8_t>(light);
                  f.thermostat = th;
                  f.power = pw;
                  f.secondary_flame = sec;
                  f.fan_level = static_cast<uint8_t>(fan);
                  f.aux_power = aux;
                  f.flame_level = static_cast<uint8_t>(flame);
                  const auto g = FireplaceFields::from_wire(f.cmd1(), f.cmd2());
                  EXPECT(g.cmd1() == f.cmd1() && g.cmd2() == f.cmd2(),
                         "cmd1=%02X cmd2=%02X", f.cmd1(), f.cmd2());
                }
}

TEST(fields_match_build_packet_layout) {
  // build_packet: cmd1 0x83 = CPI + thermostat + power; cmd2 0xB5 =
  // secondary + fan 3 + flame 5. Guards against drifting from TX encoding.
  const auto f = FireplaceFields::from_wire(0x83, 0xB5);
  EXPECT(f.pilot_cpi && f.thermostat && f.power && f.light_level == 0, "cmd1");
  EXPECT(f.secondary_flame && f.fan_level == 3 && !f.aux_power &&
             f.flame_level == 5, "cmd2");
}

TEST(level_7_is_clamped) {
  const auto f = FireplaceFields::from_wire(0x70, 0x77);
  EXPECT(f.light_level == 6 && f.fan_level == 6 && f.flame_level == 6, "clamp");
}

TEST(effective_state_ignores_levels_while_off) {
  auto a = off_state();
  auto b = off_state();
  b.light_level = 4;
  b.flame_level = 2;
  b.secondary_flame = true;
  EXPECT(same_effective_state(wire(a), wire(b)), "off states should match");
  auto c = b;
  c.pilot_cpi = true;
  EXPECT(!same_effective_state(wire(a), wire(c)), "pilot mode always counts");
  EXPECT(!same_effective_state(wire(on_state(6)), wire(on_state(5))),
         "flame counts while on");
}

TEST(foreign_serial_ignored) {
  RemoteSync s;
  PairingIdentity other = kId;
  other.serial = 0x123456;
  auto r = s.on_packet(packet(other, wire(on_state())), kId, wire(off_state()), 0);
  EXPECT(r.verdict == RemoteVerdict::kForeign && r.action == SyncAction::kNone, "");
  EXPECT(!s.remote_known(), "foreign packet must not seed state");
}

TEST(bad_ecc_ignored) {
  RemoteSync s;
  auto p = packet(kId, wire(on_state()));
  p.chk2 ^= 0x10;
  auto r = s.on_packet(p, kId, wire(off_state()), 0);
  EXPECT(r.verdict == RemoteVerdict::kBadEcc && r.action == SyncAction::kNone, "");
}

TEST(wife_turns_it_on_burst_adopted_once) {
  RemoteSync s;
  WireState local = wire(off_state());
  const WireState remote_on = wire(on_state(4));
  int adopts = 0, dups = 0;
  for (uint32_t i = 0; i < 5; i++) {
    auto r = s.on_packet(packet(kId, remote_on), kId, local, 1000 + i * 40);
    if (r.action == SyncAction::kAdopt) {
      adopts++;
      local = remote_on;  // component mirrors the packet
    }
    if (r.verdict == RemoteVerdict::kDuplicate) dups++;
  }
  EXPECT(adopts == 1 && dups == 4, "adopts=%d dups=%d", adopts, dups);

  // Settle burst 800 ms later: still a duplicate (sliding window).
  auto r = s.on_packet(packet(kId, remote_on), kId, local, 2000);
  EXPECT(r.verdict == RemoteVerdict::kDuplicate, "settle burst");
}

TEST(heartbeat_that_agrees_is_quiet) {
  RemoteSync s;
  const WireState st = wire(on_state(3));
  s.on_packet(packet(kId, st), kId, st, 0);
  auto r = s.on_packet(packet(kId, st), kId, st, 570000);  // ~9.5 min
  EXPECT(r.verdict == RemoteVerdict::kHeartbeat && r.action == SyncAction::kNone, "");
}

TEST(safety_off_survives_heartbeat_with_default_policy) {
  // Wife lights it with the remote; HA max-runtime cutoff turns it off; the
  // remote's heartbeat relights it 9.5 min later. Default policy must
  // re-send OFF.
  RemoteSync s;
  const WireState on = wire(on_state());
  WireState local = wire(off_state());
  auto r = s.on_packet(packet(kId, on), kId, local, 0);
  EXPECT(r.action == SyncAction::kAdopt, "initial press adopted");
  local = wire(off_state());  // HA cutoff
  s.set_local_known(true);
  r = s.on_packet(packet(kId, on), kId, local, 570000);
  EXPECT(r.verdict == RemoteVerdict::kHeartbeatConflict, "verdict=%s",
         verdict_name(r.verdict));
  EXPECT(r.action == SyncAction::kReassert, "must re-send OFF");
  // And again at the next heartbeat — the remote never learns.
  r = s.on_packet(packet(kId, on), kId, local, 1140000);
  EXPECT(r.action == SyncAction::kReassert, "second heartbeat");
}

TEST(off_only_policy_does_not_relight) {
  // HA turned it ON; the remote (which thinks OFF) heartbeats OFF. With the
  // default policy we accept OFF rather than relighting automatically.
  RemoteSync s;
  s.set_local_known(true);
  const WireState off = wire(off_state());
  s.on_packet(packet(kId, off), kId, off, 0);
  auto r = s.on_packet(packet(kId, off), kId, wire(on_state()), 570000);
  EXPECT(r.verdict == RemoteVerdict::kHeartbeatConflict, "");
  EXPECT(r.action == SyncAction::kAdopt, "must not relight on its own");
}

TEST(policies_on_conflict) {
  const WireState on = wire(on_state());
  const WireState off = wire(off_state());
  {
    RemoteSync s;
    s.set_local_known(true);
    s.set_policy(ConflictPolicy::kAdopt);
    s.on_packet(packet(kId, on), kId, on, 0);
    auto r = s.on_packet(packet(kId, on), kId, off, 570000);
    EXPECT(r.action == SyncAction::kAdopt, "adopt policy");
  }
  {
    RemoteSync s;
    s.set_local_known(true);
    s.set_policy(ConflictPolicy::kReassert);
    s.on_packet(packet(kId, off), kId, off, 0);
    auto r = s.on_packet(packet(kId, off), kId, on, 570000);
    EXPECT(r.action == SyncAction::kReassert, "reassert policy relights");
  }
}

TEST(ha_change_mid_burst_is_not_hidden_by_dedup) {
  // Remote press ON; HA turns it OFF 100 ms later; the burst's trailing
  // repeats (or a settle burst) turn it back ON. Dedup must not swallow it.
  RemoteSync s;
  const WireState on = wire(on_state());
  WireState local = wire(off_state());
  auto r = s.on_packet(packet(kId, on), kId, local, 0);
  EXPECT(r.action == SyncAction::kAdopt, "");
  local = wire(off_state());
  s.set_local_known(true);
  r = s.on_packet(packet(kId, on), kId, local, 600);
  EXPECT(r.verdict == RemoteVerdict::kHeartbeatConflict &&
             r.action == SyncAction::kReassert,
         "verdict=%s", verdict_name(r.verdict));
}

TEST(level_change_on_remote_is_a_press) {
  RemoteSync s;
  WireState local = wire(on_state(6));
  s.on_packet(packet(kId, local), kId, local, 0);
  const WireState lower = wire(on_state(2));
  auto r = s.on_packet(packet(kId, lower), kId, local, 5000);
  EXPECT(r.verdict == RemoteVerdict::kPress && r.action == SyncAction::kAdopt, "");
}

TEST(press_that_matches_local_needs_no_action) {
  RemoteSync s;
  const WireState on = wire(on_state());
  auto r = s.on_packet(packet(kId, on), kId, on, 0);
  EXPECT(r.verdict == RemoteVerdict::kPress && r.action == SyncAction::kNone, "");
}

TEST(restored_state_prevents_boot_misclassification) {
  // ESP rebooted with HA intent OFF; remote last said ON. Without restore the
  // next heartbeat would look like a fresh press and be adopted.
  const WireState on = wire(on_state());
  const WireState off = wire(off_state());
  {
    RemoteSync s;
    auto r = s.on_packet(packet(kId, on), kId, off, 0);
    EXPECT(r.verdict == RemoteVerdict::kPress, "no history: treated as press");
  }
  {
    RemoteSync s;
    s.set_local_known(true);
    s.restore_remote_state(on);
    auto r = s.on_packet(packet(kId, on), kId, off, 0);
    EXPECT(r.verdict == RemoteVerdict::kHeartbeatConflict &&
               r.action == SyncAction::kReassert, "restored: conflict");
  }
}

TEST(unknown_local_intent_after_boot_always_adopts) {
  // ESP rebooted while a remote-lit fire burns: current_state_ is just the
  // boot default (OFF). The next heartbeat must not switch the fire off.
  RemoteSync s;
  const WireState on = wire(on_state());
  s.restore_remote_state(on);
  auto r = s.on_packet(packet(kId, on), kId, wire(off_state()), 0);
  EXPECT(r.verdict == RemoteVerdict::kHeartbeatConflict &&
             r.action == SyncAction::kAdopt, "action=%d", static_cast<int>(r.action));
}

TEST(reset_forgets_remote) {
  RemoteSync s;
  s.on_packet(packet(kId, wire(on_state())), kId, wire(on_state()), 0);
  s.reset();
  EXPECT(!s.remote_known(), "");
}

TEST(end_to_end_rf_burst_through_decoder) {
  // 5 repeats with 12 zero-bit gaps and ±60 µs ISR jitter → decoder → sync.
  const WireState on = wire(on_state(4, 2, 3));
  const auto one = packet_chips(kId, on);
  std::vector<bool> chips;
  for (int rep = 0; rep < 5; rep++) {
    chips.insert(chips.end(), one.begin(), one.end());
    for (int z = 0; z < 24; z++) chips.push_back(false);  // 12 bits low
  }
  std::mt19937 rng(42);
  std::uniform_int_distribution<int> jit(-60, 60);
  ProFlame2Decoder dec;
  RemoteSync s;
  WireState local = wire(off_state());
  int adopts = 0, valid = 0;
  bool prev = false;
  uint32_t t = 1000;
  auto feed = [&](uint32_t ts, bool lvl) {
    if (dec.ingest_edge(ts, lvl) == ProFlame2Decoder::Status::kPacketReady) {
      valid++;
      const auto r = s.on_packet(dec.get_packet(), kId, local, ts / 1000);
      if (r.action == SyncAction::kAdopt) {
        adopts++;
        local = WireState{dec.get_packet().cmd1, dec.get_packet().cmd2};
      }
    }
  };
  for (bool c : chips) {
    if (c != prev) {
      feed(static_cast<uint32_t>(static_cast<int>(t) + jit(rng)), c);
      prev = c;
    }
    t += ProFlame2Decoder::kHalfBitUs;
  }
  feed(t, !prev);
  feed(t + 20000, prev);  // silence → burst end → framer runs
  EXPECT(valid >= 3, "decoded %d packets", valid);
  EXPECT(adopts == 1, "adopts=%d", adopts);
  EXPECT(local == on, "local=%02X/%02X", local.cmd1, local.cmd2);
}

TEST(flush_frames_last_packet_without_closing_edge) {
  // Quiet line after the burst: no closing edge ever arrives. flush() on a
  // timer must still deliver the packet, and must not fire too early.
  const WireState st = wire(on_state(2, 0, 0));
  const auto chips = packet_chips(kId, st);
  ProFlame2Decoder dec;
  bool prev = false;
  uint32_t t = 5000;
  for (bool c : chips) {
    if (c != prev) {
      EXPECT(dec.ingest_edge(t, c) == ProFlame2Decoder::Status::kPending, "");
      prev = c;
    }
    t += ProFlame2Decoder::kHalfBitUs;
  }
  const uint32_t last = dec.last_edge_us();
  EXPECT(dec.has_pending_chips(), "chips buffered");
  EXPECT(dec.flush(last + 3000) == ProFlame2Decoder::Status::kPending,
         "too early to flush");
  EXPECT(dec.flush(last + 7000) == ProFlame2Decoder::Status::kPacketReady,
         "flush should frame the packet");
  EXPECT(dec.get_packet().cmd1 == st.cmd1 && dec.get_packet().cmd2 == st.cmd2, "");
  EXPECT(!dec.has_pending_chips(), "buffer cleared");
}

// ---- RELAY mode -----------------------------------------------------------

TEST(relay_press_is_forwarded_once_per_burst) {
  RemoteSync s;
  s.set_mode(RemoteMode::kRelay);
  WireState local = wire(off_state());
  const WireState on = wire(on_state(3));
  int fwd = 0;
  for (uint32_t i = 0; i < 5; i++) {
    auto r = s.on_packet(packet(kId, on), kId, local, i * 40);
    if (r.action == SyncAction::kForward) {
      fwd++;
      local = on;  // component transmits + mirrors
    }
  }
  EXPECT(fwd == 1, "fwd=%d", fwd);
}

TEST(relay_drops_conflicting_heartbeat) {
  // HA turned it off; the remote still thinks ON. In relay the IFC never
  // hears the remote, so the heartbeat is dropped — no relight, no reassert.
  RemoteSync s;
  s.set_mode(RemoteMode::kRelay);
  s.set_local_known(true);
  const WireState on = wire(on_state());
  s.on_packet(packet(kId, on), kId, wire(off_state()), 0);
  auto r = s.on_packet(packet(kId, on), kId, wire(off_state()), 570000);
  EXPECT(r.verdict == RemoteVerdict::kHeartbeatConflict &&
             r.action == SyncAction::kNone, "action=%d", static_cast<int>(r.action));
}

TEST(relay_ignores_conflict_policy) {
  RemoteSync s;
  s.set_mode(RemoteMode::kRelay);
  s.set_policy(ConflictPolicy::kReassert);
  s.set_local_known(true);
  const WireState off = wire(off_state());
  s.on_packet(packet(kId, off), kId, off, 0);
  auto r = s.on_packet(packet(kId, off), kId, wire(on_state()), 570000);
  EXPECT(r.action == SyncAction::kNone, "relay never reasserts");
}

TEST(relay_lockout_blocks_lighting_only) {
  RemoteSync s;
  s.set_mode(RemoteMode::kRelay);
  s.set_lockout(true);
  const WireState off = wire(off_state());

  auto r = s.on_packet(packet(kId, wire(on_state())), kId, off, 0);
  EXPECT(r.verdict == RemoteVerdict::kPress && r.action == SyncAction::kBlock,
         "power on blocked");

  auto cpi = off_state();
  cpi.pilot_cpi = true;
  r = s.on_packet(packet(kId, wire(cpi)), kId, off, 5000);
  EXPECT(r.action == SyncAction::kBlock, "CPI pilot blocked while off");

  auto lamp = off_state();
  lamp.aux_power = true;
  r = s.on_packet(packet(kId, wire(lamp)), kId, off, 10000);
  EXPECT(r.action == SyncAction::kForward, "aux while off is harmless");
}

TEST(relay_lockout_never_blocks_off) {
  RemoteSync s;
  s.set_mode(RemoteMode::kRelay);
  s.set_lockout(true);
  const WireState running = wire(on_state(6));
  s.restore_remote_state(running);
  auto r = s.on_packet(packet(kId, wire(off_state())), kId, running, 0);
  EXPECT(r.action == SyncAction::kForward, "OFF must always be forwarded");
  r = s.on_packet(packet(kId, wire(on_state(2))), kId, running, 5000);
  EXPECT(r.action == SyncAction::kForward, "adjusting a running fire is allowed");
}

TEST(relay_press_matching_local_needs_no_tx) {
  RemoteSync s;
  s.set_mode(RemoteMode::kRelay);
  const WireState on = wire(on_state());
  auto r = s.on_packet(packet(kId, on), kId, on, 0);
  EXPECT(r.verdict == RemoteVerdict::kPress && r.action == SyncAction::kNone, "");
}

int main() {
  std::printf("%d sync tests passed\n", g_test_count);
  return 0;
}
