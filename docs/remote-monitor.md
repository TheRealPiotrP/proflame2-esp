# Keeping the OEM remote: sync and relay modes

[← Back to README](../README.md)

By default this project asks you to pull the batteries from the OEM remote.
`remote_mode` lets you keep using it instead. The ESP listens on 314.973 MHz
whenever it isn't transmitting, decodes the remote's packets, and keeps Home
Assistant in step with them.

| | `sync` | `relay` |
|---|---|---|
| IFC is paired to | the OEM remote's identity (ESP clones it) | the ESP's **own** identity only |
| Remote reaches the fireplace | directly | only through the ESP |
| Remote's 9.5 min heartbeat undoing HA | happens; countered per `conflict_policy` | can't happen (dropped) |
| HA can block the remote (`remote_lockout`) | no | yes |
| ESP down / unpowered | remote still works | **remote does nothing** |
| Latency of a remote press | none | ~0.5–1 s |
| Missed packet (bad reception) | HA briefly out of sync | press does nothing; press again |

Both modes need `gdo0_pin` wired.

## Why this is needed

The OEM remote is stateful. It sends its **full** state on every press, and
re-broadcasts that same state about every 9.5 min with no press at all. The IFC
obeys whichever packet it hears last and never transmits back (on the boards
tested so far). So a remote that shares the IFC with the ESP will periodically
undo whatever HA did.

## Common YAML

```yaml
proflame2:
  id: fireplace
  gdo0_pin: GPIO22
  remote_mode: sync        # or relay

  last_command_source:     # remote | remote_heartbeat | remote_blocked |
    name: "Fireplace Last Command Source"   # home_assistant | home_assistant_reassert

  on_remote_command:
    - homeassistant.event:
        event: esphome.fireplace_remote
        data:
          verdict: !lambda return verdict;  # press | heartbeat | heartbeat_conflict
          action: !lambda return action;    # adopt | reassert | forward | block | none
```

## How packets are classified (both modes)

| Remote packet vs remote's last state | vs ESP's last command | Verdict |
|---|---|---|
| different | — | `press` |
| same | same | `heartbeat` |
| same | different | `heartbeat_conflict` |

Repeats inside one burst, and the remote's "settle" burst after a press, are
deduplicated within a sliding 2.5 s window. Packets from other serials, or with
our serial but ECC that doesn't fit, are ignored. The remote's last state is
kept in NVS, so a heartbeat right after a reboot isn't mistaken for a press.

A remote `press` while the climate entity is in HEAT drops the climate to OFF
(state only), so the thermostat doesn't fight the person holding the remote.

---

## `sync` mode

Setup: pair by **cloning** the OEM remote (on-device Pair Remote, or SDR
option 1/2). Keep the batteries in the remote.

| Verdict | Action |
|---|---|
| `press` | adopt into HA (no TX) |
| `heartbeat` | nothing |
| `heartbeat_conflict` | per `conflict_policy` |

`conflict_policy` (sync only):

- `reassert_off_only` (default): if HA wanted the fireplace **off**, re-send
  OFF ~1.5 s after the remote stops talking. If HA wanted it on, accept the
  remote's state: HA never relights it on its own.
- `reassert`: always re-send HA's state (may relight).
- `adopt`: always accept the remote.

Caveat: if HA turns the fireplace off while the remote still thinks it's on,
every ~9.5 min the IFC gets ON from the remote, then OFF from the ESP ~1.5 s
later. Depending on the ignition sequence it may start to light in between.
Pressing power on the remote ends the cycle; alert on
`verdict == heartbeat_conflict` to catch it.

After a reboot, HA's intent isn't known until the ESP transmits, so conflicts
are adopted. A reboot can never switch off a fire someone lit with the remote.

---

## `relay` mode (man-in-the-middle)

The IFC is paired to the ESP alone. The OEM remote's packets are decoded and
re-transmitted under the ESP's identity, or dropped.

| Verdict | Action |
|---|---|
| `press` | forward (mirror into HA + TX ~0.4 s after the burst), or `block` under lockout |
| `heartbeat` | nothing |
| `heartbeat_conflict` | **drop**: the IFC never hears it |

### Setup

1. Give the ESP its **own** identity: pick any 24-bit `serial_number` and any
   `ecc_constants` (they must differ from the OEM remote's).
2. Pair the ESP to the IFC **as a new remote** (SDR doc, option 3): put the
   IFC receiver into pairing mode per your fireplace manual, then send a
   command from HA (e.g. toggle Power). The OEM remote stops controlling the
   fireplace directly; that's expected.
3. Flash with `remote_mode: relay`, press **Pair Remote** in HA, press a few
   different buttons on the OEM remote, then **Confirm Pairing**. In relay
   mode this stores the OEM remote as the identity to *listen* for; the ESP's
   transmit identity is untouched. (Alternatively set
   `remote_serial_number` + `remote_ecc_constants` in YAML.)

```yaml
proflame2:
  serial_number: 0x5A17E3          # the ESP's own identity, paired to the IFC
  ecc_constants: {c1: 0x3, d1: 0x9, c2: 0xC, d2: 0x5}
  remote_mode: relay
  remote_lockout:
    name: "Fireplace Remote Lockout"
    restore_mode: RESTORE_DEFAULT_OFF
```

### `remote_lockout`

While ON and the fireplace is off, remote presses that would light it (power
ON, or pilot → CPI) are blocked (`action: block`, source `remote_blocked`).
While it's running, everything is forwarded, **including OFF**: the remote can
always stop a fire. Drive it from HA, e.g. on everyone-away or after a
max-runtime shutoff.

### Failure modes

- **ESP crashes / loses power** → the remote does nothing. Recovery: re-pair
  the OEM remote to the IFC (pairing mode + press a button on the remote).
  Relay doesn't need WiFi or HA, only power.
- **Missed press** (reception, or the remote talks during the ~0.5 s the ESP
  is transmitting) → nothing happens; press again.
- **Remote LCD shows its own belief**, not what HA did.
- If your IFC turns out to transmit back to its paired remote (some WiFi-ready
  / "Connect" systems appear to be two-way), relay has not been tested with
  that.

## Limitations (both modes)

- One radio for RX and TX: remote packets during an ESP transmit are missed.
- The IFC sends no feedback, so a failed ignition looks the same as a lit fire.
  A temperature sensor near the fireplace is the only ground truth.
- The ~9.5 min heartbeat period is community-observed, not specified. Nothing
  depends on the exact value.
