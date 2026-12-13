# mowtonomous

A DIY autonomous lawn mower: a cordless **Ryobi OLM1840BL** push mower converted into an RTK-guided robot mower, built mostly from parts on hand plus salvaged hoverboard hardware.

**Target feature set:** roughly what a commercial wire-free robot mower offers:
- self-driving with RTK-GNSS positioning
- mapped and geofenced mowing zones with no-go areas
- coverage mowing
- obstacle detection
- control and scheduling through Home Assistant

> **Status (Dec 2026):** planning done. Drive hardware chosen. The wheel controllers (salvaged Razor Hovertrax Brights boards) are reverse-engineered and running **our own firmware**, and the hub motor spins smoothly under it. That work lives in its own repository, **[lks32-hoverboard](https://github.com/silvervest/lks32-hoverboard)**. Next: closed-loop wheel speed control, then OpenMower integration.

---

## Approach

**MVP first.** Build the least-effort version that mows autonomously and safely: RTK-guided coverage inside a recorded boundary, supervised, with the e-stop in reach. Then upgrade only what proves inadequate. Safety essentials are never cut.

- [`PLAN.md`](PLAN.md): full plan (architecture, mechanical, electrical, the safety-board spec, software, phases, risks). §6 (motor control) has been superseded by the custom-firmware route below; it's noted inline.
- [`BOM.md`](BOM.md): parts list, owned items, running spend.
- [`research/openmower-fit.md`](research/openmower-fit.md): how OpenMower fits custom hardware:
  - motor controller (ESC) types
  - the low-level MCU firmware
  - running ROS on bare-metal Ubuntu 24.04 via ROS-O
  - the Home Assistant / MQTT integration

## Architecture

```
              Home Assistant (MQTT)        AUSCORS NTRIP (RTK corrections)
                       │                          │
┌──────────────────────▼──────────────────────────▼──────────────────┐
│ LattePanda IOTA (Intel N150, Ubuntu 24.04, bare-metal ROS-O)       │
│   OpenMower (ROS 1, v1 software path) + map editor GUI             │
│   USB: RTK GNSS, OAK-D Lite, safety MCU                            │
│   Onboard RP2040 = dual USB-CDC <-> UART bridge (this repo)        │
└───────┬──────────────────────────────────────┬─────────────────────┘
        │ UART                                 │ UART
┌───────▼────────────┐                ┌────────▼───────────┐
│ Wheel controller L │                │ Wheel controller R │
│ (lks32-hoverboard) │                │ (lks32-hoverboard) │
└───────┬────────────┘                └────────┬───────────┘
   160 mm hub motor                       160 mm hub motor
```

| Subsystem | Choice |
|---|---|
| Base | Ryobi OLM1840BL (18 V ONE+ HP, 40 cm, brushless). Front: stock fixed wheels (skid steer) for the MVP; casters later if needed. |
| Drive | 2× 160 mm hub motors (15 pole pairs) from two kids' Razor Hovertrax Brights, bought "broken" for $30. |
| Wheel controllers | The Hovertrax's own LKS32MC088 boards running **new open firmware**: [lks32-hoverboard](https://github.com/silvervest/lks32-hoverboard). They will speak a VESC-protocol subset, so OpenMower's existing `xesc_mini` driver can drive them unmodified. |
| Host | LattePanda IOTA. The **onboard RP2040 bridges both wheel controllers** to two USB serial ports ([`firmware/rp2040-bridge`](firmware/README.md)). |
| Navigation | OpenMower (ROS 1 / ROS-O on bare-metal Ubuntu 24.04) |
| Positioning | Quectel LC29H(EA) dual-band RTK with AUSCORS NTRIP corrections; upgrade path Unicore UM980 |
| Blade | Stock Ryobi motor and controller on its own ONE+ batteries. Enabled through an isolated, watchdog-gated relay from a separate safety MCU. |
| Safety MCU | OpenMower v1 low-level firmware fork on an RP2040: IMU, e-stop, lift/tilt, heartbeat, blade enable. First a Pico on perfboard, later a custom PCB. |
| Robot power | Custom 7S 18650 pack |
| Perception (post-MVP) | Luxonis OAK-D Lite: pause on obstacle, then avoidance |
| Connectivity | WiFi, with Quectel EM060K LTE failover; Tailscale for remote access |

## Repository layout

| Path | What |
|---|---|
| [`PLAN.md`](PLAN.md) | Project plan |
| [`BOM.md`](BOM.md) | Parts and spend |
| [`research/`](research/) | Background research |
| [`firmware/`](firmware/README.md) | Mower-side firmware: the RP2040 dual-UART bridge |

## Progress

| Area | Status |
|---|---|
| Plan, parts selection | ✔ |
| Wheel controller reverse engineering | ✔ ([lks32-hoverboard](https://github.com/silvervest/lks32-hoverboard)) |
| Wheel firmware F0–F2: tooling, bring-up, first spin | ✔ Smooth both directions, ~5–40 rpm |
| Wheel firmware F3–F6: speed loop, odometry, host protocol, protections | In progress |
| RP2040 bridge | Built, not yet tested on hardware |
| Safety MCU and blade-enable chain | Planned |
| Mechanical (motor brackets, pack, electronics bay) | Planned |
| RTK + OpenMower on the IOTA | Planned |
| **MVP: supervised autonomous mowing** | |
| Obstacle detection, Home Assistant, anti-theft, printed TPU tyres | Post-MVP |

## Safety

This machine is 25+ kg with a spinning blade. The non-negotiables (PLAN §5.3):
- a hardware e-stop wired directly into the cutoffs
- a fail-safe, watchdog-gated blade enable
- lift/tilt cut-off
- **the blade physically removed until those pass**
- supervised operation only until obstacle detection works

## Disclaimer

Independent hobby project. It's not affiliated with or endorsed by Ryobi / Techtronic Industries, Razor USA, Linko Semiconductor, OpenMower, LattePanda or any other vendor mentioned. Trademarks belong to their owners. Building autonomous machinery with blades is dangerous, so you do this at your own risk.

## License

[MIT](LICENSE).
