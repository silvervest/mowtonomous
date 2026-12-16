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

- [`PLAN.md`](PLAN.md): full plan (architecture, mechanical, electrical, the safety-board spec, software, phases, risks).
- [`BOM.md`](BOM.md): parts list, owned items, running spend.
- [`rc/`](rc/): the phone remote-control app served by the IOTA (MVP control).
- [`iota/failover/`](iota/failover/README.md): WiFi/LTE failover for the IOTA.
- [`research/openmower-fit.md`](research/openmower-fit.md): how OpenMower fits custom hardware:
  - motor controller (ESC) types
  - the low-level MCU firmware
  - the options for running ROS on the IOTA
  - the Home Assistant / MQTT integration

## Architecture

```
              Home Assistant (MQTT)        AUSCORS NTRIP (RTK corrections)
                       │                          │
┌──────────────────────▼──────────────────────────▼──────────────────┐
│ LattePanda IOTA (Intel N150, Debian 13, OpenMower in Docker)       │
│   OpenMower (ROS 1, v1 software path) + map editor GUI             │
│   USB: RTK GNSS, OAK-D Lite · header USB: 4G LTE board             │
│   Onboard RP2040 = safety MCU + wheel/BMS bridge (this repo)       │
└──────────────────────────────┬─────────────────────────────────────┘
                               │ GPIO header (IOTA mounts on the board)
┌──────────────────────────────▼─────────────────────────────────────┐
│ Safety/power board: e-stop, IMU, motor bus, blade enable, BMS RS485 │
└───────┬──────────────────────────────────────┬─────────────────────┘
        │ UART + power                         │ UART + power
┌───────▼────────────┐                ┌────────▼───────────┐
│ Wheel controller L │                │ Wheel controller R │
│ (lks32-hoverboard) │                │ (lks32-hoverboard) │
└───────┬────────────┘                └────────┬───────────┘
   hub motor, 8" tyre                     hub motor, 8" tyre
```

| Subsystem | Choice |
|---|---|
| Base | Ryobi OLM1840BL (18 V ONE+ HP, 40 cm, brushless). Front: stock fixed wheels (skid steer) for the MVP; casters later if needed. |
| Drive | 2× 160 mm hub motors (15 pole pairs) from two kids' Razor Hovertrax Brights, bought "broken" for $30, with printed tyres to 8" (203 mm) to match the stock rear wheels. |
| Wheel controllers | The Hovertrax's own LKS32MC088 boards running **new open firmware**: [lks32-hoverboard](https://github.com/silvervest/lks32-hoverboard). They will speak a VESC-protocol subset, so OpenMower's existing `xesc_mini` driver can drive them unmodified. |
| Host | LattePanda IOTA. Its **onboard RP2040 bridges both wheel controllers** to USB serial ports ([`firmware/rp2040-bridge`](firmware/README.md)) and becomes the safety MCU. |
| Navigation | OpenMower (ROS 1), official Docker image on Debian 13 |
| Positioning | Quectel LC29H(EA) dual-band RTK with AUSCORS NTRIP corrections; upgrade path Unicore UM980 |
| Blade | Stock Ryobi motor and controller on its own ONE+ batteries. Enabled through isolated PhotoMOS contacts, gated by a dynamic enable from the safety MCU. |
| Safety MCU | The IOTA's onboard RP2040, running our own Pico SDK firmware: IMU, e-stop, lift/tilt, heartbeat, blade and drive enables, plus bridging the wheels and the BMS. Wired through a custom safety/power PCB (KiCad, JLCPCB assembly). Speaks OpenMower's v1 low-level protocol from the autonomy phase on. |
| Robot power | Custom 7S4P 18650 pack, DALY 7S smart BMS ([build sheet](docs/battery-pack.md)) |
| Control (MVP) | Phone web app served by the IOTA: touch joystick, blade control, live OAK-D Lite video |
| Perception | Luxonis OAK-D Lite: video for remote control in the MVP; later pause on obstacle, then avoidance |
| Connectivity | WiFi, with Quectel EM060K LTE failover; Tailscale for remote access |

## Repository layout

| Path | What |
|---|---|
| [`PLAN.md`](PLAN.md) | Project plan |
| [`BOM.md`](BOM.md) | Parts and spend |
| [`research/`](research/) | Background research |
| [`docs/`](docs/) | Build docs: [7S4P battery pack](docs/battery-pack.md) |
| [`firmware/`](firmware/README.md) | Mower-side firmware: the IOTA RP2040's bridge, growing into the safety firmware |

## Progress

| Area | Status |
|---|---|
| Plan, parts selection | ✔ |
| Wheel controller reverse engineering | ✔ ([lks32-hoverboard](https://github.com/silvervest/lks32-hoverboard)) |
| Wheel firmware F0–F2: tooling, bring-up, first spin | ✔ Smooth both directions, ~5–40 rpm |
| Wheel firmware F3–F6: speed loop, odometry, host protocol, protections | In progress |
| RP2040 bridge | Built, not yet tested on hardware |
| Safety/power PCB and safety firmware | Planning (pin map, blocks in PLAN §5) |
| 7S4P pack | BMS bought; [build sheet](docs/battery-pack.md) |
| Mechanical (motor brackets, 8" printed tyres, electronics bay) | Planned |
| RC web app with live video | Planned |
| **MVP: remote-controlled mowing from a phone** | |
| RTK + OpenMower autonomy, obstacle detection, Home Assistant, anti-theft | Post-MVP |

## Safety

This machine is 25+ kg with a spinning blade. The non-negotiables (PLAN §5.3):
- a hardware e-stop wired directly into the cutoffs
- a fail-safe, watchdog-gated blade enable
- lift/tilt cut-off
- **the blade physically removed until those pass**
- remote control only within sight, never by video alone; link loss stops wheels and blade
- supervised operation only until obstacle detection works

## Disclaimer

Independent hobby project. It's not affiliated with or endorsed by Ryobi / Techtronic Industries, Razor USA, Linko Semiconductor, OpenMower, LattePanda or any other vendor mentioned. Trademarks belong to their owners. Building autonomous machinery with blades is dangerous, so you do this at your own risk.

## License

[MIT](LICENSE).
