# Bill of Materials

Prices are rough USD street prices (AliExpress/hobby-store level) as of late 2026. **Owned** = already on hand.

## Actual spend (running total)

Only purchases made for this project. Items already owned beforehand aren't counted.

| Date | Item | Qty | Paid | Notes |
|---|---|---|---|---|
| 2026-12-13 | Razor Hovertrax, sold as "broken" | 2 | $30 total | Source of 4× 6.5" hub motors (24 V system). Boards are split master/slave, **LKS32MC088C6T8** MCU (Linko, Cortex-M0): no community firmware, so the boards aren't usable as motor controllers. Battery is 24 V 2.3 Ah sealed lead-acid: no cells to harvest. Spare motors cover a 4WD option |
| 2026-12-14 | DALY smart BMS, Li-ion 7S 24 V 40 A, RS485 + CAN | 1 | $53.41 | Robot pack BMS. Common port (regen goes back into the pack), 40 A discharge, passive balancing 100 ± 30 mA. RS485 lets the IOTA read per-cell data. Set OV 4.20 V/cell (4.10 V if the wheel boards' OV margin is tight), UV 2.9 V, balance start ~4.00 V, cell-diff alarm 50 mV. The 10S BMS on hand (IC marked B425A, undocumented) can't be set to 7S |
| | **Total** | | **$83.41** | |

## Owned

| Item | Use |
|---|---|
| Ryobi OLM1840BL + ONE+ batteries | Platform; blade power |
| LattePanda IOTA + M.2 SSD + 4G LTE adapter (DFR1249) | Host computer; its onboard RP2040 is the wheel/BMS bridge and the safety MCU |
| Quectel EM060K LTE modem | LTE failover; its standard GNSS (if this variant has it) for independent anti-theft tracking. Needs its own small active GNSS antenna plus LTE antennas. |
| Radxa ROCK 5T | Spare / alternative host |
| Luxonis OAK-D Lite | Obstacle detection |
| Recycled 18650 cells | 7S robot pack (BMS bought, see Actual spend; the BMS units on hand don't suit 7S) |
| FDM + SLA printers, PCB tooling | Mounts, wheels, enclosures, safety board |
| DFRobot DFR1154 (ESP32-S3 AI camera) | Later, optional: ESPHome rear/overview camera with night vision in HA, speaker for warning/alarm sounds. Not used for navigation or safety |
| ST-Link + USB-UART adapters | Flashing and debugging the hoverboard board. The host ↔ sideboard UART needs 3.3 V logic; **don't connect the sideboard's 15 V pin** |
| Home Assistant, lawn WiFi | App/automation backend |

## To buy

| Item | Qty | Approx. | Notes |
|---|---|---|---|
| ~~Hoverboard hub motors, 6.5"~~ | — | — | **Bought:** 2× Razor Hovertrax (see Actual spend) |
| ~~Hoverboard mainboard~~ | — | — | **Bought** with the Hovertraxes. Supported only if the MCU is STM32F103/GD32F103; otherwise get a generic dead hoverboard board or use the VESC fallback |
| *Fallback:* VESC-firmware single ESC, 50 A class | (2) | $60–120 ea | Only if the hoverboard board route fails (PLAN.md §6.3) |
| **RTK GNSS receiver:** Quectel **LC29H(EA)** breakout with USB-UART | 1 | $30–60 | Chosen to start. NMEA mode. UM980 is the drop-in upgrade (see note below). Source: [AliExpress 1005006724660554](https://www.aliexpress.com/i/1005006724660554.html) |
| **L1/L2/L5** multiband GNSS antenna + ground plane | 1 | $40–80 | Covers L1/L5 for the LC29H now and L2 for a later UM980 or F9P |
| ~~LSM6DSO breakout, Raspberry Pi Pico (bench/proto)~~ | — | — | Not needed: no perfboard stage, and the safety MCU is the IOTA's own RP2040 (PLAN.md §5) |
| *Later, if skid steer is bad:* swivel casters, ~150–200 mm | (2) | $20–40 | Or printed forks + TPU tyres. Phase 1 uses the stock fixed front wheels |
| E-stop, NC mushroom, IP65 | 1 | $10–20 | Wired directly into the hardware chains |
| Hall sensors + magnets (bumper/lift) | 4–6 | $10 | e.g. A3144/DRV5032 + N52 discs |
| 7S charger (29.4 V, 3–5 A) | 1 | $25–50 | Off-board charging |
| Connectors: XT60/XT90 or Anderson, sealed outdoor connectors, glands, vent membrane | — | $40–60 | |
| Fuses + holders (main, per-VESC, logic) | — | $15 | |
| Wire: 12–14 AWG silicone (power), shielded multicore (halls) | — | $30 | |
| Aluminium plate/extrusion for the electronics plate / VESC heatsink | — | $20–40 | |
| Filament: ASA/PETG, TPU | — | $40–60 | |
| **Safety/Power board** fab + assembly (rev A + rev B) | 5+5 | $60–150 | See PLAN.md §5 |
| Optional: rain sensor | 1 | $5–15 | |
| Optional: blade RPM sensor (hall + magnet on blade boss, or current clamp) | 1 | $10 | Restores spin-up check |

**Estimated spend:** about $400–650 with salvaged hoverboard motors and board, the LC29H(EA) and two safety-board revisions. Add ~$150–250 for the VESC fallback, or ~$100 to upgrade to a UM980.

## RTK receiver options

OpenMower's `xbot_driver_gps` accepts **UBX or NMEA**, so the receiver doesn't have to be u-blox. It does have to output an RTK-fixed NMEA GGA (quality 4).

| Receiver | Bands | Approx. | Verdict |
|---|---|---|---|
| **Unicore UM980** | L1/L2/L5, all constellations | $100–150 | **Upgrade path.** Equal to or better than the F9P (triple-band, fast fix, copes better under partial sky). Configured with Unicore commands, not u-center. Runs through the NMEA path. |
| Unicore UM982 | Same, plus dual antenna | $150–200 | UM980 plus heading from two antennas. Not needed, since OpenMower gets heading from motion and the IMU. |
| Generic ZED-F9P | L1/L2 | $150–250 | The safe choice: the exact receiver OpenMower is configured and tested with. |
| **Quectel LC29H(EA)** | L1/L5 | $30–60 | **Chosen to start.** RTK capable and cheap, but weaker under trees and at lower update rates. Upgrade to the UM980 if the fix quality isn't good enough in the yard. |
| NEO-6Q / EM060K GNSS | L1, no RTK | owned | Not usable for navigation. The EM060K's GNSS is kept for anti-theft tracking. |

## Hub motor selection guide

Hoverboard motors are generic parts sold by spec, not by brand. Hundreds of resellers sell near-identical motors. Buy to this checklist:

1. **Size:** **standard 6.5"**. The stock solid tyre is cut off and replaced with a **printed TPU lug tyre** (see PLAN.md §3.1).
   - Smaller is better here: lower speed per duty point gives finer low-speed control, more torque at the ground, and more odometry ticks per metre.
   - These are also by far the most common and cheapest hoverboard motors.
   - 8.5"/10" pneumatic motors are only worth it if the lawn is very rough or soft.
2. **Rating:** 36 V, 250–350 W per motor (marketing number; all are similar).
3. **Hall sensors:** must have them (5-wire signal lead: 5 V, GND, Ha, Hb, Hc). Some also have a temperature wire, which is useful but optional.
4. **Axle:** single-sided axle with flats and a clamp/bracket included or available. The flats are what stop the axle rotating in your printed bracket. Measure the axle diameter and flat width before designing the bracket.
5. **Buy a matched pair** from one listing. Left and right motors are the same; one is just mounted mirrored.
6. **Brakes:** not needed. VESC handles regen braking.

**Where to get them:**
- **Second-hand off-road hoverboards** (marketplace, e-waste, kerbside). Often the cheapest source of a matched pair, and you can keep the batteries for cells. Check bearings for play and halls with a meter before buying.
- **E-waste:** dead standard hoverboards are everywhere and usually free or nearly free. The motors are rarely what failed.
- **New:** AliExpress/eBay search term "6.5 inch hoverboard hub motor 36V 350W hall". Robot-builder listings often include the axle clamps.

**On arrival:**
- Measure Kv: spin the motor and measure the back-EMF, or let VESC motor detection do it. This sets the `duty_per_mps` estimate.
- Check pole pairs (usually 15).

**Plan B (if hall-FOC at low duty is too jerky):** encoder-equipped hub servo motors such as ZLTECH 8" with a ZLAC8015D dual driver (RS485/CAN), at about $300–400 a set. Smooth at very low speed with fine odometry, but it needs a new ROS driver (see PLAN.md §9).
