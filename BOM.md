# Bill of Materials

Prices are rough USD street prices (AliExpress/hobby-store level) as of late 2026. **Owned** = already on hand.

## Actual spend (running total)

Only purchases made for this project. Items already owned beforehand aren't counted.

| Date | Item | Qty | Paid | Notes |
|---|---|---|---|---|
| 2026-12-13 | Razor Hovertrax, sold as "broken" | 2 | $30 total | Source of 4× 6.5" hub motors (24 V system). Boards are split master/slave, **LKS32MC088C6T8** MCU (Linko, Cortex-M0): no community firmware, so we write our own (lks32-hoverboard). Battery is 24 V 2.3 Ah sealed lead-acid: no cells to harvest. Spare motors cover a 4WD option |
| 2026-12-14 | DALY smart BMS, Li-ion 7S 24 V 40 A, RS485 + CAN | 1 | $53.41 | Robot pack BMS. Common port (regen goes back into the pack), 40 A discharge, passive balancing 100 ± 30 mA. RS485 lets the IOTA read per-cell data. Set OV 4.20 V/cell (4.10 V if the wheel boards' OV margin is tight), UV 2.9 V, balance start ~4.00 V, cell-diff alarm 50 mV. The 10S BMS on hand (IC marked B425A, undocumented) can't be set to 7S |
| 2026-12-15 | Intel AX210NGW Wi-Fi 6E + Bluetooth 5.2 "desktop kit" (RESFNSE), with 10 dBi antennas | 1 | $23.11 | Listing price; confirm against the order. WiFi for the phone link (RC app) and Bluetooth for the BMS. M.2 2230 E-key module; `iwlwifi` + `firmware-iwlwifi` on Debian 13. Bluetooth needs USB on the IOTA's M.2 E-key slot (check) |
| | **Total** | | **$106.52** | |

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
| ST-Link + USB-UART adapters | SWD flashing and debugging of the LKS32 wheel boards and the IOTA's RP2040 |
| Home Assistant, lawn WiFi | App/automation backend |

## To buy

| Item | Qty | Approx. | Notes |
|---|---|---|---|
| *Fallback:* VESC-firmware single ESC, 50 A class | (2) | $60–120 ea | Only if the LKS32 firmware route and the ZS-X11H fallback both fail (PLAN.md §6.2) |
| **RTK GNSS receiver:** Quectel **LC29H(EA)** breakout with USB-UART | 1 | $30–60 | Chosen to start. NMEA mode. UM980 is the drop-in upgrade (see note below). Source: [AliExpress 1005006724660554](https://www.aliexpress.com/i/1005006724660554.html) |
| **L1/L2/L5** multiband GNSS antenna + ground plane | 1 | $40–80 | Covers L1/L5 for the LC29H now and L2 for a later UM980 or F9P |
| *Later, if skid steer is bad:* swivel casters, ~150–200 mm | (2) | $20–40 | Or printed forks + TPU tyres. Phase 1 uses the stock fixed front wheels |
| E-stop, NC mushroom, IP65 | 1 | $10–20 | Wired directly into the hardware chains |
| Hall sensors + magnets (bumper/lift) | 4–6 | $10 | e.g. A3144/DRV5032 + N52 discs |
| 7S charger (29.4 V, 3–5 A) | 1 | $25–50 | Off-board charging |
| Connectors: XT60/XT90 or Anderson, sealed outdoor connectors, glands, vent membrane | — | $40–60 | |
| Fuses + holders (main, per wheel board, logic) | — | $15 | |
| Wire: 12–14 AWG silicone (power), shielded multicore (halls) | — | $30 | |
| Aluminium plate/extrusion for the electronics plate / wheel board heatsink | — | $20–40 | |
| Filament: ASA/PETG, TPU | — | $40–60 | |
| **Safety/Power board** fab + assembly (rev A + rev B) | 5+5 | $60–150 | See PLAN.md §5 |
| Optional: rain sensor | 1 | $5–15 | |
| Optional: blade RPM sensor (hall + magnet on blade boss, or current clamp) | 1 | $10 | Restores spin-up check |

**Estimated spend:** about $400–650 with the Hovertrax motors and boards, the LC29H(EA) and two safety-board revisions. Add ~$150–250 for the VESC fallback, or ~$100 to upgrade to a UM980.

## RTK receiver options

OpenMower's `xbot_driver_gps` accepts **UBX or NMEA**, so the receiver doesn't have to be u-blox. It does have to output an RTK-fixed NMEA GGA (quality 4).

| Receiver | Bands | Approx. | Verdict |
|---|---|---|---|
| **Unicore UM980** | L1/L2/L5, all constellations | $100–150 | **Upgrade path.** Equal to or better than the F9P (triple-band, fast fix, copes better under partial sky). Configured with Unicore commands, not u-center. Runs through the NMEA path. |
| Unicore UM982 | Same, plus dual antenna | $150–200 | UM980 plus heading from two antennas. Not needed, since OpenMower gets heading from motion and the IMU. |
| Generic ZED-F9P | L1/L2 | $150–250 | The safe choice: the exact receiver OpenMower is configured and tested with. |
| **Quectel LC29H(EA)** | L1/L5 | $30–60 | **Chosen to start.** RTK capable and cheap, but weaker under trees and at lower update rates. Upgrade to the UM980 if the fix quality isn't good enough in the yard. |
| NEO-6Q / EM060K GNSS | L1, no RTK | owned | Not usable for navigation. The EM060K's GNSS is kept for anti-theft tracking. |

## Motor Plan B

If our wheel firmware can't drive the Hovertrax motors smoothly at mowing speed, the fallback is encoder-equipped hub servo motors such as ZLTECH 8" with a ZLAC8015D dual driver (RS485/CAN), at about $300–400 a set. They're smooth at very low speed with fine odometry, but need a new ROS driver (PLAN.md §6.2).
