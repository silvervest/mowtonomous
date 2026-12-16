# Autonomous Ryobi Mower — Plan

Convert a **Ryobi OLM1840BL** (18V ONE+ HP, 40 cm, brushless, ~17 kg) into an RTK-guided robot mower. The target feature set is roughly an Ecovacs GOAT, minus auto-docking. The software base is **OpenMower (v1 software path)**, in Docker on the IOTA.

Background research, with citations: [`research/openmower-fit.md`](research/openmower-fit.md). Parts list: [`BOM.md`](BOM.md).

---

## 1. Goals

| Feature | Approach | Phase |
|---|---|---|
| Differential rear drive | 2× Hovertrax hub motors on their own LKS32 boards running our firmware (closed-loop speed, VESC-protocol subset), stock fixed front wheels (skid steer). Casters later if needed | 2 |
| Remote control from a phone, with live video | Web app served by the IOTA (§7.0): hold-to-drive joystick, blade arm/start, OAK-D Lite video | 2–3 |
| Lift / tilt / e-stop safety | RP2040 emergency latch + hardware cutoffs that don't depend on firmware | 3 |
| Centimetre positioning | Quectel LC29H(EA) RTK (NMEA mode; UM980 is the upgrade path) + AUSCORS NTRIP, fused with IMU and odometry (`xbot_positioning`) | 4 |
| Geofencing, zones, no-go areas | OpenMower map (mowing / navigation / obstacle polygons), edited in openmower-gui or openmower-app | 4–5 |
| Coverage mowing (stripes, edges) | OpenMower `slic3r_coverage_planner` + FTC local planner | 5 |
| Obstacle detection and avoidance | OAK-D Lite: pause on obstacle first, then costmap-based avoidance | 6 |
| Physical collision detection | Floating cover / bumper with hall sensors → emergency inputs | 6 |
| App: schedule, status | Home Assistant (`ha_openmower` via MQTT) + map editor web app | 7 |
| Remote access, anti-theft tracking | Tailscale; EM060K LTE failover; HA device_tracker; lift alarm; independent tracker using the EM060K's own GNSS | 7–8 |
| Rain hold | HA weather + optional onboard rain sensor | 8 |

**Out of scope:** auto-docking and charging (batteries are swapped by hand), motorized cutting height (set by bracket hole position).

## 1a. MVP first

**Principle:** build the least-effort version that mows the lawn safely, then upgrade only what turns out to be bad in practice. The rest of this document describes the full design. This section decides what is built first.

**MVP (decided 2026-12-14): a remote-controlled mower.** You drive it from a phone, in a web app served by the IOTA, watching the OAK-D Lite's video, and turn the blade on and off from the same app. You stay within sight of it, with the e-stop in reach. Autonomy (RTK, maps, coverage planning) comes after manual driving is proven. The MVP is built in two steps:

- **M1, RC driving (phase 2), no blade.** Proves what's most likely to disappoint before autonomy depends on it: traction and slopes, how much the fixed front wheels scrub in turns, motor heat and current under load, pack runtime, odometry quality. Speed loops get re-tuned under load here.
- **M2, RC mowing (phase 3).** Adds the safety board: e-stop, blade enable, lift/tilt. The blade goes back on once S1–S3 pass.

| Area | MVP (build now) | Later (only if needed or wanted) |
|---|---|---|
| Front wheels | Stock Ryobi fixed wheels, skid steer | Printed casters → active steering |
| Drive tyres | Printed 203 mm tyres (§3.1), needed to match the stock rear wheel height | Tread and material tweaks |
| Motor control | Hovertrax LKS32 boards with our firmware, through the IOTA's onboard RP2040 (dual UART bridge) | VESC fallback |
| Control | **Phone web app served by the IOTA** (§7.0): touch hold-to-drive joystick, speed cap, blade arm/start, live video | Physical sticks (Bluetooth gamepad, or the DJI RC-N3, §7.0); OpenMower takes over driving and the RC app stays as a manual mode |
| Video | OAK-D Lite, on-camera encoded, streamed into the web app | The same process becomes the obstacle node (§7.4) |
| Safety MCU | **The IOTA's onboard RP2040**, our own Pico SDK firmware (§5.2), wired through the safety/power PCB rev A (§5) | — |
| Blade cutoff (M2) | Dynamic (charge-pump) enable from the RP2040 into PhotoMOS contacts, with pull-downs, the **RP2040 hardware watchdog** (a hang resets the chip, pins go to input, blade off) and the hardware e-stop in series | Hardware tilt switch, blade RPM sensing |
| Emergency inputs | E-stop (M1), + 2 lift/tilt microswitches (M2) | Floating-cover bumper with hall sensors |
| Power | 7S pack, off-the-shelf 12 V and 5 V buck modules, fuses, manual motor-power switch + e-stop contactor/MOSFET module | Integrated power stage with soft-start and current sensing on the PCB |
| Host software | IOTA, Debian 13 minimal, the RC web service (Python) | OpenMower in Docker (phase 4 on) |
| GNSS | **None** | LC29H(EA) + AUSCORS, then UM980 |
| Obstacles | **None.** You drive and watch; the video is for viewing only | OAK-D pause, then avoidance |
| Connectivity | WiFi | EM060K LTE, Tailscale, anti-theft |
| Enclosure | A sealed off-the-shelf project box | Printed integrated bay |

**Safety requirements S1–S3, S7 and S8 (§5.3) apply to the MVP in full.** The MVP may only differ in *how* they're met (hardware watchdog instead of the dynamic enable). The blade stays off until S1–S3 pass. **The mower is only ever driven within sight**, never by video alone.

**MVP done when:** the whole lawn is mowed by remote control from the phone, and the e-stop, lift, link-loss and watchdog-kill tests pass.

---

## 2. Architecture

```
                    ┌──────────────────────────────────────────────────────┐
 AUSCORS NTRIP ────►│ LattePanda IOTA (N150, Debian 13, SSD)               │
 Home Assistant ◄──►│  MVP: RC web app · later: open_mower_ros in Docker   │
 Tailscale / LTE ──►│ ┌──────────────────────────────┐  LTE board (USB via │
                    │ │ onboard RP2040 = safety MCU  │  our board), USB3 ─►│ OAK-D Lite
                    │ │ wheel bridge + safety loop   │  USB ──► LC29H(EA)  │
                    │ └──────────────┬───────────────┘                     │
                    └────────────────┼─────────────────────────────────────┘
                     GPIO header, 2×18: IOTA mounts on the board
                    ┌────────────────▼──────────────────────────┐
                    │ Safety/power board (no MCU of its own)     │
                    │ IMU, INA226, RS485 ◄── DALY BMS            │
                    │ e-stop, emergency inputs, motor bus switch │
                    │ dynamic blade enable → PhotoMOS            │
                    └──┬──────────────┬──────────────┬───────────┘
            7S robot pack      UART + power     isolated enable
            (18650, BMS)       ▼          ▼     ──► Ryobi blade controller
                         wheel L        wheel R      (stock ONE+ batteries)
                      (LKS32 boards, our firmware)
```

- **Two separate power domains.** The robot pack (7S) powers drive, compute and sensors. The stock Ryobi ONE+ batteries power only the blade. The two domains are linked only through an optocoupler or SSR.
- **The safety MCU has the final say over the blade and drive.** The host can request the blade. It can't force the blade on.
- **The safety MCU is the IOTA's onboard RP2040 (decided 2026-12-14).** It's a separate microcontroller running our own firmware, so it keeps running and enforces the heartbeat if Linux hangs. If the IOTA loses power or comes off its header, pull-downs on the safety board turn blade and drive off. The protections that mustn't depend on any firmware stay in hardware: the e-stop cutting the motor bus and blade chain directly, the dynamic enable, and fail-safe defaults.

---

## 3. Mechanical

- **Handle:** removed. The front-top of the deck carries the e-stop, OAK-D hood and GNSS mast.
- **Rear drive:** the Hovertrax hub motors (§6) with printed tyres (§3.1), on printed or machined brackets that clamp the axle flats. Each bracket has **5 hole sets** that match the Ryobi's 25–75 mm cutting heights.
- **Front: stock fixed Ryobi wheels to start (skid steer).** Least effort: the stock front axle and height lever stay as they are.
  - Turning drags the front wheels sideways. To limit turf damage and the torque needed, **put the weight on the rear axle**: pack and electronics bay over or just behind the drive wheels, so the front carries as little load as possible.
  - Turn slowly. Tune OpenMower's turning speeds down and avoid fast spins on the spot.
  - **Upgrade path if it scrubs too much:** printed large swivel casters (150–200 mm, TPU tyres, proper trail). Active servo-steered front wheels after that. Design the front mount area so either can bolt on later.
- **GNSS antenna:** on a mast about 20–30 cm above the deck, on a ground plane, clear of the motors and the IOTA. Measure the antenna's offset from the centre of the rear axle precisely; it's a config value.
- **OAK-D Lite:** front-centre, tilted down 20–30°, in a hood with a clear window. Its ground view should start just ahead of the front wheels.
- **Bumper / floating cover:** a printed shell over the front half, on springs or magnets, with 2+ hall sensors. A push triggers a stop, a lift triggers a lift event.
- **Electronics bay:** sealed enclosure (ASA/PETG) with cable glands and a vent membrane. Mount the wheel boards on an aluminium plate as a heatsink for their MOSFETs.
- **Materials:** ASA or PETG for anything in the sun, TPU for tyres and bumpers, SLA for small precise sensor mounts. No PLA outdoors.
- **Mass target:** under 26 kg all-up. Keep the centre of gravity low and biased towards the rear (drive) axle; see Front above.

### 3.1 Printed drive tyres
- **Base:** cut the stock solid rubber tyre off the 160 mm motor and print a TPU tyre that fits over the bare rotor rim.
- **Size:** **203 mm (8") outer diameter**, matching the mower's stock rear wheels so the deck sits level and the cutting-height holes line up (2026-12-14). ~60–80 mm wide, wider than the stock hoverboard tyre for flotation on soft lawn. Over the ~160 mm motor that's about 20 mm of tyre per side, so a rigid carrier ring plus a TPU tread (below) suits it better than solid TPU.
- **Odometry at 203 mm:** circumference 0.638 m → **~141 hall ticks/m** (7.1 mm per tick); 1 m/s = 94 wheel rpm. The wheel firmware's `MOTOR_WHEEL_DIAMETER_MM` (and the lks32-hoverboard tools) are set to 203; re-measure the rolled circumference once the tyre is printed (drive a measured 10 m), then update the firmware constant and OpenMower's `ticks_per_m` together.
- **Effect of the bigger wheel:** ~21% less push at the ground for the same motor current (160/203), so slopes take more current. Mowing at 0.3–0.4 m/s is only ~28–38 wheel rpm, right where the wheel firmware hands over from low-speed to interpolated hall angle (~28–30 rpm), the least smooth region in the F3 bench tests. Check it under load in F6 and move the hand-over lower if needed.
- **Tread:** chevron or offset lugs 6–10 mm deep, in the style of commercial robot mower wheels. Orient the chevrons for forward traction, with open gaps between lugs so clippings and mud clear.
- **Material:** TPU 95A for durability (TPU 85A grips better but is harder to print and wears faster). Print sidewall-down with several walls, no infill voids in the lugs.
- **Retention:** the tyre has to transmit full motor torque.
  - Use an interference fit onto the rim profile (lips/grooves left by the stock tyre), plus polyurethane or flexible CA adhesive.
  - **Don't drill the rotor shell**: it carries the magnets.
  - Alternative: a rigid printed carrier ring (PETG-CF/ASA), keyed and bonded to the rim, with the TPU tread keyed onto the carrier. That makes tread swaps easy.
- **Test:** stall the motor at its configured current limit on a locked wheel and check for slip at the rim.

---

## 4. Electrical

### 4.1 Robot pack
- **7S** (25.9 V nominal, 29.4 V full), built from recycled 18650s + BMS. Matches OpenMower defaults. 8S would exceed the v2 logic module's 32 V rating, and the 0.13 board's ratings aren't a constraint since we don't use it.
- **Suggested 7S4P**: ~150 Wh with cells tested at ~1.5 Ah each, ~220 Wh at ~2.2 Ah. The 4 parallel strings keep the current per recycled cell modest. Go to 6P if the cells test below ~1.6 Ah or are mostly low-drain laptop cells.
- **BMS:** DALY smart BMS, Li-ion 7S 40 A, common port (so regen goes back into the pack), RS485 to the IOTA for per-cell data. Match cells by capacity and internal resistance before building.
- **Layout, welding and BMS hookup:** [docs/battery-pack.md](docs/battery-pack.md).
- **Charging:** off-board 7S charger (29.4 V CC/CV) through a keyed XT60/XT90 or Anderson connector.

### 4.2 Power budget (estimate)

| Load | Typical | Peak |
|---|---|---|
| LattePanda IOTA | 8–12 W | 20 W |
| OAK-D Lite | 3 W | 5 W |
| LC29H(EA) + antenna | <0.5 W | 0.5 W |
| Safety board, IMU, misc | 1–2 W | 3 W |
| LTE modem | 1 W | 3 W |
| Drive, 25 kg on grass at 0.3–0.4 m/s | 20–40 W | 500+ W (slope / stall, current-limited) |
| **Total** | **~35–60 W** | — |

Pack runtime is about 2–3 hours. **The blade batteries run out first** (about 40 minutes on two 5 Ah ONE+ packs), so the workflow is "mow → pause → swap blade batteries → resume". See §5.4.

### 4.3 Wiring rules
- Main fuse at the pack. Separate fuses for the motor board and for the logic supply.
- The motor power path goes through an e-stop-controlled cutoff with pre-charge (the motor board's input capacitors).
- Star ground at the safety board. Shielded and twisted hall-sensor leads, kept away from motor phases.
- Outdoor connectors throughout (JST-XH inside the enclosure, sealed connectors outside).

---

## 5. Safety / Power board (custom PCB)

### 5.1 Functional blocks

1. **Power input:** reverse-polarity protection (ideal-diode or P-FET), TVS, main input fuse holder.
2. **Motor bus switch:** high-side MOSFET switch (or contactor driver) with pre-charge. Its enable signal is the AND of the hardware e-stop chain and an RP2040 "drive OK" signal.
3. **Regulators:**
   - 7S → **12 V / 3 A** for the IOTA, into its **PH2.0-4 DC input (10–15 V)**. The IOTA's other input is USB-C PD at 15 V; we don't use it on the mower.
     - **Input range:** the pack runs ~20–29.4 V (2.9 V/cell under load to 4.2 V full), plus spikes from regen and motor switching. Use a buck rated ≥ 40 V in (60 V class preferred) with a TVS ahead of it.
     - **Fed from the logic side, not the motor bus:** the e-stop and drive enable cut the motors only, so the IOTA keeps running (and can shut down cleanly) after an emergency stop. Its own fuse, plus an LC filter against motor noise.
     - **Current:** LattePanda specifies a **24 W** supply, i.e. 2 A at 12 V. The 3 A buck (36 W) leaves headroom. JST PH contacts are rated ~2 A each, so wire **both pairs**: PH2.0-4 pinout is **1, 2 = GND; 3, 4 = VIN (+)**. Short 24 AWG leads, pins 1+2 and 3+4 joined at our end.
     - **USB loads count against the 24 W:** the IOTA's own ~20 W peak plus the OAK-D Lite (up to 5 W) and the GNSS can exceed it. If they do, power the OAK-D from the board's 5 V rail through its USB Y-adapter (data from the IOTA, power from the 5 V rail), which keeps the IOTA within its rating.
     - **Auto power-on:** set the IOTA's BIOS to power on when power is applied (AC-loss restore = on), so it boots when the pack is switched on. The header's SW pin covers a manual start.
     - **Both inputs can be live at once:** the IOTA picks the higher-voltage input and switches seamlessly (hot-swappable, per LattePanda's docs). On the mower a USB-C PD charger (15 V) plugged in for bench work takes over from our 12 V without a reboot, and the mower can be unplugged from it the same way.
   - 7S → **5 V / 3 A** for the GNSS, fans and USB hub if needed
   - 3.3 V LDO for logic
4. **Measurement:** INA226 (or similar) on the pack and on the motor bus, on the I2C bus. Divider on the pack voltage into the RP2040's ADC (GP26).
5. **MCU: none on this board.** The safety MCU is the **IOTA's onboard RP2040**, reached through its GPIO header (item 12). This board carries the series resistors, ESD protection, pull-downs and level-appropriate interfaces for it, plus an SWD debug header for that RP2040.
6. **IMU:** LSM6DSO on I2C (GP6/7, 100–400 kHz), mounted on this board near the robot's centre and away from the regulators.
7. **Emergency inputs:** 3× hall/switch inputs (lift/tilt/stop), ESD-protected, pulled up to 3.3 V and RC-filtered, on sealed connectors. Wire them so a broken wire reads as "emergency".
8. **Blade enable chain (hardware):**
   - **Dynamic enable:** the RP2040 outputs a ~1 kHz square wave, and a charge pump or retriggerable one-shot turns that into a DC enable. If the MCU freezes high or low, the blade drops out.
   - In series with: hardware e-stop contact, hardware tilt switch (optional), blade-arm jumper/key.
   - **Output:** PhotoMOS SSR contacts into the Ryobi enable circuit. Fully isolated, since it sits in a different power domain. The bail switch is a signal-level microswitch (thin handle wiring; replacement parts are sold as microswitches, 2026-12-14), so a PhotoMOS (e.g. 60 V / 0.5 A class) can stand in for it. **Rev A provides 3 independent channels**, with footprints for either form A (NO) or form B (NC) parts, to cover a bail switch with redundant NO+NC contacts plus a start button.
   - Status LED and a readback of the actual chain state into the RP2040.
9. **E-stop:** a mushroom NC switch that drops the motor bus enable and the blade chain directly. The RP2040 also reads its state.
10. **Extras:** status LED (GP28). All 17 exposed RP2040 pins are used, so buzzer, rain sensor, more LEDs and other non-critical I/O go on a small **I2C I/O expander** (e.g. TCA9534/PCA9555). Isolated blade-battery voltage input as a stretch goal. Nothing safety-critical goes through the expander.
11. **Connectors:** IOTA header socket (item 12), LTE board USB pass-through, 12 V out to IOTA (a PH2.0-4 with the IOTA's pinout, 1–2 GND, 3–4 VIN, so the cable is straight-through), 5 V out, motor board power + UART to each wheel master, emergency inputs, e-stop, BMS RS485, Ryobi enable (isolated), SWD debug header for the IOTA's RP2040, IMU orientation marked on the silkscreen.
12. **The IOTA mounts on this board (decided 2026-12-15):** a full **2 × 18, 2.54 mm socket** on this board takes the IOTA's GPIO header directly (match the IOTA header's gender and height), with standoffs so the header doesn't carry the IOTA's weight. No ribbon. Every header pin is available:
    - **Wheel L and R UARTs** (GP0/1, GP4/5), routed through the board to each wheel board's link connector (`R1 T1 G`; `12` stays master ↔ slave only), with series resistors and ESD protection.
    - **BMS RS485:** an auto-direction transceiver on this board, fed from the IOTA's own serial port (TXD/RXD = COM1, `/dev/ttyS0`) **if those pins are 3.3 V or 5 V logic** (check below). Otherwise from a PIO UART on GP2/3, since both RP2040 hardware UARTs are taken by the wheels.
    - **LTE USB pass-through:** the header's 4-pin USB group (bottom row, columns 1–4: 5V, D−, D+, GND) is brought out to a 4-pin connector on this board that the LattePanda 4G LTE board (DFR1249, M.2 B-key 3042 + nano-SIM) plugs into, the same as it would on the IOTA.
      - D−/D+ as a short 90 Ω differential pair with no stubs; USB ESD protection optional (the DFR1249 has its own).
      - That group's 5V goes only to the LTE connector. Never join it to the other header 5V pin or to our 5 V rail.
      - **Check with the DFR1249 in hand:** its connector type and pin order, and where it physically sits once the IOTA is mounted on this board.
    - **Safety signals and the I2C bus** (pin map below).
    - **S0** (OS running) into the RP2040, so power is only cut once the OS is down (§7.1). Check its voltage level first and divide it down if above 3.3 V.
    - **SPK+/SPK−:** brought out to a speaker connector for warning and alarm sounds (optional).
    - **IOTA GPIO header** (2.54 mm, 2 × 18, from the LattePanda IOTA docs' I/O page). Columns 1–18, left to right:
      - Top row: SPK+, SPK−, TXD, RXD, GND, 5V, GP0, GP1, GP2, GP3, GP4, GP5, GP6, GP26, GP27, GP28, 3.3V, RST
      - Bottom row: 5V, D−, D+, GND, S0, S3, GP7, GP8, GP9, GP10, GP11, GP12, GP13, RUN, SWCLK, SWDIO, GND, SW
      - RP2040 GPIOs are 3.3 V only, not 5 V tolerant.
    - **Check before layout: TXD level.** With the IOTA running and nothing connected, measure TXD (top row, column 3) against GND (column 5). About 3.3 V or 5 V = logic level, so the BMS goes on `ttyS0`. Negative (−5 to −12 V) = RS-232 levels, so the BMS stays on the RP2040. LattePanda's docs don't give the level: they say only that TXD/RXD come straight from the super I/O chip (COM1 / `ttyS0`, up to 115200 baud), which suggests logic level but doesn't prove it. On `ttyS0`, also turn off the BIOS's serial console redirection (the docs list it as supported) and Debian's `serial-getty@ttyS0`, so nothing is printed to the BMS at boot.
    - **RP2040 pin map** (all 17 exposed pins used):

      | Pin | Function |
      |---|---|
      | GP0 / GP1 | Wheel L: UART0 TX → board `R1`, RX ← board `T1` |
      | GP2 / GP3 | BMS not on the RP2040: GP2 = S0 readback, GP3 = power-fail input (§5.1 item 14). BMS on the RP2040: PIO UART TX / RX, with S0 and power-fail on the I/O expander |
      | GP4 / GP5 | Wheel R: UART1 TX / RX |
      | GP6 / GP7 | I2C1 SDA / SCL: IMU, INA226, I/O expander |
      | GP8 | Blade dynamic enable (~1 kHz square wave) |
      | GP9 | Drive enable: motor bus switch + wheel master power-on (pull-down = off) |
      | GP10 | Blade chain readback |
      | GP11 / GP12 / GP13 | Emergency inputs 1–3 |
      | GP26 | Pack voltage (ADC) |
      | GP27 | E-stop state readback (slow; the pin's 100 nF is fine) |
      | GP28 | Status LED (slow) |
      | RUN, SWCLK, SWDIO | SWD debug header on this board |
      | SW | Panel power button for the IOTA (pull low = press) |

    - **Other header notes:**
      - The first flash of the RP2040 goes over SWD (BOOTSEL isn't on the header); after that the firmware's 1200-baud reset into the bootloader works.
      - RST (pull low = reset the whole IOTA) and S3 are left unconnected.
      - Don't power anything through the header's 5V outputs (0.5 A and 1.2 A, never to be joined); the IOTA has its own 12 V input.
      - **GP26–28 each have a 100 nF capacitor to ground** for the ADC: only analog or slow signals there (as in the pin map), never UART, I2C or PWM.
      - The RP2040 pins come out raw (no series resistors), so this board provides the series resistors and ESD protection.
13. **Wheel master power-on:** a PhotoMOS contact across each master's `S+ S-` (button), driven by the motor-bus enable. Still to measure: the voltage across `S+`/`S-` open, and the current closed.
14. **Power-loss handling (decided 2026-12-16).** The mower will lose power without warning: switched off, BMS cut-off (undervoltage, overcurrent, short), pack pulled or a connector shaken loose. (The e-stop isn't one of them: it cuts only the motors.) Three layers; **layers 1 and 3 are committed, layer 2 is optional** (decide before layout):
    - **Layer 1: planned power-offs are clean (committed).**
      - **Soft main switch.** The panel switch doesn't carry power. It drives a soft-latch on this board's main logic power path (pack → 12 V and 5 V bucks), like a PC power button:
        - Switch on: the latch closes and the IOTA boots (BIOS set to power on when power is applied, §5.1 item 3).
        - Switch off: the RP2040 sees the request and asks the IOTA to shut down. A **keep-alive** output holds the latch until **S0** shows the OS is down (plus a short delay), then releases it.
        - **Hardware backstop:** the latch opens by itself ~60 s after switch-off even if the keep-alive is stuck on, so a hung RP2040 or IOTA can't keep the mower powered forever.
      - **Shut down before the BMS trips.** The RP2040 reads pack voltage (GP26) and requests a clean shutdown at ~3.1 V/cell (21.7 V, under load, debounced), well above the BMS's 2.9 V/cell cut-off. The app warns first, at ~3.3 V/cell.
      - **Pins:** switch sense and keep-alive go on the I2C I/O expander (not time-critical; the backstop covers a failure). S0 is read on GP2 if the BMS doesn't need it for the PIO UART, otherwise on the expander (§5.1 item 12).
    - **Layer 2: hold-up supply for sudden cuts (optional).**
      - A supercapacitor bank on the IOTA's 12 V rail only, isolated by an ideal diode so it can't feed back into the pack, the motors or the other rails.
      - When input power disappears, it carries the IOTA through a normal shutdown (~5 s on Debian). **Sizing:** ~15 s × 12 W ≈ 180 J, used between 15 V and the IOTA's 10 V minimum, so **~3 F**. E.g. 6 × 2.7 V 22 F cells in series (≈ 3.7 F, 16.2 V rated), with cell balancing, a charge-current limit, and a 15 V charge ceiling.
      - A **power-fail comparator** on the board's input tells the RP2040 (GP3, free unless the BMS needs the PIO UART), which tells the IOTA to shut down at once.
      - Covers BMS trips and pulled packs. Without it, those cuts fall to layer 3.
    - **Layer 3: an OS that survives the cuts that get through (committed, §7.1).**

**Tooling (decided 2026-12-14):** KiCad, fabricated and assembled by JLCPCB, so parts come from JLC's basic library where possible (extended where needed). Rev A goes straight to a PCB, with no perfboard stage.

### 5.2 Firmware (IOTA RP2040: our own, Pico SDK)
The bridge firmware in `firmware/rp2040-bridge` grows into the safety firmware. It's written on the Pico SDK; no fork of OpenMower's Arduino/PlatformIO `v1-fw`.
- **USB CDC ports to the host:** Wheel L, Wheel R, BMS (RS485 pass-through, only if the BMS can't go on the IOTA's own `ttyS0`, §5.1 item 12), and a **control port** carrying the safety protocol: heartbeat, mow request, emergency state, IMU, pack/bus measurements.
  - RC MVP: a simple protocol of our own between the RC service and the firmware.
  - Phase 4: implement OpenMower's v1 low-level protocol on the control port, so `mower_comms_v1` works unchanged. Add a `mow_requested` field to the heartbeat, or a new packet ID (change both sides).
- **Two cores:** core 0 runs USB and the UART bridging; core 1 runs the safety loop (emergency inputs, heartbeat age, blade and drive enables, IMU). The hardware watchdog covers both: a stalled core stops being fed and the chip resets.
- `blade_enable = mow_requested && !emergency_latch && heartbeat_age < 500 ms`. Output the dynamic square wave only while that is true.
- Drive enable: on when there's no emergency latch and the heartbeat is fresh.
- **The safety loop sits in the drive path:** on an emergency or a stale heartbeat it stops forwarding host bytes to the wheels and sends them zero-speed commands itself, at frame boundaries (so the wheel ports forward whole VESC frames, not raw bytes), as well as dropping the drive enable.
- **Default state at power-up and reset: blade off, drive off.**

### 5.3 Safety requirements (test each one)

| # | Requirement | Verified by |
|---|---|---|
| S1 | Blade stops within 3 s of e-stop, lift, tilt, heartbeat loss, MCU reset or MCU hang | Bench test with a blade-speed sensor |
| S2 | Wheels stop on e-stop without firmware involvement | Bench test with the RP2040 held in reset |
| S3 | Blade can't start at power-on or after reset without an explicit mow request | Power-cycle tests |
| S4 | Leaving the geofence or losing RTK fix for more than N seconds → stop and pause | Field test (GNSS antenna covered) |
| S5 | Person/animal detected within X m → blade off and stop | Field test with a mannequin/dummy, never a person |
| S6 | Bumper hit → stop, reverse, re-plan | Field test |
| S7 | **The blade stays physically removed until S1–S3 pass** | Process rule |
| S8 | Remote control: wheels stop within 0.5 s of releasing the joystick, of the phone's heartbeat stopping (app closed, phone locked, WiFi lost) or of the RC service dying; the blade stops on the same events (S1 timing). Blade start needs arm then start | Field test: release, lock the phone, turn off WiFi, kill the service, pull the IOTA's power |

### 5.4 Blade battery handling
- Phase 1: when blade RPM or current drops (stretch: isolated measurement of the blade battery voltage), pause mowing and notify through HA. The user swaps batteries and resumes.
- The OpenMower spin-up check is disabled (`mower_spinup_rpm: 0`) until a blade RPM sensor exists.

---

## 6. Motors and drive

- **Motors:** 160 mm (6.5") hub motors from 2× Razor Hovertrax Brights (24 V system, 15 pole pairs, hall-sensored), with printed 203 mm tyres (§3.1). Two drive the rear wheels; the other two are spares or a later 4WD option.
- **Speed range (estimate):** 203 mm wheel (0.638 m circumference). Unloaded top speed ≈ 15.4 rpm/V × 29.4 V ≈ 450 rpm ≈ 4.8 m/s, far above need. Mowing is 0.3–0.4 m/s ≈ 28–38 wheel rpm.

### 6.1 Controllers: the Hovertrax LKS32 boards with our firmware
- **Boards:** each Hovertrax has a master + slave pair of LKS32MC088 boards, one per wheel. No community firmware exists for this MCU, so we write our own from scratch on the LKS32 SDK: [lks32-hoverboard](https://github.com/silvervest/lks32-hoverboard).
- **Firmware:** sinusoidal hall drive with angle interpolation, a closed-loop speed controller, hall odometry, a serial command timeout and protections. Built as two images, master and slave (the slave has no pack-voltage sensing).
- **Host protocol:** a VESC-protocol subset (FW_VERSION, GET_VALUES, SET_DUTY at 115200), so OpenMower's existing `xesc_mini` driver drives each wheel unmodified. The duty value is taken as the wheel's target speed in m/s (1.0 = 1 m/s), matching what OpenMower sends. Odometry comes from the absolute tacho count.
- **Wiring, per pair:**
  - The slave has no regulator of its own: its 13.4 V rail comes from the master's buck over the link connector's `12` pin. So the link cable is split: **`12` and `G` stay connected master ↔ slave**, while each board's `R1`/`T1` goes to its own RP2040 UART through the safety board (board `T1` → RP2040 RX, board `R1` → RP2040 TX, plus a common ground).
  - The slave powers up only once the master's buck is on and its firmware holds the P3.2 latch. The safety board "presses" the master's power button with a PhotoMOS (§5.1 item 13) when the motor bus switch closes (latch circuit still to be traced).
  - 4WD later: the second Hovertrax pair is wired the same way.
- **Odometry:** ~141 hall ticks/m at 203 mm (§3.1), calibrated by driving a measured 10 m. RTK + IMU fusion covers the coarse resolution.
- **Firmware phases:** F0–F3 done (tooling, bring-up, first spin, closed loop, bench-tested to ±1 rpm unloaded). F4 (host protocol) written, awaiting its bench test. F5 protections, F6 OpenMower integration and tuning under load.

### 6.2 Fallback
- **ZS-X11H drivers + a Pico** running a closed-loop speed controller that speaks the same VESC subset.
- Then **2× single VESC-firmware ESCs** with OpenMower's `xesc_mini` driver, plus a `duty_per_mps` scale patch in `velReceived` (real VESCs treat duty as duty).
- **Plan B for motors:** ZLTECH-style encoder hub servo motors (needs yet another driver).

### 6.3 Go/no-go bench test before building the chassis
- Both wheels on our firmware at 7S, driven over the IOTA's RP2040 bridge with `lksvesc.py`.
- Check smooth 30 rpm under a hand-braked load.
- Check that a serial timeout stops the motors.
- Check that hall counts are consistent forward and back.

---

## 7. Software

### 7.0 Remote-control web app (MVP)
**Built: [`rc/`](rc/)** (2026-12-16), running on the IOTA as `mower-rc.service` at `http://<iota>:8080/`. Drives board 1 from a phone. Uses Debian's aiohttp + pyserial, one 50 Hz thread per wheel port, and a heartbeat timeout of 300 ms. Releasing the joystick stops the wheel in ~0.3 s; losing the link stops it in ~0.6 s, so S8's 0.5 s still needs the timeout cut to ~0.2 s. Token authentication is off for now (private LAN/tailnet); setting a token in `/etc/mower-rc.toml` turns it on.
- **Backend:** a small Python service on the IOTA (systemd unit), with its own built-in web server. It owns both wheel serial ports and speaks the VESC subset our wheel firmware implements (`lksvesc.py` from lks32-hoverboard is the starting point). It also talks to the safety firmware on the IOTA's RP2040 through its control port (heartbeat, emergency state, blade request; §5.2).
- **Frontend:** a single page (installable PWA) opened on the phone over WiFi. Joystick → linear and angular speed → per-wheel speeds, the same mixing as `mower_comms_v1`. Shows wheel speeds, currents, faults, pack voltage, and per-cell BMS data over RS485 once the pack is built.
- **Link safety (S8):**
  - Hold-to-drive: releasing the joystick sends zero.
  - The phone sends a heartbeat over a WebSocket every ~100 ms. The service commands zero speed if it misses them for ~300 ms. The wheel firmware's own command timeout is the backstop if the IOTA or the service hangs.
  - Speed cap, starting at 0.5 m/s, raised once it handles well.
  - Blade (M2): arm, then start; off on any link loss, joystick-independent; the e-stop and the safety MCU cut it whatever the software does.
- **Video:** OAK-D Lite through the depthai SDK, encoded on the camera (MJPEG first, the simplest to put in a page; H.264/WebRTC later if latency bothers). Only one process can own the OAK-D, so this video service grows into the obstacle node (§7.4) rather than running beside it.
- **Input:** touch controls in the page to start. Later, optionally:
  - A Bluetooth phone-clip gamepad, read through the browser's Gamepad API (reliable on Android Chrome). Little extra work.
  - The user's **DJI RC-N3** (sticks + phone holder). Not usable from the browser: plugged into a phone it is the USB host and talks Android accessory mode, which only DJI's app uses ("none detected" on a Gamepad API tester, 2026-12-14). It would need a native Android app speaking DJI's protocol, or a small USB host board (e.g. Pi Zero) on the controller reading the sticks and forwarding them over WiFi. On a PC it enumerates as a USB device (RC-N1 simulator projects read its sticks), so the stick data is reachable.
- **When OpenMower arrives (phase 4):** it takes over the wheel ports. Driving by hand then goes through OpenMower (its joystick/teleop for area recording), and the RC service is retired or rebuilt on top of OpenMower as a manual mode.

### 7.1 Host OS
- **Debian 13 (trixie), minimal install**, on the IOTA's SSD (decided 2026-12-15). Headless, no desktop. Chosen for fast boot: no cloud-init, snapd or network-wait to strip out.
- **Base services:**
  - SSH, key-only.
  - Tailscale.
  - WiFi on ifupdown; NetworkManager + ModemManager manage only the LTE modem (the Quectel EM05 fitted to the DFR1249). The carrier (ALDImobile on Telstra, APN `mdata.net.au`) is IPv6-only, so LTE never holds a default route while WiFi is up. When WiFi drops, a reconcile timer adds the LTE route and sends all traffic through the home gateway as a Tailscale exit node, which also provides IPv4. Set up and tested 2026-12-16: [iota/failover](iota/failover/README.md).
- **Fast boot:**
  - IOTA BIOS: fast boot on, the SSD as the only boot device, boot-menu delay 0.
  - No unit waits for `network-online.target`. The RC app listens on all interfaces from start-up and is reachable whenever WiFi comes up.
  - Boot time isn't a safety question: the RP2040 holds drive and blade off until the IOTA's heartbeat starts.
- **Docker** (docker.com's Debian packages) runs the ROS side from phase 4:
  - OpenMower: the official `open_mower_ros` amd64 image, pinned to a release tag. If we need code changes, build our own image from our fork.
  - Obstacle node (§7.4): its own container, ROS Noetic base + depthai.
  - Host networking for both, so ROS, MQTT and the web services see each other on localhost. Serial devices are passed in by their stable names.
  - Mosquitto on 127.0.0.1:1883 (`xbot_monitoring` requires it), also a container, bridged to the Home Assistant broker.
  - Started by `docker compose` with `restart: unless-stopped`.
- **Native (outside Docker):** the RC web app (§7.0) as a systemd unit; picotool and openocd, so the RP2040 can be reflashed from the IOTA.
- **Stable device names:** udev rules give the RP2040's CDC ports and the GNSS fixed names (`/dev/mower-wheel-l`, `/dev/mower-wheel-r`, `/dev/mower-bms`, `/dev/mower-ctrl`, `/dev/mower-gnss`).
- **Power loss (decided 2026-12-16):** layers 1–2 are on the board (§5.1 item 14). This is layer 3, committed: the OS has to survive the cuts that still get through.
  - **Shutdown requests:** a small service on the IOTA listens on the RP2040's control port and runs `systemctl poweroff` when asked (soft switch off, low pack, power-fail).
  - **Write as little as possible to the root filesystem:**
    - journald in RAM (`Storage=volatile`), with a size cap. Logs worth keeping are sent off the mower (HA or a syslog host) instead.
    - `noatime` on every filesystem. `/tmp` on tmpfs.
    - No swap file.
    - Docker's logs capped (`json-file` with `max-size`) or in RAM.
  - **Separate `/data` partition** for everything that must persist and changes often: maps, config the app writes, Docker volumes (OpenMower's state, Mosquitto). The root filesystem changes only for updates; Docker's image store stays on root, since images change only on updates.
    - Everything is on the IOTA's onboard **eMMC** (128 GB): EFI, ext4 root (`noatime`), and `/data` (ext4, 6 GB, `noatime`, `nofail`) on the former swap partition, retyped as a Linux filesystem so systemd no longer auto-activates it as swap. No swap.
    - The **NVMe** (Corsair MP600 Core Mini, 1 TB) isn't needed for now: it adds power draw (against the 24 W budget), heat and another power-loss risk. It comes back, with its own mount, if the mower starts recording large amounts of video (e.g. a training dataset for perception).
  - **Repair at boot:** `fsck.repair=yes` on the kernel command line, so a dirty filesystem is repaired automatically rather than stopping at an emergency shell.
  - **Applied on the IOTA 2026-12-16**: journald in RAM (64 MB cap), `noatime`, no swap (and no hibernate resume), `/data`, `fsck.repair=yes`, GRUB menu timeout 0. `/tmp` is tmpfs by default on Debian 13. Still to do: the shutdown service (needs the RP2040 control port) and Docker log caps (when Docker goes on).
  - **The storage itself:** neither the eMMC nor a consumer NVMe drive has power-loss protection, so a cut mid-write can corrupt more than the journal can recover. Rare writes are the defence, which is why the root on the eMMC stays nearly read-only and the busy writes go to `/data`.
  - **Later, if corruption ever shows up:** a read-only root (writes go to a RAM overlay, only `/data` stays writable). Not first, because it makes software updates more fiddly.

### 7.2 OpenMower config
- `HARDWARE_PLATFORM=1`, `MOWER=CUSTOM`, `custom_params.yaml` with:
  - serial ports for the safety firmware's control port, the GPS, and the two wheels. Left and right are both `xesc_type: xesc_mini`, each on its own port (`/dev/mower-wheel-l`, `/dev/mower-wheel-r`).
  - wheel distance, `ticks_per_m`, the antenna offset, the datum
  - power thresholds for 7S
  - emergency input config
  - `mower_spinup_rpm: 0`
  - leave the mower ESC unset
- NTRIP: AUSCORS host, port, mountpoint and credentials. Pick the nearest CORS station; the client supports NTRIP v2 and TLS. Pick a mountpoint that streams RTCM3 MSM messages with **L5/E5a** signals, since the LC29H only uses L1/L5.

### 7.2a GNSS receiver: Quectel LC29H(EA)
- **Mode:** OpenMower GPS protocol **NMEA** (not UBX). Required output: GGA with fix quality 4 (RTK fixed) or 5 (float). Add RMC/VTG if the driver uses them; check `xbot_driver_gps`'s NMEA parser for the sentences it consumes.
- **Setup:** configure with Quectel's PAIR/PQTM NMEA commands (output rate, enabled sentences, baud), saved to flash. Run as a rover with RTCM3 corrections in over the same serial port.
- **Check:** maximum RTK output rate for the EA variant. Aim for 5–10 Hz; if it's only 1 Hz, confirm that `xbot_positioning`'s fusion copes (it leans on the IMU and odometry between fixes).
- **Known limits:** dual-band L1/L5 only, so slower to fix and less robust under trees than the UM980 or F9P. Treat it as a cheap way to get the whole pipeline working.
- **Upgrade path:** UM980 is the same NMEA path, so a swap means a config change only. **Buy an L1/L2/L5 antenna now** so it carries over.
- **Connection:** USB-UART breakout (e.g. Waveshare LC29H board) to the IOTA.

### 7.3 Fork changes (keep small, upstream if accepted)

| Repo | Change |
|---|---|
| `open_mower_ros` | `mow_requested` in the heartbeat (§5.2). Nothing for the wheels: they use `xesc_mini` as is. Built into our own image from the fork's Dockerfile |

### 7.4 Obstacle node (OAK-D Lite)
- Python, using the **depthai SDK directly**. The depthai-ros ROS 1 branch is stale.
- **Stage A, pause:**
  - Stereo depth → count points inside a 3D box ahead of the mower (about 0.4–1.0 m ahead, wider than the deck, 3–40 cm above the grass, with ground fitted or masked).
  - Above a threshold: publish `mower_logic:mowing/pause` to `/xbot/action`. Clear for N seconds: publish `continue`.
  - On-camera YOLO (person, dog, cat) for S5, with a larger stop radius.
- **Stage B, avoid:** publish a PointCloud2 to the local costmap's obstacle layer and turn on `check_obstacles` in the FTC planner. Then evaluate whether the mower routes around obstacles or reports blocked. That may need more planner work.
- Debug: MJPEG stream of the annotated camera view, embedded in the HA dashboard.

### 7.5 Home Assistant
- MQTT bridge: local Mosquitto → HA broker.
- `ha_openmower` (HACS): `lawn_mower` entity, buttons, sensors, device_tracker.
- Automations: schedules, rain hold (weather forecast + rain sensor), blade-battery-swap notification, lift/theft alert with GPS position, "not finished by sunset" notification.
- Dashboard: map/position, camera stream, battery, RTK fix quality, state.

---

## 8. Phases and exit criteria

| Phase | Work | Exit criteria |
|---|---|---|
| | **Phases 0–3 are the MVP (§1a): remote control. Phases 4–5 add autonomy; 6–8 pick from the "Later" column as needed.** | |
| **0. Bench bring-up** | Wheel firmware F0–F5 on the LKS32 boards (lks32-hoverboard). RP2040 bridge flashed on the IOTA. Debian 13 on the IOTA (§7.1). | Both wheels hold 30 RPM smoothly and answer drive commands through the IOTA's bridge. Command timeout stops them. |
| **1. Teardown and measure** | Remove the handle; trace the bail switch/safety key circuit with a meter; measure deck, wheel mounts, CoG. | Blade enable interface documented. Bracket geometry sketched. |
| **2. RC driving (M1)** | Rear motor brackets, motors, pack, e-stop and motor-power switch. RC web app with joystick and OAK-D video (§7.0). **Blade removed.** | Drives the whole lawn smoothly from the phone. S2 and S8 (drive part) pass. Slopes, turning scrub, motor current/heat and runtime measured; speed loops re-tuned under load (wheel firmware F6). |
| **3. RC mowing (M2)** | Safety/power board rev A with the safety firmware on the IOTA's RP2040: lift/tilt switches, blade enable, IMU. Blade arm/start in the app. Refit the blade once S1–S3 pass. | Whole lawn mowed by remote control. S1–S3 and S8 pass. |
| **4. Localization and map** | OpenMower (Docker) on the IOTA. LC29H(EA) + AUSCORS, IMU orientation, `ticks_per_m`, antenna offset. Record the perimeter and zones. | RTK fix holds across the whole lawn. Repeated returns to a marked point are within 5 cm. |
| **5. Autonomous mowing** | Duty scale tuned, coverage paths, geofence tests. | Full lawn mowed autonomously (with you watching). S4 passes. |
| **6. Perception** | OAK-D node stage A, bumper, then stage B. | S5 and S6 pass. Hose, toy and box placed in the lawn are avoided or paused for. |
| **7. App and HA** | ha_openmower, dashboards, schedules, notifications, Tailscale, LTE failover. | Mow started from a phone off-site. Schedule runs. Alerts arrive. |
| **8. Polish** | Safety board rev B, rain sensor, blade RPM/battery sensing, anti-theft alarm, enclosure sealing. | Runs a month of weekly mows without intervention beyond battery swaps. |

---

## 9. Risks

| Risk | Impact | Mitigation |
|---|---|---|
| Wheel speed is rough at ~28–38 rpm (the low-speed → interpolated hand-over) | Poor path tracking | Re-tune under load in F6; move the hand-over lower; fallbacks in §6.2; Plan B encoder hub servos |
| Our wheel firmware can't be made reliable (protections, heat, low-speed smoothness under load) | Delay | Fallbacks in §6.2: ZS-X11H + Pico, then VESCs |
| Printed tyres slip on the rim or wear fast | Lost traction or odometry | Carrier-ring design; adhesive; stall test; reprint as a consumable |
| Skid-steer front wheels scrub turf or make turns unreliable | Lawn damage; heading error | Rear-biased weight; slow turns; trust IMU yaw over wheel odometry when turning; upgrade to casters |
| Small wheels bog in soft or wet lawn | Stuck mower | Wide tyre for flotation; don't mow when wet; 8.5" motors as fallback |
| Upstream OpenMower image changes or drops amd64 | Delays | Pin the image tag; build our own image from the fork's Dockerfile |
| RTK float under trees or near the house | Position drift | Antenna placement; keep the zone away from obstructions; pause on fix loss (S4) |
| Ryobi blade enable isn't a simple signal | Blade interface redesign | Phase 1 teardown before the board design is frozen |
| v1 path deprecated upstream | Harder to merge upstream changes | Pin to a release tag; small fork; watch upstream |
| Recycled cells mismatched / weak | Sag, BMS trips, fire risk | Capacity/IR test and match cells; fuse; BMS with temperature sensing; charge outside the mower |
| Grass clippings and moisture in electronics | Failures | Sealed enclosure, glands, conformal coat the safety board |

---

## 10. Open questions

- [ ] Ryobi bail switch / safety key: confirmed signal-level microswitch (2026-12-14). Still to check at teardown: how many contacts (single NO, or NO+NC redundant), the voltage across them, and whether the controller expects a sequence (e.g. bail held, then start button). The 3 PhotoMOS channels on rev A are meant to cover any of these.
- [ ] AUSCORS: nearest station mountpoint, port/TLS, GGA requirement. Location in Australia is assumed, not yet confirmed.
- [ ] OpenMower Discord: v1 maintenance outlook, appetite for upstreaming `mow_requested`, state of the amd64 image.
- [ ] Yard survey: total area, slopes, tree cover, separate zones and the transit paths between them.
