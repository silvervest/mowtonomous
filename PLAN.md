# Autonomous Ryobi Mower — Plan

Convert a **Ryobi OLM1840BL** (18V ONE+ HP, 40 cm, brushless, ~17 kg) into an RTK-guided robot mower. The target feature set is roughly an Ecovacs GOAT, minus auto-docking. The software base is **OpenMower (v1 software path)**, running bare metal.

Background research, with citations: [`research/openmower-fit.md`](research/openmower-fit.md). Parts list: [`BOM.md`](BOM.md).

---

## 1. Goals

| Feature | Approach | Phase |
|---|---|---|
| Self-driving, differential rear drive | 2× hoverboard hub motors on a salvaged hoverboard mainboard (EFeru FOC firmware, speed mode), stock fixed front wheels (skid steer). Casters later if needed | 2 |
| Centimetre positioning | Quectel LC29H(EA) RTK (NMEA mode; UM980 is the upgrade path) + AUSCORS NTRIP, fused with IMU and odometry (`xbot_positioning`) | 3 |
| Geofencing, zones, no-go areas | OpenMower map (mowing / navigation / obstacle polygons), edited in openmower-gui or openmower-app | 3–4 |
| Coverage mowing (stripes, edges) | OpenMower `slic3r_coverage_planner` + FTC local planner | 4 |
| Obstacle detection and avoidance | OAK-D Lite: pause on obstacle first, then costmap-based avoidance | 5 |
| Physical collision detection | Floating cover / bumper with hall sensors → emergency inputs | 5 |
| Lift / tilt / e-stop safety | RP2040 emergency latch + hardware cutoffs that don't depend on firmware | 2 |
| App: control, schedule, status | Home Assistant (`ha_openmower` via MQTT) + map editor web app | 6 |
| Remote access, anti-theft tracking | Tailscale; EM060K LTE failover; HA device_tracker; lift alarm; independent tracker using the EM060K's own GNSS | 6–7 |
| Rain hold | HA weather + optional onboard rain sensor | 7 |

**Out of scope:** auto-docking and charging (batteries are swapped by hand), motorized cutting height (set by bracket hole position).

## 1a. MVP first

**Principle:** build the least-effort version that mows the lawn autonomously and safely, then upgrade only what turns out to be bad in practice. The rest of this document describes the full design. This section decides what is built first.

**MVP:** the mower follows an RTK-guided coverage path inside a recorded boundary, with the blade running, while **you supervise** with the e-stop in reach.

| Area | MVP (build now) | Later (only if needed or wanted) |
|---|---|---|
| Front wheels | Stock Ryobi fixed wheels, skid steer | Printed casters → active steering |
| Drive tyres | Stock 6.5" hoverboard tyres (try them first) | Printed TPU lug tyres (§3.1) |
| Motor control | Salvaged hoverboard board + EFeru FOC + `hoverboard_foc` driver | VESC fallback |
| Safety MCU | **Pico on perfboard/protoboard** + LSM6DSO breakout, v1 firmware fork | Custom safety/power PCB (§5) |
| Blade cutoff | Relay/opto driven by the Pico GPIO with a pull-down, **RP2040 hardware watchdog** (a hang resets the chip, pins go to input, blade off), hardware e-stop in series | Dynamic (charge-pump) enable, hardware tilt switch, blade RPM sensing |
| Emergency inputs | E-stop + 2 lift/tilt microswitches | Floating-cover bumper with hall sensors |
| Power | 7S pack, off-the-shelf 12 V and 5 V buck modules, fuses, manual motor-power switch + e-stop contactor/MOSFET module | Integrated power stage with soft-start and current sensing on the PCB |
| GNSS | LC29H(EA) + AUSCORS | UM980 |
| Host software | IOTA, Ubuntu 24.04 + ROS-O, OpenMower built from source | — |
| Map / control | openmower-gui in a browser | HA integration, schedules, notifications |
| Obstacles | **None.** Supervised mowing only, lawn cleared before each mow | OAK-D pause, then avoidance |
| Connectivity | WiFi | EM060K LTE, Tailscale, anti-theft |
| Enclosure | A sealed off-the-shelf project box | Printed integrated bay |

**Safety requirements S1–S3 and S7 (§5.3) apply to the MVP in full.** The MVP may only differ in *how* they're met (hardware watchdog instead of the dynamic enable). The blade stays off until they pass. **The MVP is never left unattended:** that needs obstacle detection (S5) first.

**MVP done when:** the whole lawn is mowed on RTK from the GUI, with you watching, and the e-stop, lift and watchdog-kill tests pass.

---

## 2. Architecture

```
                         ┌───────────────────────────────────────────────┐
  AUSCORS NTRIP ────────►│ LattePanda IOTA (N150, Ubuntu 24.04, SSD)     │
  Home Assistant ◄─MQTT─►│  ROS-O (Noetic-compatible) + open_mower_ros   │
  Tailscale / LTE ──────►│  mosquitto · openmower-gui · obstacle node    │
                         └──┬─────────┬─────────┬─────────┬──────────────┘
                        USB │     USB │     USB │    USB3 │
                 ┌──────────▼──┐ ┌────▼─────────▼───┐ ┌──▼─────────┐
                 │ Safety/Power│ │ Hoverboard board │ │ OAK-D Lite │
                 │ board (RP2040)│ │ (EFeru FOC fork) │ └────────────┘
                 │ IMU, e-stop,  │ └──┬───────────┬───┘
                 │               │  hub motor L  hub motor R
                 │ blade enable  │                     ┌────────────┐
                 └──┬─────────┬──┘     LC29H(EA) ─USB─►│ (to IOTA)  │
                    │         │                        └────────────┘
         7S robot pack    opto-isolated enable
         (custom 18650)   ──► Ryobi blade controller (stock ONE+ batteries)
```

- **Two separate power domains.** The robot pack (7S) powers drive, compute and sensors. The stock Ryobi ONE+ batteries power only the blade. The two domains are linked only through an optocoupler or SSR.
- **The safety MCU has the final say over the blade and drive.** The host can request the blade. It can't force the blade on.

---

## 3. Mechanical

- **Handle:** removed. The front-top of the deck carries the e-stop, OAK-D hood and GNSS mast.
- **Rear drive:** standard 6.5" hoverboard hub motors with printed TPU tyres (§3.1), on printed or machined brackets that clamp the axle flats. Each bracket has **5 hole sets** that match the Ryobi's 25–75 mm cutting heights.
- **Front: stock fixed Ryobi wheels to start (skid steer).** Least effort: the stock front axle and height lever stay as they are.
  - Turning drags the front wheels sideways. To limit turf damage and the torque needed, **put the weight on the rear axle**: pack and electronics bay over or just behind the drive wheels, so the front carries as little load as possible.
  - Turn slowly. Tune OpenMower's turning speeds down and avoid fast spins on the spot.
  - **Upgrade path if it scrubs too much:** printed large swivel casters (150–200 mm, TPU tyres, proper trail). Active servo-steered front wheels after that. Design the front mount area so either can bolt on later.
- **GNSS antenna:** on a mast about 20–30 cm above the deck, on a ground plane, clear of the motors and the IOTA. Measure the antenna's offset from the centre of the rear axle precisely; it's a config value.
- **OAK-D Lite:** front-centre, tilted down 20–30°, in a hood with a clear window. Its ground view should start just ahead of the front wheels.
- **Bumper / floating cover:** a printed shell over the front half, on springs or magnets, with 2+ hall sensors. A push triggers a stop, a lift triggers a lift event.
- **Electronics bay:** sealed enclosure (ASA/PETG) with cable glands and a vent membrane. Mount the hoverboard board on an aluminium plate as a heatsink for its MOSFETs.
- **Materials:** ASA or PETG for anything in the sun, TPU for tyres and bumpers, SLA for small precise sensor mounts. No PLA outdoors.
- **Mass target:** under 26 kg all-up. Keep the centre of gravity low and biased towards the rear (drive) axle; see Front above.

### 3.1 Printed drive tyres
- **Base:** cut the stock solid rubber tyre off the 6.5" motor and print a TPU tyre that fits over the bare rotor rim.
- **Size:** target ~190–210 mm outer diameter (lug tips) and ~60–80 mm wide. That is wider than the stock tyre for flotation on soft lawn, and lugs give a bigger effective radius than the 165 mm rim.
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
   - 7S → **12 V / 3 A** for the IOTA (it accepts 10–15 V on its PH2.0-4 input)
   - 7S → **5 V / 3 A** for the GNSS, fans and USB hub if needed
   - 3.3 V LDO for logic
4. **Measurement:** INA226 (or similar) on the pack and on the motor bus. Divider on the pack voltage into an RP2040 ADC, in the 0.13-compatible arrangement the firmware expects.
5. **MCU:** RP2040 + QSPI flash + USB-C (or a USB header to the IOTA), with SWD broken out. **Use the OpenMower 0.13 pin map wherever practical**, so the v1 firmware ports with minimal changes.
6. **IMU:** LSM6DSO on SPI0 (GP4–7), mounted near the board's centre and away from the regulators.
7. **Emergency inputs:** 4× hall/switch inputs (stop or lift), ESD-protected and pulled up to 3.3 V, on sealed connectors.
8. **Blade enable chain (hardware):**
   - **Dynamic enable:** the RP2040 outputs a ~1 kHz square wave, and a charge pump or retriggerable one-shot turns that into a DC enable. If the MCU freezes high or low, the blade drops out.
   - In series with: hardware e-stop contact, hardware tilt switch (optional), blade-arm jumper/key.
   - **Output:** optocoupler or PhotoMOS SSR into the Ryobi enable circuit. Fully isolated, since it sits in a different power domain.
   - Status LED and a readback of the actual chain state into the RP2040.
9. **E-stop:** a mushroom NC switch that drops the motor bus enable and the blade chain directly. The RP2040 also reads its state.
10. **Extras:** buzzer, NeoPixel status LED, rain sensor input, 2× spare GPIO/ADC, and an isolated input to measure blade battery voltage (stretch goal).
11. **Connectors:** USB to IOTA, 12 V out to IOTA, 5 V out, motor board power, hall/emergency inputs, e-stop, Ryobi enable (isolated), IMU orientation marked on the silkscreen.

### 5.2 Firmware (fork of OpenMower `v1-fw`, `Firmware/LowLevel`)
- New `HW_` pin-map block for this board.
- `PACKET_SERIAL` → USB CDC.
- **Add a `mow_requested` field to the heartbeat**, or a new packet ID (change both sides).
- `blade_enable = mow_requested && !emergency_latch && heartbeat_age < 500 ms`. Output the dynamic square wave only while that is true.
- Drive-OK output: on when there's no emergency latch and the heartbeat is fresh.
- Remove the sound module. Keep charging logic disabled or unpopulated.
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

### 5.4 Blade battery handling
- Phase 1: when blade RPM or current drops (stretch: isolated measurement of the blade battery voltage), pause mowing and notify through HA. The user swaps batteries and resumes.
- The OpenMower spin-up check is disabled (`mower_spinup_rpm: 0`) until a blade RPM sensor exists.

---

## 6. Motors and drive

- **Motors:** standard 6.5" hoverboard hub motors, 36 V / ~350 W class, hall-sensored, with printed TPU tyres (§3.1; see `BOM.md` for selection criteria).
- **Speed range (estimate):** with ~0.6 m effective circumference at 7S, top speed is ≈ 3.5–4 m/s. Mowing is 0.3–0.4 m/s ≈ 30–40 wheel RPM.

> **Current direction (2026-12-13):**
> - **Motors:** 4× 160 mm hub motors from 2× Razor Hovertrax Brights (24 V).
> - **Controllers:** their own LKS32MC088 split boards, running **completely new custom firmware** (sinusoidal hall drive + speed loop + serial command interface + timeout).
> - **Reference and firmware:** the [lks32-hoverboard](https://github.com/silvervest/lks32-hoverboard) repository (stock-firmware RE in `re/FINDINGS.md`).
> - **Board pairing (2026-12-14):** each Hovertrax's master + slave pair drives one pair of wheels.
>   - The slave has no regulator of its own: its 13.4 V rail comes from the master's buck over the link connector's `12` pin. So the link cable is split: **`12` and `G` stay connected master ↔ slave**, while each board's `R1`/`T1` goes to its own RP2040 UART (board `T1` → RP2040 RX, board `R1` → RP2040 TX, plus a common ground).
>   - The slave powers up only once the master's buck is on and its firmware holds the P3.2 latch. The power button has to be bridged, or "pressed" by the RP2040, so the master comes on with the motor bus switch (latch circuit still to be traced).
>   - 4WD later: the second Hovertrax pair is wired the same way.
> - **Fallbacks, in order:** ZS-X11H drivers + Pico (closed-loop speed, imitating the VESC protocol), then budget VESCs.
>
> §6.1–6.2 below describe the original EFeru plan. It doesn't apply to these boards (the LKS32 isn't supported by EFeru), but the driver-side ideas carry over.

### 6.1 Controller: salvaged hoverboard mainboard + EFeru FOC firmware
- **Board:** one hoverboard mainboard drives both motors. It must be the **single-mainboard type (STM32F103 / GD32F103)** that [EFeru hoverboard-firmware-hack-FOC](https://github.com/EFeru/hoverboard-firmware-hack-FOC) supports. Split boards (one per wheel, usually GD32F130) need RoboDurden's Gen2 firmware instead; treat those as a fallback.
- **Flashing:** SWD with an ST-Link. Unlock the read protection first; this erases the stock firmware.
- **Firmware config (our fork):**
  - `VARIANT_USART` on the sideboard UART (3.3 V logic). **The sideboard connector also carries ~15 V; leave that pin unconnected.**
  - `TANK_STEERING`, so the two command values are left and right wheel speed.
  - **`CTRL_MOD_REQ = SPD_MODE`:** closed-loop speed control. Commands are wheel RPM, which removes the low-duty smoothness problem of duty-cycle control.
  - Battery set to 7 cells; undervoltage and overvoltage thresholds set for 7S.
  - Phase and DC current limits around 15 A per motor (tune on the bench).
  - Serial command timeout ≈ 200–500 ms, so motors stop if the host dies. Disable inactivity auto power-off.
  - The board's power latch and button: bridge it so the board powers up whenever the safety board's motor bus switch is closed.
- **Firmware patch:**
  - Add **cumulative hall-transition counters** per wheel (about 90 per wheel revolution, ~150 ticks/m with the printed tyre) to the feedback frame, alongside the measured speeds, battery voltage and board temperature.
  - Add a fault/status byte.
- **Odometry:** hall ticks feed `ticks_per_m`, calibrated by driving a measured 10 m. RTK + IMU fusion covers the coarse resolution.

### 6.2 ROS driver (open_mower_ros fork)
- New `xesc_type: hoverboard_foc` in `xesc_driver.cpp`, next to `xesc_mini` / `xesc_2040` / `xesc_yfr4`.
- `mower_comms_v1` uses separate left and right `XescInterface`s. The new driver keeps **one shared serial connection per port** (a small registry keyed by device path). The left and right interface objects write into a shared command frame and read their own half of the feedback.
- **No change to `velReceived`:** OpenMower passes m/s as "duty", and the driver converts it to wheel RPM (`rpm = v / circumference × 60`, circumference as a param). The duty-scale patch isn't needed.
- Status mapping: tacho ← hall counter, RPM ← measured speed, voltage ← battery, temperature ← board temperature, fault bits → status.
- Command frames go out at ≥ 20 Hz, well inside the firmware's serial timeout.

### 6.3 Fallback
- **2× single VESC-firmware ESCs** using OpenMower's existing `xesc_mini` (VESC) driver, plus a `duty_per_mps` scale patch in `velReceived`. Use this if the board is a split type, is unreliable, or overheats.
- **Plan B for motors:** ZLTECH-style encoder hub servo motors (needs yet another driver).

### 6.4 Go/no-go bench test before building the chassis
- Hoverboard board + both motors at 7S, in speed mode, driven from a script over serial.
- Check smooth 30 RPM under a hand-braked load.
- Check that a serial timeout stops the motors.
- Check that hall counts are consistent forward and back.

---

## 7. Software

### 7.1 Host OS
- **Ubuntu 24.04** on the IOTA's SSD. Headless, with SSH, Tailscale and ModemManager (LTE failover with a lower route metric than WiFi).
- **ROS:** ROS-O ("ROS One") packages for noble from `ros.packages.techfak.net`.
- **Workspace:** `open_mower_ros` (our fork) + source checkouts of `ublox`, `nmea_msgs`, `rtcm_msgs`. Built with `catkin` and rosdep.
- **Local Mosquitto** on 127.0.0.1:1883, which `xbot_monitoring` requires. Bridge it to the Home Assistant broker.
- **systemd units:** `openmower.service`, `openmower-gui.service`, `obstacle-node.service`.
- **Fallback if the ROS-O build fights back:** run the official image's rootfs under `systemd-nspawn`, which is OpenMower's own new approach. No Docker daemon.
- **Stable device names:** udev or `/dev/serial/by-id` for the safety board, the motor board's USB-UART and the GNSS receiver.

### 7.2 OpenMower config
- `HARDWARE_PLATFORM=1`, `MOWER=CUSTOM`, `custom_params.yaml` with:
  - serial ports for the safety board, the GPS, and the motor board. Left and right are both `xesc_type: hoverboard_foc`, on the same port.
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
| `open_mower_ros` | `hoverboard_foc` motor driver (§6.2); `mow_requested` in heartbeat |
| `hoverboard-firmware-hack-FOC` | 7S config, tank steering, speed mode, hall tick counters + status byte in feedback |
| `OpenMower` `v1-fw` | New HW pin map, USB CDC, dynamic blade enable, drive-OK output |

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
| | **Phases 0–4 are the MVP (§1a). Phases 5–7 pick from the "Later" column as needed.** | |
| **0. Bench bring-up** | Pico + LSM6DSO breakout. Identify the hoverboard board, flash EFeru FOC, run the §6.4 test. Install ROS-O + OpenMower on the IOTA. | Firmware port talks to `mower_comms_v1`. Motors hold 30 RPM smoothly. Workspace builds. |
| **1. Teardown and measure** | Remove the handle; trace the bail switch/safety key circuit with a meter; measure deck, wheel mounts, CoG. | Blade enable interface documented. Bracket geometry sketched. |
| **2. Drive base** | Rear motor brackets, motors, pack, safety board rev A (or perfboard), e-stop. **Blade removed.** | Teleop from the gamepad/GUI. S2 and S3 pass. Watchdog stops the robot when the host is killed. |
| **3. Localization and map** | LC29H(EA) + AUSCORS, IMU orientation, `ticks_per_m`, antenna offset. Record the perimeter and zones. | RTK fix holds across the whole lawn. Repeated returns to a marked point are within 5 cm. |
| **4. Autonomous mowing (blade on)** | Duty scale tuned, coverage paths, geofence tests. Refit the blade once S1 passes. | Full lawn mowed unattended (with you watching). S1 and S4 pass. |
| **5. Perception** | OAK-D node stage A, bumper, then stage B. | S5 and S6 pass. Hose, toy and box placed in the lawn are avoided or paused for. |
| **6. App and HA** | ha_openmower, dashboards, schedules, notifications, Tailscale, LTE failover. | Mow started from a phone off-site. Schedule runs. Alerts arrive. |
| **7. Polish** | Safety board rev B, rain sensor, blade RPM/battery sensing, anti-theft alarm, enclosure sealing. | Runs a month of weekly mows without intervention beyond battery swaps. |

---

## 9. Risks

| Risk | Impact | Mitigation |
|---|---|---|
| Hoverboard speed mode is jerky at ~30 RPM | Poor path tracking | Tune the FOC speed loop; VESC fallback; Plan B encoder hub servos |
| Salvaged board is a split/unsupported type, or fails | Delay | Check chip markings before relying on it; Gen2 firmware or the VESC fallback (§6.3) |
| Printed tyres slip on the rim or wear fast | Lost traction or odometry | Carrier-ring design; adhesive; stall test; reprint as a consumable |
| Skid-steer front wheels scrub turf or make turns unreliable | Lawn damage; heading error | Rear-biased weight; slow turns; trust IMU yaw over wheel odometry when turning; upgrade to casters |
| Small wheels bog in soft or wet lawn | Stuck mower | Wide tyre for flotation; don't mow when wet; 8.5" motors as fallback |
| ROS-O build breaks (`slic3r_coverage_planner` etc.) | Delays | Fix build or use the `systemd-nspawn` fallback |
| RTK float under trees or near the house | Position drift | Antenna placement; keep the zone away from obstructions; pause on fix loss (S4) |
| Ryobi blade enable isn't a simple signal | Blade interface redesign | Phase 1 teardown before the board design is frozen |
| v1 path deprecated upstream | Harder to merge upstream changes | Pin to a release tag; small fork; watch upstream |
| Recycled cells mismatched / weak | Sag, BMS trips, fire risk | Capacity/IR test and match cells; fuse; BMS with temperature sensing; charge outside the mower |
| Grass clippings and moisture in electronics | Failures | Sealed enclosure, glands, conformal coat the safety board |

---

## 10. Open questions

- [ ] Ryobi bail switch / safety key: signal level, polarity, and does the controller expect a specific sequence?
- [ ] AUSCORS: nearest station mountpoint, port/TLS, GGA requirement. Location in Australia is assumed, not yet confirmed.
- [ ] OpenMower Discord: v1 maintenance outlook, appetite for upstreaming a `hoverboard_foc` driver, anyone running on ROS-O.
- [ ] Which hoverboard board(s) are on hand: MCU marking, single vs split, sideboard UART pinout.
- [ ] Yard survey: total area, slopes, tree cover, separate zones and the transit paths between them.
