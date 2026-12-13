# OpenMower fit for a custom Ryobi OLM1840BL robot conversion

Research date: 2026-12-09. Sources are the GitHub repos as of that date:
`ClemensElflein/open_mower_ros` main @ `f8dca4e` (2026-11-29, latest release v1.5.0, 2026-11-21),
`ClemensElflein/OpenMower` main and branch `v1-fw`, `xtech/fw-openmower-v2`, `xtech/xbot_framework`,
`ClemensElflein/OpenMowerOS`, `ClemensElflein/openmower.de` (docs source), `cedbossneo/openmower-gui`,
`vermut/ha_openmower`, plus Radxa and LattePanda docs and the ROS-O apt repo.
"(unverified)" marks claims I could not confirm from a primary source. "(estimate)" marks my own arithmetic.

---

## Summary and recommendations

**Background that shapes every answer.** OpenMower now has two low-level architectures:

- **v1 (legacy, "HARDWARE_PLATFORM=1")**: a Raspberry Pi 4 with the 0.9–0.13 mainboard as a HAT. A Pico (RP2040) on the board
  handles IMU, emergency inputs, voltages and charging, and talks COBS packets over a Pi UART. **The host drives the three
  xESCs directly over three more Pi UARTs** and the GPS over a fourth. ROS node: `mower_comms_v1`.
- **v2 (current, "HARDWARE_PLATFORM=2")**: an xCore module (STM32H723 + Raspberry Pi CM4/CM5 slot + IMU + Ethernet switch).
  The STM32 firmware (ChibiOS) owns the ESCs, GPS, IMU, charger and safety, and talks to ROS over Ethernet/UDP with
  `xbot_framework`. ROS node: `mower_comms_v2`. Docs recommend v2 for new builds.

Both are still supported in `open_mower_ros` main. For this build, the v1 software path is the one that fits.

| # | Question | Recommendation |
|---|---|---|
| 1 | Mainboard power / pack | **7S** (29.4 V full, 21–23 V empty). The v1 0.13 board uses a MAX20405 buck (firmware caps charge cutoff at 36 V "limited by MAX20405"), 35 V input bulk caps and an 11:1 ADC divider (36.3 V full scale). Firmware defaults are 7S. The v2 logic module is rated 7–32 V, so 8S (33.6 V) is over spec there. xESC is 40 V max. All battery thresholds are ROS params (`ll/services/power/*`), which are pushed to the MCU. 7S also keeps hoverboard-motor top speed sane. |
| 2 | Mainboard vs custom MCU | **Skip the mainboard. Run the v1 Pico firmware (branch `v1-fw`, `Firmware/LowLevel`) on the LattePanda IOTA's RP2040 or a Pico**, with an LSM6DSO breakout, a divider for battery and dock voltage, and wired lift/stop inputs. Porting effort is small (about 1–2 days, estimate): a new pin map, `PACKET_SERIAL` → USB `Serial` on the IOTA, sound off. Add a blade-enable output (Q6). The v2/xbot firmware is STM32H723 + ChibiOS + Ethernet-only and is **not** a realistic RP2040 port. |
| 3 | Host computer | Core code has no Pi dependency. Every serial port is a ROS param. The Pi assumptions (`/dev/ttyAMA0..5`, `config.txt` uart overlays) live only in per-mower param files and Docker scripts. On a non-Pi host, use USB serial: ZED-F9P over native USB, each VESC via its USB or a USB-UART, the RP2040 via USB CDC. Pin each with `/dev/serial/by-id` paths in `custom_params.yaml`. **LattePanda IOTA is the better fit**: x86, Ubuntu 22.04/24.04 tested by the vendor, onboard RP2040 already on USB, 3× USB 3.2 for the OAK-D. It needs a 10–15 V buck from the pack. ROCK 5T works but has no official Ubuntu (Radxa ships Debian 12 + 6.1 vendor kernel; Armbian has a board config). Pick it only if you need its M.2 B-key 4G slot. |
| 4 | Bare metal | open_mower_ros is **ROS 1 Noetic only**: images are `ros:noetic-ros-base-focal`, with no ROS 2 branch or issue. Official deploy is a container (OpenMowerOS v2 = Pi OS + Docker Compose/Dockge pulling `ghcr.io/clemenselflein/open_mower_ros`, amd64+arm64). A new Buildroot OS runs the same tree via `systemd-nspawn`. The README documents a source build (`rosdep` + `catkin_make`) for Noetic. **Recommended: Ubuntu 24.04 + ROS-O ("ros-one") debs from ros.packages.techfak.net (amd64/arm64 noble), then build the workspace from source.** All heavy deps exist there (mbf_costmap_nav, robot_localization, grid_map, twist_mux, rosbridge, imu_tools…). Build `ublox`, `nmea_msgs` and `rtcm_msgs` from source. Effort 1–3 days, medium risk (compiler/Boost/PCL drift in `slic3r_coverage_planner` and friends, unverified). Avoid Ubuntu 20.04: EOL, untested on N150, no RK3588 image. Fallback that is still not Docker: `systemd-nspawn` of the official image rootfs, as OpenMower's own new OS does. |
| 5 | Motor controllers | Supported: `xesc_mini` (VESC protocol, **any VESC-firmware ESC over UART**), `xesc_2040` ("very experimental"), `xesc_yfr4`. xESC2 mini is rated **10 A / 40 V**. Hoverboard hubs at 7S will probably run on any VESC with hall-sensored FOC. Two catches: **(a) OpenMower sends m/s straight through as duty cycle** (`speed = linear.x ± …`, clamped to ±1), so a hub motor whose 100 % duty is ~4–5 m/s would drive ~4× too fast. Patch one scale factor in `mower_comms_v1` or use geared motors. **(b)** Torque on slopes may exceed 10 A (estimate). **Least effort:** two single VESC-firmware controllers (≥20 A, one UART each; dual boards need CAN forwarding, which the driver does not implement) plus the duty-scale patch. Lowest software risk overall: geared BLDC motors like the stock YardForce ones on xESC2 mini/VESC. Hoverboard FOC firmware plus a new bridge is more work. |
| 6 | Blade | v1: `ll/_service/mow_enabled` sets a duty of ±1 on the mower xESC over UART. If no `mower_xesc/xesc_type` param exists, the mower ESC is skipped (nullptr) and the rest still runs. **Simplest safe design:** add a "mow requested" field to the host→RP2040 heartbeat. In the RP2040, drive an optocoupler/relay output = requested AND no emergency latch AND heartbeat < 500 ms old. Put a hardware E-stop in series. Set `mower_spinup_rpm: 0` (default 2000 would fail with no RPM feedback). Blade RPM/current feedback needs an extra sensor (open question). |
| 7 | Obstacle avoidance | **None active by default.** move_base_flex has a costmap with an `obstacle_layer` but no observation sources, and the FTC local planner has `check_obstacles: false`. Hook 1: add a PointCloud2/LaserScan source to `obstacle_layer` and set `check_obstacles: true`. FTC then returns `RET_BLOCKED`, recovery runs, then mowing **pauses with NAVIGATION_ERROR**. Hook 2 (simpler): publish `std_msgs/String "mower_logic:mowing/pause"` / `"…/continue"` on `/xbot/action`, or set dynamic-reconfigure `mower_logic/manual_pause_mowing`. depthai-ros only has a stale `noetic` branch (last commit 2025-03) and no ROS-O package, so plan on a small rospy node using the depthai Python SDK. |
| 8 | Home Assistant | Core has no HA discovery. `xbot_monitoring` publishes JSON to MQTT: `robot_state`, `sensors/*`, `map`, `actions`, `position`, `params`. It also connects to a **required local broker at 127.0.0.1:1883** plus an optional external broker. HA side: community HACS integrations `vermut/ha_openmower` (lawn_mower entity, ~20 action buttons, sensors, device_tracker) and `mkaaaaaay/mowbite-ha` (newer, richer). Both talk over MQTT. |
| 9 | openmower-gui | Go + web app on :4006: live map, draw/edit mowing, navigation and obstacle polygons, set docking point, clear/replace map (calls `mower_map_service/*`), status/IMU/GPS/wheel-tick views, settings, logs, flashing helpers, optional MQTT/HomeKit. Last commit 2026-03-22; now billed as "for Mowgli/OpenMower". Settings and restart features assume Docker/podman. The official `xtech/openmower-app` (map editor, :3000) is the maintained alternative. |

**Overall fit:** good, if you accept a small fork. Use v1 software (`HARDWARE_PLATFORM=1`, `MOWER=CUSTOM`) with:
(1) the v1 LowLevel firmware re-pinned for the RP2040, with a blade-enable output added;
(2) a duty-scale patch in `mower_comms_v1` (or geared motors);
(3) a ROS-O build on Ubuntu 24.04.
Everything else (GPS/RTK, positioning, planning, MQTT/HA, map tools) works unchanged.

---

## 1. Mainboard power and pack voltage

**v1 0.13 mainboard (OpenMower `v1-fw` branch, `Hardware/OpenMowerMainboard/`)**
- 5 V buck: `MAX20405AFOD/VY+` (`dcdc.kicad_sch`). The firmware clamps `v_charge_cutoff` to 36 V with the comment "Rated max. limited by MAX20405" and `i_charge_cutoff` to 5 A ("limited by D2/D3 Schottky"). Source: `Firmware/LowLevel/src/main.cpp:613-614`.
- Input bulk cap part number `GVM1V681M1010` (680 µF; the "1V" code is a 35 V rating, decoded from the part number) in `dcdc.kicad_sch`. With 8S at 33.6 V that cap is at 96 % of rating. 7S at 29.4 V leaves margin.
- Voltage sensing: `VIN_R1 10k / VIN_R2 1k` → 11:1 divider into the 3.3 V ADC, so **36.3 V full scale**. Charge current via 3 mΩ shunt, gain 100 (`main.cpp:54-57, 776-779`).
- Firmware defaults are 7S: `v_charge_cutoff 30.0`, `v_battery_cutoff 29.0`, `v_battery_empty 22.0`, `v_battery_full 28.4` (`Firmware/LowLevel/src/datatypes.h:232-236`).
- Battery connector notes: P+ always on, switched P+, C+ charge input, battery NTC wires (`RobotConnectors.kicad_sch` text labels).

**v2 hardware**
- `xtech/hw-module-logic` README: "Input Voltage 7V – 32V". `xtech/fw-openmower-v2` README lists robot variants Universal-5S (21 V), Universal-7S (29.4 V) and Universal-8S (33.6 V). 8S is above the logic module's 32 V rating, so it would need another carrier.
- `robots/include/universal_7s_robot.hpp`: full = 7×4.2, empty = 7×3.3, absolute min = 7×3.0.
- `hw-module-xesc` README: xESC2 mini "10 A / 40 V continuous", SMCJ33CA TVS on the carrier.

**Are thresholds configurable?** Yes, as ROS params in namespace `ll/services/power`: `battery_full_voltage`, `battery_empty_voltage` (dock after 20 s below), `battery_critical_voltage` (dock immediately), `battery_critical_high_voltage`, `charge_critical_high_voltage`, `charge_critical_high_current`.
Sources: `config/mower_config.sh.example` ("Voltages for battery…"), `src/open_mower/params/hardware_specific/YardForce500/params_v2.yaml`, docs `content/en/docs/Knowledge-Base/configuration/universal-board-configuration/index.md`.
In v1, `mower_comms_v1` copies these into the `ll_high_level_config` packet (`v_battery_cutoff/empty/full`, `v_charge_cutoff`, `i_charge_cutoff`), and the Pico stores them in LittleFS (`mower_comms.cpp:594-658`, `ll_datatypes.h`).

**Recommendation: 7S.**
- It matches every OpenMower default (YardForce 7S, Universal-7S).
- It stays under every component limit with margin.
- It gives 21–29.4 V, which suits 36 V-nominal hoverboard motors at reduced speed (good for a mower).
- Suggested params for a 7S Li-ion pack: full 29.0, empty 24.0, critical 23.0, critical_high 29.6. Tune them to the cells.

## 2. Mainboard firmware vs a bare RP2040

**What the v1 Pico firmware does** (`OpenMower` branch `v1-fw`, `Firmware/LowLevel/src/main.cpp`, Arduino-Pico/earlephilhower via PlatformIO, `platformio.ini`):
- **Host link:** COBS + CRC16 packets on `PACKET_SERIAL = Serial1` at 115200 baud (`main.cpp:43, 420`).
- **Packet types** (`open_mower_ros/src/mower_comms_v1/src/ll_datatypes.h`):
  - `LL_STATUS` (status bits, emergency bits, v_charge, v_system, charge current, battery %), every 100 ms
  - `LL_IMU` (accel, gyro, mag), every 20 ms
  - `LL_UI_EVENT`
  - `HIGH_LEVEL_CONFIG_REQ/RSP`
  - host→LL `LL_HEARTBEAT` (emergency request/release) and `LL_HIGH_LEVEL_STATE` (mode, GPS quality)
- **Watchdog:** no heartbeat for 500 ms latches the emergency (`HEARTBEAT_MILLIS 500`, `main.cpp:59-60, 148-151`). The host sends at 50 Hz (`mower_comms.cpp:774`, 0.02 s timer).
- **Emergency inputs:** 4 hall inputs (GP18, 19, 3, 2 on 0.13) plus up to 6 CoverUI inputs. Each is configurable at runtime as Stop or Lift/Tilt, and active-low or active-high, via `OM_EMERGENCY_INPUT_CONFIG`. Lift = 2 or more inputs active for `lift_period`; tilt = 1 input for `tilt_period` (`main.cpp:148-210`).
- **IMU:** LSM6DSO on SPI0 (GP4 RX, GP5 CS, GP6 SCK, GP7 TX) for `0_13_X` (`pins.h`). Setup blocks forever, blinking red, if the IMU fails to initialise (`main.cpp` setup).
- **Charging:** enables a charge FET (GP22) while v_charge, i_charge and v_battery are under their cutoffs. Retries every 10 s.
- **Other:** ESC-power-save pin (GP20) and Pi power switch (GP21); rain via mux (GP11–15); NeoPixel (GP10); CoverUI UART (GP8/9); DFPlayer sound (GP16/17).
- **Not in the Pico:** the ESCs. In v1, `mower_comms_v1` on the host drives the xESCs directly (`mower_comms.cpp:117-142`). The latched emergency only reaches the ESCs through the host, which sends zero duty. The xESC's own `timeout_msec 1000` (`configs/xESC/xESC_App.xml`) is the backstop.

**Running it on a bare RP2040.** The code is plain Arduino-Pico, so it is mostly a pin-map exercise:
- Add a new `HW_…` block in `pins.h`.
- On the **LattePanda IOTA**, the RP2040 is linked to the N150 "via USB 2.0 CDC (appears as a serial device)". Only GP0–13 and GP26–28 reach the 36-pin header; GP26–28 have 100 nF to ground (LattePanda docs, Internal Interface → GPIO Header). So:
  - change `PACKET_SERIAL` to `Serial` (USB CDC)
  - remap emergency inputs 18/19 to free pins (e.g. GP0/1, GP12/13)
  - remap or drop GP20/21/22 (not exposed)
  - keep SPI0 on GP4–7 and the ADCs on GP26–28; the 100 nF caps are fine for slow dividers
  - build without `ENABLE_SOUND_MODULE`
- On a **Pico**, the pins already match `0_13_X`. Use USB `Serial` or a USB-UART on GP0/1.
- Hardware to add:
  - LSM6DSO breakout. The LSM6DSOX is close but the driver compatibility is unverified.
  - 11:1 dividers for pack voltage and dock-contact voltage. The dock is detected when charge voltage > 5 V or > 10 V (`DockingBehavior.cpp:201`, `mower_logic.cpp:478`).
  - 3.3 V-safe pull-ups on the lift/stop switches.
  - Optionally a charge-enable FET driven by the remapped `PIN_ENABLE_CHARGE`.
  - Set `ignore_charging_current` if you have no shunt amplifier.
- Effort (estimate): 1–2 days, plus the blade-enable addition in Q6.
- IOTA DIP switch "MCU" decides whether the RP2040 runs before the OS boots. Either setting is safe if the blade output defaults off.

**xbot / v2 architecture.**
- `fw-openmower-v2` targets the STM32H723 on xCore under ChibiOS, linking to ROS over Ethernet with `xbot_framework` (UDP multicast service discovery, codegen'd services). Its services are diff_drive, mower, power, imu, emergency, gps, input, sound, bms, meta and remote_gpio (`xtech/definitions-open-mower`).
- `xbot_framework` has a Linux port (`libxbot-service/src/portable/linux`) and a ChibiOS port in the firmware repo (`portable/xbot`). There is no RP2040/lwIP port.
- Porting v2 to an RP2040 would mean a new portability layer plus an IP transport (no Ethernet on the IOTA's RP2040), and reimplementing the robot classes. Not worth it.
- A cleaner (but larger) v2-style alternative would be implementing xbot services as Linux processes on the host. That is unexplored and unverified.
- v2 also ties you to xCore (CM4/CM5 slot). Your ROCK 5T or IOTA could still serve as a perception co-computer in that setup.

## 3. Host computer

- **Serial ports are params.** The LL port is `ll/ll_serial_port`, ESC ports are `ll/services/diff_drive/{left,right,mower}_xesc/serial_port`, and GPS is `ll/services/gps/serial_port`.
  - Pi defaults: `/dev/ttyAMA0` (LL), `/dev/ttyAMA3/4/5` (ESCs), `/dev/ttyAMA2` (GPS, or `ttyAMA1` on kernels < 6.1.28).
  - Sources: `params/hardware_specific/YardForce500/comms_*.yaml` and `default_environment.sh`.
  - OpenMowerOS enables these with `dtoverlay=uart2..uart5` in `stage-openmower/15-pi-config/files/boot/firmware/config.addendum`.
  - The config example documents USB GPS (`OM_GPS_PORT=/dev/serial/by-id/usb-u-blox_…`).
- **No GPIO, udev or Pi libraries** appear in the ROS code. A grep for `udev`, `gpiochip`, `pigpio` and `/sys/class/gpio` hits only the Docker helper scripts in `utils/scripts/`.
- **Launching on a custom host (v1 path).**
  - Set `HARDWARE_PLATFORM=1`, `MOWER=CUSTOM`, `PARAMS_PATH=…`.
  - `_params.launch` then loads only `$PARAMS_PATH/custom_params.yaml`, so that file must hold the LL/ESC/GPS port params as well as diff_drive, power, gps datum, `xbot_positioning`, `mower_logic` and `xbot_monitoring`. Use the docs template plus the v1 keys above.
  - The serial lib is fixed at 115200 baud for the LL and VESC links (`vesc_interface.cpp:41`, `mower_comms.cpp:790`).
- **LattePanda IOTA** (docs.lattepanda.com/content/iota_edition/…):
  - N150, 3× USB 3.2 Gen2, M.2 E-key (Wi-Fi), 16-pin PCIe FPC, onboard RP2040 on USB CDC.
  - Power: 10–15 V DC on the PH2.0-4 connector (≥24 W) or 15 V USB-PD. You need a 7S→12 V buck.
  - OS tested by the vendor: Ubuntu 22.04 (HWE) and 24.04.
  - Cellular: USB pins on the header ("4G LTE Expansion Board") or a USB modem.
- **Radxa ROCK 5T** (docs.radxa.com/en/rock5/rock5t):
  - RK3588. "Supports DC 9-20V power adapter".
  - 2× USB3 host, 2× USB2.
  - M.2 B-key "supports 4G modules" with SIM. Radxa docs say 4G; 5G on that slot is unverified.
  - 40-pin header with UART2/3/7 and CAN1 available.
  - Official image: Debian 12 bookworm, 6.1 kernel (`rock-5t_bookworm_kde_r7`). No official Ubuntu.
  - Armbian `config/boards/rock-5t.conf` (vendor/current/edge kernels). Armbian Ubuntu-noble userspace on it is likely but unverified.
  - Joshua-Riek ubuntu-rockchip is archived and never listed the 5T.
- **Do not plug a v1 0.13 board onto the ROCK 5T header.** RK3588 UART placement on the 40 pins differs from the Pi's UART2–5 overlays, and the board's 5 V back-feed to the host doesn't match a 9–20 V-powered SBC (unverified, but no evidence it works).

## 4. ROS distribution and bare-metal options

- **ROS 1 Noetic only.**
  - README: "OpenMower requires ROS Noetic". `docker/Dockerfile` uses `FROM docker.io/ros:noetic-ros-base-focal`.
  - No ROS 2 branch exists (branch list checked), and there are no ROS 2 issues.
  - Releases v1.1.1 → v1.5.0 (2026-11-21) are all Noetic.
- **Official deployment:**
  - OpenMowerOS v2 (pi-gen Raspberry Pi OS) runs `ghcr.io/clemenselflein/open_mower_ros:${VERSION}` via Docker Compose under Dockge, `privileged`, `network_mode: host`, `/dev` mounted, plus Mosquitto and OpenMowerApp containers (`stage-openmower/40-openmower/files/opt/stacks/openmower/compose.yaml`, `.env`).
  - Images are built for amd64 and arm64 (`.github/workflows/build-image.yaml`).
  - New OS in `OpenMower/os/` (Buildroot, CM4/CM5): "ROS stack: vendored, run via systemd-nspawn (no … docker/podman for this part)" (`os/README.md`).
- **Documented non-container install:** README "Running on your machine": install Noetic, `rosdep install --from-paths src`, `catkin_make`, `source mower_config.sh`, `roslaunch open_mower open_mower.launch`.
  - Also needed: a local Mosquitto on 127.0.0.1:1883, which `xbot_monitoring` exits without (`xbot_monitoring.cpp:261-273`).
  - The image also builds `slic3r_coverage_planner` separately and the Go `soundctl` tool (sound is optional).
- **ROS-O availability** (checked 2026-12-09 at ros.packages.techfak.net):
  - Repos exist for jammy and noble (amd64/arm64/armhf) and bookworm (amd64/arm64). The **bookworm arm64 Packages file is empty** (last Release 2025-09), so Debian 12 on the ROCK 5T is not an option.
  - noble has about 1,013 (arm64) and 1,020 (amd64) `ros-one-*` packages.
  - Present: `mbf-costmap-nav`, `robot-localization`, `grid-map-ros/cv/filters`, `rosbridge-server`, `twist-mux`, `imu-filter-madgwick`, `rosbag-snapshot`, `teleop-twist-joy`, `joy-teleop`, `global-planner`, `costmap-2d`, `serial`, `rosserial-server`, `pcl-conversions`.
  - Missing: `ublox`/`ublox-msgs`, `nmea-msgs`, `rtcm-msgs`. These are small message packages; add their sources to the workspace.
  - `paho-mqtt-cpp` and `crypto++` come from Ubuntu apt (exact noble versions unverified).
- **Options ranked:**
  1. **Ubuntu 24.04 + ROS-O + workspace from source (recommended).** IOTA: vendor-tested OS. ROCK 5T: Armbian noble (unverified). Effort 1–3 days. Risks: build breaks from newer GCC/Boost/PCL/OpenCV in `slic3r_coverage_planner`, `xbot_*`, `ftc_local_planner` (unverified, untested); you must re-merge upstream yourself.
  2. **`systemd-nspawn` of the official arm64/amd64 image rootfs.** No Docker daemon, upstream-identical binaries; the same approach as OpenMower's own new OS. Effort under 1 day, low risk. It is a container in all but name.
  3. **Ubuntu 20.04 + stock Noetic.** Noetic and focal standard support both ended in 2025. 20.04's HWE 5.15 kernel predates N150 (Twin Lake) and there is no RK3588 20.04 image, so expect missing iGPU/Wi-Fi support (unverified). Not recommended.
  4. Building Noetic itself from source on 24.04 is what ROS-O already packages; no reason to redo it.

## 5. Motor controllers

- **Driver selection** (`src/lib/xesc_ros/xesc_driver/src/xesc_driver.cpp`): `xesc_2040` → Xesc2040Driver, `xesc_mini` → **`vesc_driver::VescDriver`**, `xesc_yfr4` → YFR4 driver.
- **Firmware check:** the VESC driver marks firmware 5.3 as "CONNECTED". Any other firmware version is "CONNECTED_INCOMPATIBLE_FW" but still treated as OK by `convertStatus` (`vesc_interface.cpp:227-231`, `mower_comms.cpp:190-195`). Stock VESC 6.x should work, since the COMM_GET_VALUES layout is stable (unverified on hardware).
- **Ratings:**
  - xESC2 mini 10 A / 40 V continuous; "officially not for sale (yet)" (`ClemensElflein/xESC` README, `hw-module-xesc` README).
  - Stock YardForce configs set drive `l_current_max 2`, mower `5` (A) (`OpenMower/configs/xESC/*.xml`).
  - xESC2040 "very experimental" (config example).
- **Control mode — important.** `velReceived()` sets `speed_l/r = linear.x ∓ 0.5·wheel_distance·angular.z`, clamps to ±1, and sends it as **duty cycle** (`mower_comms.cpp:471-486`, "TODO: update this to rad/s values"). v2 is also duty-based (`DiffDriveService::SetDuty`). So 1 m/s ≈ 100 % duty is baked in. It roughly holds for the YardForce gear motors at 7S.
- **Hoverboard hubs (estimates):**
  - At Kv ≈ 14–16 rpm/V on 25.9 V nominal (7S), with a 10" (0.80 m circumference) wheel: no-load ≈ 360–410 rpm ≈ 4.8–5.5 m/s at 100 % duty. FTC's `speed_fast: 0.4` would become ~2 m/s.
  - **Fix:** one multiplicative param in `velReceived` (and the inverse for measured twist, which comes from ticks so is already in m/s). Re-tune `speed_fast/slow`. Or reduce every speed param to ~1/5 of default (error-prone).
  - Torque: 25 kg on grass (Crr ~0.15) plus a 15° slope needs ≈ 100 N at the wheels. That is ≈ 6.4 N·m per 10" wheel, or ≈ 9–10 A phase at Kt ≈ 0.65 N·m/A. Flat ground needs ≈ 3–4 A. The xESC2 mini (10 A) is marginal on slopes; a 20–50 A VESC is comfortable.
  - Odometry: VESC tacho counts ~6 per electrical revolution. With ~15 pole pairs that is ≈ 90 counts/rev ≈ 110 ticks/m on a 10" wheel, versus 1600 on YardForce. It is coarse, but xbot_positioning fuses GPS and IMU. Calibrate `ticks_per_m`.
  - Low-speed smoothness at ~8–10 % duty with hall-FOC: unverified.
- **Paths, least effort first:**
  1. Two single VESC-firmware ESCs (separate UARTs/USB), hall-sensored FOC, `timeout_msec ≈ 1000`, `motor_pole_pairs` set, plus the duty-scale patch. Dual-motor VESC boards expose one UART, and `vesc_driver` never uses `COMM_FORWARD_CAN` (only defined in `data_map.h`), so they would need a patch.
  2. Geared BLDC motors (YardForce-style, ~1 m/s at full duty on 7S) on xESC2 mini or a small VESC. No patch needed.
  3. Hoverboard mainboard with EFeru FOC firmware: a new `XescInterface` implementation for its UART protocol, odometry from integrated speed, and a separate safety review. Most work.

## 6. Blade control

- **Stock flow:**
  - `mower_logic` calls `ll/_service/mow_enabled` (`mower_logic.cpp:281-330, 934`).
  - `mower_comms_v1` sets `target_speed_mow = ±1` unless in emergency.
  - `publishActuators()` forces 0 on emergency, and on cmd_vel silence > 25 s, then writes the duty to the mower xESC.
  - Status reports `mow_enabled`, mower RPM, current and temperatures from that ESC (`mower_comms.cpp:117-142, 225-274, 427-435`).
  - If `ll/services/diff_drive/mower_xesc/xesc_type` is absent, `mow_xesc_interface = nullptr` and status reports the ESC disconnected (`mower_comms.cpp:742-747, 254-258`). Mower ESC status is only used for monitoring and the spin-up check.
- **Logic dependencies to neutralise:**
  - `mower_spinup_rpm` (default 2000; `MowerLogic.cfg:48`, `MowingBehavior.cpp:354-378`): set it to 0.
  - `motor_hot_temperature` reads mower motor temperature; it reads 0 without an ESC, so it is harmless.
  - `enable_mower` must be true.
- **Simplest safe replacement for the Ryobi:**
  1. In `mower_comms_v1`, add a `mow_requested` byte to the heartbeat. Both sides check `size == sizeof(...)`, so change both, or add a new packet ID.
  2. In the RP2040 loop: `blade_out = mow_requested && !emergency_latch && (millis()-last_heartbeat < 500)`. Drive an optocoupler or relay that closes the Ryobi's enable circuit.
  3. Add a hardware E-stop / tilt switch in series with that circuit, independent of software.
  4. Optional: a hall/optical blade-speed or current sensor read by the RP2040, reported in a spare status field and mapped to `mower_motor_rpm`, to restore the spin-up check.
- **Host-only alternative:** a small ROS node that ANDs `/ll/mower_status.mow_enabled` with `!/ll/emergency.latched_emergency` and toggles a host GPIO. Less code, but no MCU watchdog.

## 7. Obstacle avoidance hooks

- **Costmap:** `costmap_common_params.yaml` declares `static_layer` (map from `mower_map_service/map`), `obstacle_layer` (range 3 m, raytrace 4 m) and `inflation_layer`. **No `observation_sources` are configured.** The local costmap is a 1.5 m rolling window at 0.15 m resolution (`local_costmap_params.yaml`). Launched in `_move_base.launch` (mbf_costmap_nav, FTCPlanner, GlobalPlanner, BackwardForwardRecovery).
- **FTC planner:** `check_obstacles: false`, with `obstacle_lookahead` and `obstacle_footprint` options (`ftc_local_planner.yaml`, `cfg/FTCPlanner.cfg:56-60`). When enabled and a collision is found it zeros cmd_vel and returns `RET_BLOCKED` (`ftc_planner.cpp:190-196`).
- **What mowing does next:** it runs recovery behaviors. If they fail: "PAUSED due to MBF Error", event `NAVIGATION_ERROR` (`MowingBehavior.cpp:690-710`).
- **Pause/continue API:**
  - Publish `std_msgs/String` to `/xbot/action` with `mower_logic:mowing/pause`, `mower_logic:mowing/continue`, `…/abort_mowing`, `…/skip_path` or `…/skip_area` (`mower_logic.cpp:958`, `MowingBehavior.cpp:829-845`). The same strings work over MQTT `<prefix>/action`.
  - Also dynamic_reconfigure `mower_logic/manual_pause_mowing` (`MowerLogic.cfg:29`).
  - twist_mux has `override_vel` at priority 100 (`twist_mux_topics.yaml`), usable for an immediate stop command.
- **OAK-D:** `luxonis/depthai-ros` has a `noetic` branch (last commit 2025-03-18); ROS-O has no depthai package. Practical: a rospy node on the depthai v2 Python API that publishes either a PointCloud2 for the costmap or a "pause/continue" action on `/xbot/action`. Start with the pause hook; costmap avoidance can come later.
- **Static keep-out "obstacles" are map polygons** inside areas (mower_map; GUI edits them). That is a separate feature.

## 8. Home Assistant / MQTT

- `xbot_monitoring` (`src/lib/xbot_monitoring/src/xbot_monitoring.cpp`):
  - Always connects to `tcp://127.0.0.1:1883`.
  - When `xbot_monitoring/external_mqtt_enable` is true, it also connects to `external_mqtt_hostname:port` (user/pass, `external_mqtt_topic_prefix`).
  - Publishes: `robot_state/json` (battery %, GPS %, state/sub-state, area/path, emergency, charging, rain, pose), `sensors/<id>/data` and `sensor_infos/json`, `actions/json`, `map/json`, `map_overlay/json`, `position/json`, `params/json`, `version/json`, `capabilities/json`, plus bson variants.
  - Subscribes: `action`, `teleop`, `command`, `rpc/request`.
- **`vermut/ha_openmower`** (HACS custom repo, MQTT-dependent):
  - `lawn_mower` entity (start/pause/dock mapped to the action strings)
  - ~20 buttons (start/pause/continue/abort mowing, skip area/path, reset emergency, area-recording controls)
  - sensors (battery V, charge V/I, ESC/motor temps, GPS accuracy, mow RPM, progress, area/path)
  - binary sensors and a `device_tracker` from the datum
- **`mkaaaaaay/mowbite-ha`** (README says it is in the HACS default list; active 2026-12): similar entities plus richer extras when paired with its own app.
- Docs mention a "Native Home Assistant integration" (`docs/Overview/_index.md:27`); in practice it is these community integrations.

## 9. openmower-gui (cedbossneo)

- Go backend (gin + ROS client) plus React web UI on :4006 (`README.md`, `pkg/api/openmower.go`, `web/src/pages/*`).
- **Map page:** satellite/vector tiles, draw and edit mowing areas, navigation areas and obstacle polygons, area names/types, set docking point. It calls `/mower_map_service/add_mowing_area`, `clear_map` and `set_docking_point`, and "replace map" (clear + re-add). Those services still exist in current `mower_map` (`mower_map_service.cpp:814-820`). It also shows the live mowing path and FTC planner output.
- **Other pages:** status, IMU, GPS, wheel ticks, high-level status and actions, settings editor (reads `mower_config.sh`), logs, setup/flash helpers for board and GPS.
- **Optional:** embedded MQTT broker (:1883, `/gui/...` topics), HomeKit.
- Container-oriented: settings/restart use `DOCKER_HOST`. On bare metal, the Go binary should run, but container-management features won't (unverified).
- Last commit 2026-03-22. The official `xtech/openmower-app` ("only the map editor and some debug information", Docker image `:edge`, port 3000, last push 2026-10) is the upstream-maintained alternative.

## Other relevant findings

- **GPS:** `xbot_driver_gps` supports UBX or NMEA, serial or TCP, absolute (datum) or relative (`OM_GPS_*` in the config example). The ZED-F9P config is in `OpenMower/configs/GPSConfig/Robot.txt` (MON-VER shows ZED-F9P, HPG 1.32). Antenna offsets are `xbot_positioning/antenna_offset_x/y`.
- **NTRIP (AUSCORS):** the bundled `ros_ntrip_client` (olliewalsh fork @ `3140d56`) supports `ntrip_version: Ntrip/2.0`, `tls_enabled`, CA paths, GGA sending and back-off (`config/ntrip_client.yaml`). It should cover AUSCORS; its exact port and TLS requirements are unverified.
- **Positioning:** xbot_positioning fuses `/ll/imu/data_raw`, `/ll/diff_drive/measured_twist` (from ESC tachos) and GPS (`_localization.launch`). No magnetometer is needed.
- **Safety in v1** relies on three things: the host zeroing ESC duty on emergency or cmd timeout (1 s drive, 25 s blade), the VESC UART timeout, and the Pico latch. There is no hardware emergency line to the ESCs (xESC README To-Do: "Add an emergency shutdown pin").

## Open questions (Discord or hardware testing)

1. Does the latest `open_mower_ros` + `mower_comms_v1` still get tested by maintainers on v1/CUSTOM builds, or is v1 maintenance-only? Is a "duty-per-m/s" scale or speed-mode PR welcome upstream?
2. Has anyone run `open_mower_ros` natively on ROS-O noble (amd64/arm64)? Which packages needed patches (`slic3r_coverage_planner`, `xbot_framework`, paho-mqtt)?
3. Hoverboard hub motors on VESC FOC at 5–10 % duty with hall sensors: smooth enough at 0.1–0.4 m/s with a 25 kg robot? Real phase current on your slopes? Do the hub's halls and pole count need a custom hall table?
4. Does VESC firmware 6.x's COMM_GET_VALUES/FW_VERSION parse correctly in `vesc_driver`? Do tacho counts behave in FOC mode?
5. Ryobi OLM1840BL: what does its controller need to start the blade (bail switch loop, start button sequence, interlock with battery key)? Can a relay or optocoupler emulate it safely? Spin-down time, blade brake, and is there a signal to read blade RPM or current?
6. LattePanda IOTA RP2040: reliable USB CDC enumeration at boot (a forum thread reports RP2040 USB recognition issues with custom expansion boards), and behaviour of the "MCU" DIP setting across host reboots.
7. Is LSM6DSO (exact part) available as a breakout, or will an LSM6DSOX/LSM6DS3 work with the STM32duino LSM6DSO driver?
8. ROCK 5T: does Armbian provide an Ubuntu-noble image with the USB/UART/M.2 4G slot working? Is 5G possible on its B-key slot?
9. AUSCORS: mountpoint, port (2101 vs 443/TLS) and whether the caster requires GGA. Test with the bundled client.
10. Docking: charging contacts and charger design for a custom 7S pack. Does the RP2040's charge-enable logic (v_charge, current, v_battery cutoffs) suit your BMS and charger, or should charging stay fully external, with the RP2040 only sensing dock voltage?
