# Mower firmware

| Directory | What |
|---|---|
| `rp2040-bridge/` | Dual USB-CDC ↔ UART bridge for the LattePanda IOTA's onboard RP2040 (host ↔ both wheel controllers) |

**The wheel-controller firmware, its SWD flasher and diagnostic tools now live in their own repository: [lks32-hoverboard](https://github.com/silvervest/lks32-hoverboard).**

## Tooling

- [Arm GNU Toolchain](https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads) (14.2 used): either on `PATH` or point `PICO_TOOLCHAIN_PATH` at it.
- [Pico SDK](https://github.com/raspberrypi/pico-sdk) 2.3.1. Only the `lib/tinyusb` submodule is needed. Set `PICO_SDK_PATH`.
- picotool 2.3.1: prebuilt from [raspberrypi/pico-sdk-tools](https://github.com/raspberrypi/pico-sdk-tools/releases). Set `picotool_DIR` to the folder with `picotoolConfig.cmake`.
- CMake ≥ 3.20 and Ninja.

Machine-specific paths belong in environment variables or a git-ignored `CMakeUserPresets.json`, never in the repo.

## Build

```sh
cmake -S rp2040-bridge -B rp2040-bridge/build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build rp2040-bridge/build      # -> rp2040-bridge/build/rp2040_bridge.uf2
```

## Bridge (IOTA RP2040)

- **USB:** `CAFE:4D57` "Mower Wheel Bridge", with two CDC ports named "Wheel L" and "Wheel R".
  - On Linux: `/dev/serial/by-id/usb-mower_Mower_Wheel_Bridge_<serial>-if00` (L) and `-if02` (R).
  - VID `0xCAFE` is TinyUSB's private-use example VID. Fine for a personal device, not for distribution.
- **UARTs:** each port is passed straight through at 115200 8N1. Wheel L ↔ uart0 (GP0 TX / GP1 RX); wheel R ↔ uart1 (GP4 TX / GP5 RX).
- **Boot stage 2:** the Pico default (`boot2_w25q080`), the same as the IOTA's factory MicroPython (a standard Pico build). The generic 03h variant never reached `main()` on the IOTA.
- **Crystal:** built with `PICO_XOSC_STARTUP_DELAY_MULTIPLIER=64`, the usual margin for third-party boards.
- **LED:** the blue LED (GPIO25) lights when the firmware starts and blinks every 0.5 s while the main loop runs. Off means it never started.
- **Not safety-critical.** If the bridge stalls, the wheel controllers' command timeouts stop the motors.

### Wiring

The wheel board's link connector is silkscreened `12 R1 T1 G`:
- `R1` = board RX (via an on-board 1 kΩ)
- `T1` = board TX (1 kΩ)
- `G` = ground
- `12` = the master board's 13.4 V rail feeding the slave

Wire IOTA GPx TX → `R1`, IOTA GPx RX ← `T1`, GND → `G`. No extra resistors are needed. **Keep `12` + `G` linked between master and slave** for power.

**IOTA 2×18 GPIO header positions** (from LattePanda's pinout image; column 1 = BOOT-button end):

| Signal | Header position | Wheel board |
|---|---|---|
| GP0 (uart0 TX) | top row, col 7 | → `R1` (left) |
| GP1 (uart0 RX) | top row, col 8 | ← `T1` (left) |
| GP4 (uart1 TX) | top row, col 11 | → `R1` (right) |
| GP5 (uart1 RX) | top row, col 12 | ← `T1` (right) |
| GND | top col 5, bottom col 4 or 17 | `G` |

- Top row: `SPK+ SPK- TXD RXD GND 5V GP0 GP1 GP2 GP3 GP4 GP5 GP6 GP26 GP27 GP28 3.3V RST`
- Bottom row: `5V D- D+ GND S0 S3 GP7 GP8 GP9 GP10 GP11 GP12 GP13 RUN SCLK SDIO GND SW`
- The header's TXD/RXD pins are the N150's own COM1 (`/dev/ttyS0`), **not** the RP2040.
- GP26–28 have 100 nF capacitors (avoid). GPIO18–21 (S0/S3/SW/RST) and GPIO25 (blue LED) are used internally.
- 3.3 V logic only, **not 5 V tolerant**.

### Flashing

- Enter the USB bootloader by opening the "Wheel L" port at 1200 baud (e.g. `stty -F /dev/ttyACM0 1200`), or hold the IOTA's BOOT button and tap RST.
- Then copy `rp2040_bridge.uf2` to the RPI-RP2 drive, or run `picotool load -x rp2040_bridge.uf2`.
- **Loopback self-test before wiring the wheels:** jumper GP0 ↔ GP1. Bytes written to "Wheel L" should come straight back.
