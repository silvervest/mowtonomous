cmake_minimum_required(VERSION 3.20)

# Tool locations come from the environment (or -D / a git-ignored CMakeUserPresets.json):
#   PICO_SDK_PATH        pico-sdk checkout (required)
#   PICO_TOOLCHAIN_PATH  Arm GNU toolchain root (optional if arm-none-eabi-gcc is on PATH)
#   picotool_DIR         folder containing picotoolConfig.cmake (optional; the SDK can fetch/build it)
if(NOT DEFINED PICO_SDK_PATH)
  if(DEFINED ENV{PICO_SDK_PATH})
    set(PICO_SDK_PATH "$ENV{PICO_SDK_PATH}")
  else()
    message(FATAL_ERROR "Set PICO_SDK_PATH (environment or -D) to your pico-sdk checkout")
  endif()
endif()
if(NOT DEFINED picotool_DIR AND DEFINED ENV{picotool_DIR})
  set(picotool_DIR "$ENV{picotool_DIR}")
endif()

set(PICO_BOARD pico CACHE STRING "")
# Boot stage 2: the Pico default (W25Q080, quad SPI). The IOTA's factory MicroPython is the
# standard Pico build, which boots its flash this way; the generic 03h variant never reached main().
set(PICO_DEFAULT_BOOT_STAGE2 boot2_w25q080 CACHE STRING "" FORCE)

include(${PICO_SDK_PATH}/pico_sdk_init.cmake)

project(rp2040_bridge C CXX ASM)
set(CMAKE_C_STANDARD 11)

pico_sdk_init()

add_executable(rp2040_bridge
  src/main.c
  src/usb_descriptors.c
)

target_include_directories(rp2040_bridge PRIVATE src)
target_compile_options(rp2040_bridge PRIVATE -Wall -Wextra)
# The IOTA's crystal can start slower than the SDK's default wait, which stalls clock
# setup before main() (no USB at all). 64x is the usual fix for third-party boards.
target_compile_definitions(rp2040_bridge PRIVATE PICO_XOSC_STARTUP_DELAY_MULTIPLIER=64)

target_link_libraries(rp2040_bridge PRIVATE
  pico_stdlib
  pico_unique_id
  hardware_uart
  hardware_irq
  tinyusb_device
)

# uart0 belongs to the left wheel; no SDK stdio on UART or USB.
pico_enable_stdio_uart(rp2040_bridge 0)
pico_enable_stdio_usb(rp2040_bridge 0)

pico_add_extra_outputs(rp2040_bridge)
