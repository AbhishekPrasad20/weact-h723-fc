# ArduPilot port

The WeAct MiniSTM32H723 and MiniSTM32H743 ports, kept outside ArduPilot. They build against
ArduPilot master at the commit in `ARDUPILOT_COMMIT` (5fdd5da, 2026-10-27).
`tools/sync_port.sh` refreshes this folder from a working ArduPilot clone.

| Path | Copy to | What it is |
|---|---|---|
| `hwdef/WeActH723/` | `libraries/AP_HAL_ChibiOS/hwdef/WeActH723/` | The base board: pins, sensors and the IMU rotations (board ID 7230, internal flash only) |
| `hwdef/WeActH723-ExtFlash/` | `libraries/AP_HAL_ChibiOS/hwdef/WeActH723-ExtFlash/` | The variant in use (board ID 7231). It adds the 8 MB OSPI flash for extra code space |
| `hwdef/WeActH743/` | `libraries/AP_HAL_ChibiOS/hwdef/WeActH743/` | STM32H743VIT6 with up to three LSM6DSOs and internal flash parameter storage (board ID 7430) |
| `bootloaders/` | `Tools/bootloaders/` | Bootloaders for the three board variants. The firmware build embeds them |
| `ardupilot-core.patch` | `git apply` in the ArduPilot root | Edits to ArduPilot's own files, listed below |

## What the patch changes

- **25 MHz crystal:** a clock tree for H7 boards with a 25 MHz crystal (`stm32h7_type2_mcuconf.h`).
- **Puya PY25Q64HA flash:** support for the board's OSPI chip. Its SFDP table is the old revision 1.0, so it gets W25Q-compatible defaults (`AP_FlashIface_JEDEC.cpp`).
- **Bootloader erase timeout:** fixes the timeout check while erasing external flash sectors (`bl_protocol.cpp`).
- **Linker fixes for Windows builds:** the mixed internal/external flash layout now links on Windows (`common_mixf.ld`, `chibios_hwdef.py`).
- **No MCU monitoring on the H723:** it needs ADC3, which on the H72x is a type ChibiOS doesn't support (`STM32H723xx.py`).
- **Reset handler:** runs `__entry_hook` straight out of reset again, which rebooting into ST's DFU bootloader needs (`system.cpp`).
- **LSM6DSO:** the ASM330 inertial sensor driver also accepts the LSM6DSO's WHO_AM_I value, `0x6C`.
- **Merged IMU:** the H743 enables a virtual IMU built from the calibrated readings of at least two physical IMUs.

## Applying it

```
git clone https://github.com/ArduPilot/ardupilot.git
cd ardupilot
git checkout $(cat ../ardupilot-port/ARDUPILOT_COMMIT)
git submodule update --init --recursive
git apply ../ardupilot-port/ardupilot-core.patch
cp -r ../ardupilot-port/hwdef/* libraries/AP_HAL_ChibiOS/hwdef/
cp ../ardupilot-port/bootloaders/* Tools/bootloaders/
./waf configure --board WeActH723-ExtFlash
./waf copter
```

The ExtFlash firmware needs the ExtFlash bootloader (board ID 7231) on the
board first.

For the H743, configure with `./waf configure --board WeActH743`.

## License

GPLv3, the same as ArduPilot, which these files are derived from.
