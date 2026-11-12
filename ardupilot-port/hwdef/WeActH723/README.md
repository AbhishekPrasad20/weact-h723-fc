# WeAct MiniSTM32H723 (STM32H723VGT6)

Unofficial ArduPilot port for the WeAct core board with sensor breakouts on jumper wires.

All signals are 3.3V. Never connect 5V signals or ESC power to the board.

## Notes

- Runs from the on-board 25MHz crystal, using the 25MHz clock tree added to `stm32h7_type2_mcuconf.h`. It gives the same 400MHz system and peripheral clocks as the internal oscillator, but measured +20ppm against a PC clock instead of +1700ppm.
- Parameters are stored on the microSD card, so a FAT32 card **must** be in the slot or the firmware stops at boot with "Unable to init Storage backend".
- Board ID 7230 is unofficial and only for local use.

## Wiring

| Function | Board pin | Connect to |
|---|---|---|
| BMI160 SCK | PA5 | module SCL |
| BMI160 MISO | PA6 | module SAO/SDO |
| BMI160 MOSI | PA7 | module SDA |
| BMI160 CS | PA4 | module CS |
| BMI160 power | 3V3, GND | module 3V3, GND |
| IMU2 SCK | PB13 | module SCL |
| IMU2 MISO | PB14 | module SAO/SDO |
| IMU2 MOSI | PB15 | module SDA |
| IMU2 CS | PB12 | module CS |
| IMU3 SCK | PE12 | module SCL |
| IMU3 MISO | PE13 | module SAO/SDO |
| IMU3 MOSI | PE14 | module SDA |
| IMU3 CS | PE15 | module CS |
| IMU2/IMU3 power | 3V3, GND | module 3V3, GND |
| Baro/compass SCL | PB8 | I2C SCL |
| Baro/compass SDA | PB9 | I2C SDA |
| GPS (SERIAL3) | PD5 TX, PD6 RX | GPS RX, GPS TX |
| RC receiver (SERIAL4) | PC6 TX, PC7 RX | receiver RX, receiver TX |
| Telem1 (SERIAL1) | PA9 TX, PA10 RX | radio RX, radio TX |
| Telem2 (SERIAL2) | PD8 TX, PD9 RX | spare |
| Motor 1-2 | PB0, PB1 | ESC signal |
| Motor 3-6 | PA0, PA1, PA2, PA3 | ESC signal |
| Battery voltage/current | PC0, PC1 | power module (set BATT_MONITOR=4) |

All three IMUs lie flat, but IMU2 is turned 90 degrees counter-clockwise (seen from above) from IMU1 and IMU3 is turned 180 degrees. IMU1 uses `ROTATION_ROLL_180`. IMU2 and IMU3 use `ROTATION_CUSTOM_1` and `ROTATION_CUSTOM_2`, whose angles (`CUST_ROT1_*`, `CUST_ROT2_*`) are built in through `defaults.parm`. They hold the 90 and 180 degree turns plus the small tilt and twist each module was soldered at, measured against IMU1. If the IMUs are remounted, measure them again with `gfg/fusion/calibrate.py` and update `defaults.parm`. An IMU that is not fitted is skipped at boot.

Connect ESC ground to board GND. Baros probed: BMP280, DPS310 (0x76/0x77), MS5611 (0x77). External I2C compasses are auto-detected.

## Build

From Linux or WSL, in the ardupilot folder:

```
./Tools/scripts/build_bootloaders.py WeActH723
./waf configure --board WeActH723
./waf copter
```

## Flash

Hold BOOT0 and plug in USB so the board shows up as "STM32 Bootloader", then write `build/WeActH723/bin/arducopter_with_bl.hex` with STM32CubeProgrammer (port USB1). After that, firmware updates can go through Mission Planner.

## WeActH723-ExtFlash

Same board and wiring, but it also uses the on-board 8MB OSPI flash (a Puya PY25Q64HA, W25Q64 compatible). Internal flash still holds the time critical code. MAVLink, OSD, calibration code and ROMFS run from the external flash, which frees about 65KB of internal flash.

- Board ID 7231 needs its own bootloader. The WeActH723 bootloader will not accept this firmware.
- First install: write `Tools/bootloaders/WeActH723-ExtFlash_bl.hex` over DFU (hold BOOT0), then upload `build/WeActH723-ExtFlash/bin/arducopter.apj` with Mission Planner or `Tools/scripts/uploader.py`. The bootloader writes both the internal and external parts.
- `ENABLE_DFU_BOOT` is on, so the board can reboot into the ST DFU bootloader without BOOT0. Send `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` with param1-4 set to 42, 24, 71, 99.
- The bootloader is embedded in ROMFS, so it can be updated from the running firmware with `MAV_CMD_FLASH_BOOTLOADER` (param5 = 290876), or from Mission Planner's bootloader update.
- If the bootloader cannot talk to the external flash it waits forever with no USB. Recover over DFU.
