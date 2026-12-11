# Task: ArduPilot firmware for the WeAct H743 board with an LSM6DSO IMU

These instructions describe the initial single-IMU bring-up. For the current
three-IMU pin assignments, see the [H743 hardware definition](../ardupilot-port/hwdef/WeActH743/hwdef.dat)
and [carrier board](../pcb/README.md).

You are working on a Windows PC, in `C:\Users\abhih\Downloads\gfg`. This
repo already holds a working ArduPilot Copter port for a WeAct
MiniSTM32H723 board (see `../README.md` and `../ardupilot-port/README.md`).
The owner now has the same WeAct board with an **STM32H743VIT6** and a
single **LSM6DSO** IMU, already soldered. Your job is to build and flash
ArduPilot Copter for it and prove the IMU works.

The owner wants you to do the builds and flashing yourself. Ask them only
for things you physically can't do, such as pressing buttons or tilting
the board.

## Rules

- Keep all work inside `C:\Users\abhih\Downloads\gfg`. Don't use temp
  folders for anything the owner should keep.
- **Don't change the H723 boards.** Leave `WeActH723/` and
  `WeActH723-ExtFlash/`, their bootloaders, and the H723 board itself
  (usually COM6) alone.
- **Don't reset, clean or re-patch `gfg/ardupilot/`.** It already has the
  port's patch applied, and `git status` there shows 7 modified files.
  That is expected.
- **Don't kill processes you didn't start.** If a COM port is busy,
  Mission Planner probably has it open, so ask the owner to disconnect.
- **Don't enable `CPUFREQ_BOOST` or turn off ECC.** Run at ArduPilot's
  default 400 MHz.
- **Don't commit or push unless the owner asks.** The repo's git config
  already uses a GitHub noreply email. Don't change it, and never put the
  owner's real email anywhere.

## Environment

- **Build in Cygwin, not WSL** (WSL is broken here): `C:\cygwin64\bin\bash.exe --login`.
  PowerShell 5.1 mangles double quotes inside `bash -c '...'`, so put any
  multi-step bash in a `.sh` file and run that.
- **Build script:** `gfg/build-weact.sh`. The board is chosen with `BOARD=`:
  ```
  C:\cygwin64\bin\bash.exe --login -c "BOARD=WeActH743 /cygdrive/c/Users/abhih/Downloads/gfg/build-weact.sh all"
  ```
  `all` builds the bootloader and then Copter. `upload <port>` sends the
  `.apj` through ArduPilot's bootloader.
- **Toolchain:** GCC 10-2020-q4 (`arm-none-eabi`), already set up by the build script.
- **pyserial is only in Cygwin's `python3`.** COMn is `/dev/ttyS(n-1)` there,
  so COM6 is `/dev/ttyS5`.
- **DFU flashing:** `C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe`.
- **Helper tools:**
  - `gfg/tools/params.py` saves and loads parameters.
  - `gfg/tools/rc.py` shows live RC channels.
  - `gfg/fusion/record.py` has a small MAVLink `Link` class you can reuse
    for a quick telemetry script.
- **Board schematic:** `gfg/vendor/WeActStudio.MiniSTM32H7xx/STM32H7xx SchDoc V12.pdf`.
  It is one PCB for the H743, H750, H723 and H7B0, so the H743 header
  pinout is identical to the H723's.

## Hardware

| What | Detail |
|---|---|
| MCU | STM32H743VIT6: 2 MB flash, 1 MB RAM. Run at 400 MHz |
| Crystal | 25 MHz HSE. Stock ArduPilot already has a 25 MHz clock tree for the H743 (`common/stm32h7_mcuconf.h`), so no clock patch is needed |
| USB | USB-C on PA11/PA12. On the H743 these are `OTG_FS_DM`/`OTG_FS_DP`, not the H723's `OTG_HS_*` names |
| Buttons, LED | BOOT0 button, NRST button, K1 key on PC13, blue LED on PE3 (active high) |
| microSD | SDMMC1 (PC8-PC12, PD2). Used for logs only; parameters go in internal flash |
| On-board flash chips | 8 MB QSPI and 8 MB SPI (PB3/PB4/PD7, CS on PD6 through SB3). Both unused |

**LSM6DSO wiring** (SPI1, exactly where IMU1 sat on the H723):

| LSM6DSO pin | MCU pin | Header P2 pin |
|---|---|---|
| VCC | 3V3 | 2 |
| GND | GND | 15 |
| SCL / SPC | PA5, SPI1_SCK | 22 |
| SDA / SDI | PA7, SPI1_MOSI | 24 |
| SDO / SA0 | PA6, SPI1_MISO | 23 |
| CS | PA4 | 21 |
| INT1, INT2 | not connected | |

Use the same pin map as the H723 for everything else, so whatever the
owner wired to the H723 works unchanged:

- **Serial ports:** telem1 on USART1 (PA9/PA10), telem2 on USART3 (PD8/PD9),
  GPS on USART2 (PD5/PD6), ELRS receiver on USART6 (PC6 TX, PC7 RX).
- **I2C1** for a baro and compass: PB8 SCL, PB9 SDA.
- **Motors:** PB0, PB1 (TIM3) and PA0-PA3 (TIM2).
- **Battery ADC:** PC0 and PC1.

`gfg/docs/weact-h723-pinout.png` draws this map. The only difference is
that IMU2 and IMU3 are not fitted on this board.

## Step 1: let ArduPilot's ASM330 driver accept the LSM6DSO

ArduPilot has no LSM6DSO driver. However, `AP_InertialSensor_ASM330`
drives an ST chip with the same register map, and every setting it uses is
valid on the LSM6DSO:

- 3333 Hz output rate for accel and gyro;
- ±2000 °/s and ±16 g;
- the tagged FIFO at 0x78;
- the temperature sensor at 0x20.

The only difference is the ID: the LSM6DSO answers WHO_AM_I (0x0F) with
**0x6C**, and the ASM330 with 0x6B.

In `ardupilot/libraries/AP_InertialSensor/AP_InertialSensor_ASM330_registers.h`,
next to `#define WHO_AM_I 0x6B`, add:

```c
#define WHO_AM_I_LSM6DSO 0x6C   // LSM6DSO/LSM6DSOX share the ASM330 register map
```

In `AP_InertialSensor_ASM330.cpp`, `hardware_init()`, change the check to:

```c
if (whoami != WHO_AM_I && whoami != WHO_AM_I_LSM6DSO) {
```

Don't change anything else in the driver. The chip will report itself as
an ASM330 (in `INS_ACC_ID` and `INS_GYR_ID`); that is expected.

## Step 2: create the board definition

Create the folder `ardupilot/libraries/AP_HAL_ChibiOS/hwdef/WeActH743/`
with the three files below. Board ID 7430 is unofficial and for local use
only; it isn't in `Tools/AP_Bootloader/board_types.txt`, and neither are
the H723's 7230 and 7231.

**`hwdef.dat`**

```
# hw definition file for processing by chibios_hwdef.py
# for the WeAct MiniSTM32H7xx core board fitted with an STM32H743VIT6,
# with an LSM6DSO breakout and other modules wired to the headers.
# Same pin map as WeActH723

MCU STM32H7xx STM32H743xx

# board ID. Unofficial ID for local use, not allocated in
# Tools/AP_Bootloader/board_types.txt
APJ_BOARD_ID 7430

# on-board 25MHz crystal
OSCILLATOR_HZ 25000000

FLASH_SIZE_KB 2048

# bootloader takes the first 128k sector
FLASH_RESERVE_START_KB 128

# parameters in the last two 128k sectors (14 and 15), so they don't
# depend on the microSD card
STORAGE_FLASH_PAGE 14
define HAL_STORAGE_SIZE 32768

# USB
PA11 OTG_FS_DM OTG1
PA12 OTG_FS_DP OTG1

PA13 JTMS-SWDIO SWD
PA14 JTCK-SWCLK SWD

# order of UARTs (and USB)
SERIAL_ORDER OTG1 USART1 USART3 USART2 USART6

# USART1 (telem1)
PA9  USART1_TX USART1
PA10 USART1_RX USART1

# USART3 (telem2)
PD8 USART3_TX USART3
PD9 USART3_RX USART3

# USART2 (GPS1)
PD5 USART2_TX USART2
PD6 USART2_RX USART2

# USART6 (RC input, SERIAL4): ELRS receiver
PC6 USART6_TX USART6
PC7 USART6_RX USART6
define DEFAULT_SERIAL4_PROTOCOL SerialProtocol_RCIN

# SPI1 for the LSM6DSO breakout
PA5 SPI1_SCK SPI1
PA6 SPI1_MISO SPI1
PA7 SPI1_MOSI SPI1
PA4 IMU1_CS CS

# I2C1 for external baro and compass
PB8 I2C1_SCL I2C1
PB9 I2C1_SDA I2C1
I2C_ORDER I2C1

# on-board microSD slot, for logs
PC8  SDMMC1_D0 SDMMC1
PC9  SDMMC1_D1 SDMMC1
PC10 SDMMC1_D2 SDMMC1
PC11 SDMMC1_D3 SDMMC1
PC12 SDMMC1_CK SDMMC1
PD2  SDMMC1_CMD SDMMC1
define HAL_OS_FATFS_IO 1

# ADC for an analog power module, enable with BATT_MONITOR=4
PC0 BATT_VOLTAGE_SENS ADC1 SCALE(1)
PC1 BATT_CURRENT_SENS ADC1 SCALE(1)
define HAL_BATT_VOLT_PIN 10
define HAL_BATT_CURR_PIN 11
define HAL_BATT_VOLT_SCALE 11.0
define HAL_BATT_CURR_SCALE 40.0

# on-board blue LED
PE3 LED0 OUTPUT LOW GPIO(90)
define AP_NOTIFY_GPIO_LED_1_ENABLED 1
define AP_NOTIFY_GPIO_LED_1_PIN 90
define HAL_GPIO_LED_ON 1

# Motors. TIM5 is the ChibiOS system timer, so PA0-PA3 use TIM2
PB0 TIM3_CH3 TIM3 PWM(1) GPIO(50)
PB1 TIM3_CH4 TIM3 PWM(2) GPIO(51)
PA0 TIM2_CH1 TIM2 PWM(3) GPIO(52)
PA1 TIM2_CH2 TIM2 PWM(4) GPIO(53)
PA2 TIM2_CH3 TIM2 PWM(5) GPIO(54)
PA3 TIM2_CH4 TIM2 PWM(6) GPIO(55)

# default to all pins low to avoid ESD issues
DEFAULTGPIO OUTPUT LOW PULLDOWN

# LSM6DSO, max 10MHz SPI. Kept slow as it is on jumper wires
SPIDEV lsm6dso SPI1 DEVID1 IMU1_CS MODE3 1*MHZ 4*MHZ

# chip flat and facing up, X arrow towards the nose. The 180 degree
# roll turns the chip's Z up axis into ArduPilot's Z down. Check this
# against how the owner actually mounted the module (step 5)
IMU ASM330 SPI:lsm6dso ROTATION_ROLL_180

# one baro, probe the common breakout boards
BARO BMP280 I2C:0:0x76
BARO BMP280 I2C:0:0x77
BARO DPS310 I2C:0:0x76
BARO DPS310 I2C:0:0x77
BARO MS5611 I2C:0:0x77

# allow booting without a baro for bench testing. Remove once a baro is
# connected, as this also skips the baro arming check
define HAL_BARO_ALLOW_INIT_NO_BARO 1

# probe the i2c bus for all possible external compass types
define AP_COMPASS_PROBING_ENABLED 1
define HAL_I2C_INTERNAL_MASK 0
define HAL_COMPASS_AUTO_ROT_DEFAULT 2
```

Two things are left out on purpose:

- **`minimize_features.inc`:** the H743 has room for the full feature set,
  including CRSF telemetry back to the radio, which the H723 had to drop.
- **`no_bootloader_DFU.inc`:** so the bootloader can later be updated
  over MAVLink.

**`hwdef-bl.dat`**

```
# hw definition file for processing by chibios_hwdef.py
# for the WeAct MiniSTM32H7xx core board (STM32H743VIT6) bootloader

MCU STM32H7xx STM32H743xx

# board ID. Unofficial ID for local use, not allocated in
# Tools/AP_Bootloader/board_types.txt
APJ_BOARD_ID 7430

# on-board 25MHz crystal
OSCILLATOR_HZ 25000000

FLASH_SIZE_KB 2048

# bootloader starts at zero offset
FLASH_RESERVE_START_KB 0

# the location where the bootloader will put the firmware
FLASH_BOOTLOADER_LOAD_KB 128

# order of UARTs (and USB)
SERIAL_ORDER OTG1

# USB
PA11 OTG_FS_DM OTG1
PA12 OTG_FS_DP OTG1

PA13 JTMS-SWDIO SWD
PA14 JTCK-SWCLK SWD

PE3 LED_BOOTLOADER OUTPUT LOW
define HAL_LED_ON 1

# Add CS pins to ensure they are high in bootloader
PA4 IMU1_CS CS
```

**`defaults.parm`** holds the ELRS settings that worked on the H723:

```
# ELRS receiver on SERIAL4 (USART6), CRSF at 420k baud
RC_OPTIONS 8736
RSSI_TYPE 3
FLTMODE_CH 6
RC5_OPTION 153
```

Don't copy the H723's `defaults.parm`. Its `CUST_ROT_*` values belong to
that board's hand-soldered BMI160s.

## Step 3: build

```
C:\cygwin64\bin\bash.exe --login -c "BOARD=WeActH743 /cygdrive/c/Users/abhih/Downloads/gfg/build-weact.sh all"
```

This writes:

- `ardupilot/Tools/bootloaders/WeActH743_bl.bin` and `.hex`;
- `ardupilot/build/WeActH743/bin/arducopter.apj`;
- `ardupilot/build/WeActH743/bin/arducopter_with_bl.hex`, the bootloader
  and firmware combined, which is used for the first flash.

If the bootloader didn't exist when `waf configure` ran, the `_with_bl.hex`
file is missing. Run the `copter` step again.

If the firmware is too big for flash, add `include ../include/minimize_features.inc`
at the end of `hwdef.dat`. It shouldn't be needed: the MatekH743 uses the
same flash layout with full features.

The first H743 build used Waf output directories `build/h743-boot` and
`build/h743-copter` because the shared Waf cache referenced a missing H723
linker file. The resulting `.apj` and `_with_bl.hex` are in
`ardupilot/build/h743-copter/WeActH743/bin/`.

## Step 4: first flash over DFU (the owner presses buttons)

The board has no ArduPilot bootloader yet, so the first flash goes
through ST's built-in DFU mode.

1. Ask the owner to plug the H743 in over USB, then hold **BOOT0**, tap
   **NRST** and release **BOOT0**.
2. Check that the board is in DFU mode: it shows up as USB VID `0483`,
   PID `DF11`. In PowerShell:
   `Get-PnpDevice -PresentOnly | ? InstanceId -match 'VID_0483&PID_DF11'`
3. Flash it, erasing the whole chip (WeAct's factory demo goes too):
   ```
   & "C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe" -c port=usb1 -e all -d "C:\Users\abhih\Downloads\gfg\ardupilot\build\WeActH743\bin\arducopter_with_bl.hex" -v -s 0x08000000
   ```
4. The bootloader appears as `WeActH743-BL` and Copter as `WeActH743`.
   On the first flash both used VID `1209`, PID `5741`, and COM9. If the
   bootloader port disappears and Copter does not enumerate, release BOOT0
   and tap NRST. Check the assigned COM number before opening the port.

Later updates don't need the buttons:

```
BOARD=WeActH743 build-weact.sh upload /dev/ttyS<n-1>
```

The uploader checks the board ID, so it refuses to flash the wrong board.

## Step 5: verify

Use Cygwin `python3`, with Mission Planner disconnected.

1. **Parameters:** run
   `python3 tools/params.py /dev/ttyS<n-1> save h743/first-boot.param`
   from the gfg folder. Then check that the IMU and storage work:
   - `INS_ACC_ID` and `INS_GYR_ID` are non-zero;
   - there is no second IMU;
   - after a reboot, a test parameter you set is still there (it lives in
     internal flash).
2. **Boot messages:** read the STATUSTEXT messages.
   - A line like `ASM330: unexpected acc/gyro WHOAMI 0x..` means the driver
     didn't find the chip; see the table below.
   - A "Config error" about the INS means no IMU was found at all.
3. **Orientation:** stream ATTITUDE (MAVLink message 30), either with a
   short script built on `fusion/record.py`'s `Link`, or by asking the
   owner to watch Mission Planner's HUD. Ask the owner to:
   - hold the board level: roll and pitch should be about 0;
   - tilt the nose up: pitch should go positive;
   - lower the right side: roll should go positive.

   If an axis is wrong, ask the owner how the module is mounted (which way
   its X arrow points, chip up or down) and change the `ROTATION_` in
   `hwdef.dat`, then rebuild and upload.
4. **Noise:** with the board still, gyro values should sit within a few
   hundredths of a degree per second and the accel at about 1 g total.
   No SPI or FIFO error messages should repeat.
5. **ELRS:** if it is wired, `python3 tools/rc.py /dev/ttyS<n-1> --secs 15`
   should show the sticks moving.
6. **Calibration:** the owner does the accelerometer and radio calibration
   in Mission Planner. Tell them when it's ready for that.
7. **Backup:** after calibration, save
   `python3 tools/params.py /dev/ttyS<n-1> save params/weact-h743.param`.

**If WHO_AM_I comes back wrong:**

| WHO_AM_I read | Meaning |
|---|---|
| 0x6C | LSM6DSO. Works with step 1 |
| 0x6B | ASM330, LSM6DSR or ISM330. Works without step 1 |
| 0x69 or 0x6A | LSM6DS3 or LSM6DS3TR-C. These have a different FIFO, so this driver can't run them. Stop and tell the owner |
| 0x00 or 0xFF | Nothing answering. Check power, GND, CS on PA4, and MISO/MOSI swapped. Try a slower SPIDEV speed |

## Step 6: keep the repo in step

1. Add `WeActH743` to the board loop in `gfg/tools/sync_port.sh`, then run
   it. It copies the hwdef folder and bootloader into `gfg/ardupilot-port/`
   and regenerates `ardupilot-core.patch`, which now includes the ASM330
   change.
2. Update `gfg/README.md` and `gfg/ardupilot-port/README.md` to mention the
   H743 board (ID 7430). Add the LSM6DSO WHO_AM_I change to the patch list.
3. Leave committing to the owner unless they ask you to.

## Done when

- The H743 boots ArduPilot Copter from its own bootloader and shows up
  over USB.
- One IMU (the LSM6DSO) is detected, attitude follows the board the right
  way round, and no IMU errors repeat.
- Parameters survive a reboot without the microSD card.
- The hwdef folder, bootloader and updated patch are in `gfg/ardupilot-port/`.
- You've told the owner the COM port, anything you changed beyond this
  README, and what they still need to do: accel and radio calibration in
  Mission Planner.
