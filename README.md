# WeAct H723 and H743 flight controllers

ArduPilot Copter running on a WeAct MiniSTM32H723 core board (STM32H723VGT6,
550 MHz). Three BMI160 IMUs on their own SPI buses and an ELRS receiver turn
it into a flight controller. Part of the firmware runs from the board's
8 MB OSPI flash.

The second flight controller, **WeAct MiniSTM32H743** (STM32H743VIT6, board
ID 7430), uses an **STMicroelectronics LSM6DSO IMU** with a three-axis
accelerometer and three-axis gyroscope. The [initial bench build](h743/)
used one LSM6DSO. The [KiCad carrier board](pcb/) supports up to three.
The H743 stores parameters in internal flash.

![Pinout](docs/weact-h723-pinout.png)

## What's here

| Path | What it is |
|---|---|
| [`ardupilot-port/`](ardupilot-port/) | The ArduPilot port: board definitions, bootloaders and a patch to ArduPilot's own files |
| [`fusion/`](fusion/) | Sensor fusion playground: complementary, Mahony and Kalman filters run on the three IMUs and compared with ArduPilot's EKF, plus IMU alignment calibration and noise analysis |
| [`tools/`](tools/) | `params.py` saves and restores all parameters, `rc.py` shows the live RC channels, `pinout_diagram.py` draws the pinout from the hwdef, `sync_port.sh` refreshes `ardupilot-port/` |
| [`params/`](params/) | Parameter backup from the board, with its calibration |
| [`docs/`](docs/) | The pinout diagram |
| `build-weact.sh` | Build script used under Cygwin on Windows |

## Hardware

- **WeAct MiniSTM32H723:** 25 MHz crystal, 8 MB Puya PY25Q64HA OSPI flash and a microSD slot. Parameters and logs live on the microSD card, so a card must be fitted.
- **3 × BMI160 breakouts,** one each on SPI1, SPI2 and SPI4. They're mounted at 0°, 90° and 180°, so their axis errors don't line up. Custom rotations in `defaults.parm` correct each module's measured tilt and twist.
- **ExpressLRS receiver** on UART6 (CRSF at 420k baud).
- **Supported in the firmware but not fitted yet:** GPS, compass and barometer (I2C1), two telemetry radios, an analog power module and six motor outputs.

## Building

ArduPilot isn't included. Clone it next to this folder as `ardupilot/`, then
apply the port as described in [`ardupilot-port/README.md`](ardupilot-port/README.md).
On Windows it builds in Cygwin with GCC 10-2020-q4 (`gcc-arm-none-eabi`), using `build-weact.sh`.

## License

`ardupilot-port/` is GPLv3, like ArduPilot.
