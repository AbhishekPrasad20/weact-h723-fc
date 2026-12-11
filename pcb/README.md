# H743 flight controller carrier board

A 2-layer, 100 × 100 mm board that the WeAct MiniSTM32H743 plugs into.
It carries three SmartElex LSM6DSO IMUs and a 2.54 mm header for every
peripheral.

![top](out/render_top.png)

## Files

| File | What it is |
|---|---|
| `out/carrier_gerbers_jlcpcb.zip` | **Upload this to JLCPCB** (Gerbers and drill files) |
| `carrier.kicad_pcb`, `carrier.kicad_pro` | The KiCad 10 project, routed |
| `out/render_top.png`, `out/render_bottom.png` | 3D renders |
| `out/drc_errors.rpt`, `out/drc_all.rpt` | Design rule check results |
| `gen_board.py` | Places every part and sets every connection. Edit this to change the board |
| `route.py` | Autoroutes it with Freerouting (`tools/`), then pours ground on both layers |
| `build.ps1` | Runs everything: `powershell -ExecutionPolicy Bypass -File build.ps1` |

To reroute the board, download [Freerouting 1.9.0](https://github.com/freerouting/freerouting/releases/tag/v1.9.0)
and save its JAR as `tools/freerouting-1.9.0.jar` inside this folder.

## Ordering (JLCPCB)

Upload the zip, then set:
- **Layers:** 2
- **Size:** 100 × 100 mm (detected from the file)
- **Thickness:** 1.6 mm
- **Surface finish:** HASL, either kind
- **Assembly:** none

Everything else stays at default. The tracks are 0.25 mm and the gaps
0.2 mm, so it's well inside JLCPCB's basic limits.

## Layout

The front of the board is the top edge, marked FRONT.
- **Front edge:** IMU1, IMU3 and IMU2, left to right. Each sits on its own
  SPI bus, and all three face the same way: INT row to the front, so the
  chip's X arrow points forward.
- **Middle:** the WeAct board, on two 2×22 female sockets. USB-C and the
  microSD card are at the back edge.
- **Left side:** motors and power.
- **Right side:** serial ports and I2C.
- **Under the WeAct:** the small SMD parts. Fit them before plugging the
  WeAct in.

| Header | Pins (pin 1 is the square pad) | MCU |
|---|---|---|
| J1 MOTORS / SERVOS | 10 outputs. Rows from the front: signal, servo rail, GND | M1 PB0, M2 PB1, M3–M6 PA0–PA3, M7–M10 PD12–PD15 |
| J2 POWER MODULE | 5V, 5V, CUR, VOL, GND, GND (Pixhawk order) | CUR PC1, VOL PC0 |
| J3 5V IN | 5V, GND, from a BEC | |
| J5 BUZZER | +5V, − (switched by Q1). Powered from J2/J3, so it stays silent on USB alone | PE5 |
| J6 VBAT | BAT+, GND. Battery straight in, up to 6S, through the R1/R2 divider beside it | PC0 |
| J7 ADC 3.3V | 3V3, AD1, AD2, GND. 3.3 V max | PC4, PC5 |
| J8 I2C2 | 3V3, SCL, SDA, GND | PB10, PB11 |
| J9 AUX OUT | 5V, A1, A2, A3, GND | PE9, PE11, PE6 |
| J10 SERIAL6 | 5V, TX, RX, GND | UART7 PE8/PE7 |
| J11 GPS (SERIAL3) | 5V, TX, RX, SCL, SDA, GND | USART2 PD5/PD6, I2C1 |
| J12 TELEM1 (SERIAL1) | 5V, TX, RX, GND | USART1 PA9/PA10 |
| J13 TELEM2 (SERIAL2) | 5V, TX, RX, GND | USART3 PD8/PD9 |
| J14 RC (SERIAL4) | 5V, TX, RX, GND. ELRS receiver | USART6 PC6/PC7 |
| J15 I2C1 | 3V3, SCL, SDA, GND. Baro or compass | PB8, PB9 |
| J16 SERIAL5 | 5V, TX, RX, GND | UART4 PD1/PD0 |
| J17 SERIAL7 | 5V, TX, RX, GND | UART8 PE1/PE0 |

TX and RX are named from the flight controller's side, so a peripheral's RX
goes to TX.

**Power:**
- 5V comes from the power module (J2) or a BEC (J3), through D1. D1 stops
  the BEC and USB from feeding each other's 5V.
- With only USB plugged in, every 5V header still gets USB's 5V, so the GPS
  and receiver work on the bench.
- The servo rail (the middle row of J1) is separate. Feed it by plugging a
  BEC into any spare + / − pair on J1, as on a Pixhawk, or bridge JP1 with
  solder to run it from the board's 5V. Only bridge JP1 for small servos.
  ESCs don't use the rail.

## Parts

| Ref | Part | Qty | Notes |
|---|---|---|---|
| | WeAct MiniSTM32H743 | 1 | Needs 2× 2×22 male headers, pins pointing down |
| U1 | 2×22 female socket, 2.54 mm | 2 | |
| M1–M3 | SmartElex LSM6DSO | 3 | Each needs 2× 1×6 male headers |
| J1 | 3×10 male header, 2.54 mm (or 3× 1×10) | 1 | |
| J2, J11 | 1×6 male header | 2 | |
| J3, J5, J6 | 1×2 male header | 3 | |
| J7, J8, J10, J12–J17 | 1×4 male header | 9 | |
| J9 | 1×5 male header | 1 | |
| D1 | SS34 Schottky, SMA | 1 | Bar (cathode) towards the "+5V" side, as on the silkscreen |
| D2 | 1N4148W, SOD-123 | 1 | Only with a buzzer |
| Q1 | AO3400A N-MOSFET, SOT-23 | 1 | Only with a buzzer |
| C1, C2 | 10 µF 0805, 10 V or more | 2 | |
| C3–C5 | 100 nF 0805 | 3 | |
| R1 | 10 kΩ 0805 | 1 | Only when the battery is wired to J6 and no power module is used |
| R2 | 1 kΩ 0805 | 1 | Same as R1 |
| R3 | 100 Ω 0805 | 1 | Only with a buzzer |
| R4 | 10 kΩ 0805 | 1 | Only with a buzzer |
| R5–R8 | 2.2 kΩ 0805 | 4 | Only if your I2C modules have no pull-ups (most do) |

## Assembly order

1. Solder the SMD parts first. Most end up under the WeAct. R1 and R2 sit
   beside the VBAT header.
2. Solder the three IMUs flat, with the INT row towards FRONT. Use short
   male headers through both rows of six, so each module is held at all
   twelve pins.
3. Solder the two 2×22 sockets.
4. Solder the headers you need.
5. Plug in the WeAct with its USB-C towards the back edge. Use M3 nylon
   standoffs in its four corner holes to stop it shaking loose.

## Firmware

Some headers need firmware changes before they work:
- SERIAL5–7 (UART4, UART7, UART8)
- I2C2
- motor outputs 7–10 (TIM4)
- the buzzer (PE5)
- AUX1–3
- the ADC inputs PC4 and PC5

Everything already in the WeActH743 hwdef works unchanged: IMU1–3, motors
1–6, the power module, telemetry, GPS, the ELRS receiver and I2C1.

The IMUs face the same way as in the current hwdef (`ROTATION_ROLL_180`).
Check them with a tilt test once the board is built.
