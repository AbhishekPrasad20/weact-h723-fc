# Sensor fusion playground

Home-made attitude filters run on the board's three IMUs, checked against
ArduPilot's EKF.

| File | What it does | Run with |
|---|---|---|
| `filters.py` | Complementary, Mahony and error-state Kalman filters, plus IMU alignment and averaging | imported |
| `record.py` | Streams all three IMUs and the EKF attitude from the board at 100 Hz into a CSV | Cygwin `python3` (needs pyserial) |
| `compare.py` | Runs every filter on every IMU and on their average, prints errors against the EKF, saves a plot to `out/` | Windows `python` (needs numpy, matplotlib) |
| `simtest.py` | Runs the filters on simulated motion with a known answer, no board needed | Windows `python` |
| `logdl.py` | Downloads a `.bin` log from the board's SD card over USB (about 300 kB/s) | Cygwin `python3` |
| `dflog.py` | Reads ArduPilot `.bin` logs, any message type | imported |
| `calibrate.py` | Finds how IMU2 and IMU3 sit relative to IMU1 (tilt, twist and gyro scale) from a recording with lots of turning; writes `imu_cal.json` | Windows `python` |
| `static.py` | Level, noise density and Allan deviation (gyro bias stability) from a recording of the board left alone | Windows `python` |

`python compare.py data/run.bin --cal imu_cal.json` uses the full calibration
instead of lining the IMUs up by tilt only. Gyro scale is calibrated relative
to IMU1, whose own scale error is unknown without a known rotation (exactly
360 degree turns, or a turntable).

Since 2026-11-04 the firmware applies the measured IMU2 and IMU3 rotations
itself (custom rotations in the board's `defaults.parm`). Logs from before
that (`max.bin`, `max3.bin` and older) need `--cal out/cal_max.json`. For
newer logs, running `calibrate.py` on a log with plenty of turning gives a
near-identity rotation plus the gyro scale differences that remain.

## Recording

Disconnect Mission Planner first, then from a Cygwin shell:

```
cd /cygdrive/c/Users/abhih/Downloads/gfg/fusion
python3 record.py /dev/ttyS5 data/run.csv --secs 35 --wait
```

Leave the board still for a few seconds, then pick it up and move it. It
records until the board has been moving for `--secs` seconds in total. `--wait`
keeps the last 10 s of stillness before it moves, which `compare.py` uses to
measure noise and to line IMU2 and IMU3 up with IMU1. Then:

```
python compare.py data/run.csv
```

## Full-rate recording (SD card)

MAVLink tops out at about 220 IMU sets a second. For every raw gyro sample
(about 1550 a second per IMU, before ArduPilot's filters), log to the SD
card instead:

1. Set `LOG_BITMASK=129` (attitude every loop, IMU at 25 Hz), `INS_RAW_LOG_OPT=2`
   (all raw gyros), then `LOG_DISARMED=1` to start logging.
2. Move the board, then set `LOG_DISARMED=0`.
3. `python3 logdl.py /dev/ttyS5 data/run.bin`, then
   `python compare.py data/run.bin --skip SECONDS` to start just before the motion.
4. Put back `LOG_BITMASK=180222` and `INS_RAW_LOG_OPT=0`.

This card only writes about 200–250 kB/s, which is why the accel comes from
the 25 Hz IMU messages. Logging the raw accel too (`IMU_RAW`, bit 19) needs
a faster card. When the card falls behind, `compare.py` fills each hole in
the log with the rotation the EKF saw over it, and says how much it filled.

## Conventions

- Body axes are FRD (X forward, Y right, Z down). Attitudes are body-to-NED rotations.
- A still accelerometer reads 1 g **up**, so a level board reads (0, 0, -9.81) m/s².
- The IMU data is ArduPilot's calibrated, rotated and 20 Hz-filtered output,
  in mG and mrad/s. The EKF works on the raw 400 Hz samples, so it is the reference.
- `ATTITUDE` already has `AHRS_TRIM` applied, so `compare.py` applies the
  same trim to the filters before comparing.
- With no compass, yaw is just the gyro added up, so it drifts in every filter, including the EKF.
