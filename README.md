# Servo gimbal: velocity-form PID control (Arduino Nano + MPU6050)

Process Control and Dynamics, hardware PID assignment. Joe Tuft and Jonathan Barnes.

| What | Where |
|---|---|
| PID controller (velocity form, runs on the Nano) | `src/pid_experiment.cpp` |
| Data logging, plots, metrics, FOPDT fit + IMC tuning | `analysis/gimbal_lab.py` |
| Raw data and per-run plots | `data/` |
| Report figures and closed-loop simulation of each tuning | `report/` |
| Everyday stabilizer program / setup + calibration program | `src/main.cpp` / `src/setup_test.cpp` |

## Hardware and build

Closed-loop version of the HowToMechatronics DIY gimbal. The sensor rides on
the phone platform, so each axis is a PI feedback loop that drives the measured
platform angle to its setpoint. (The original measures the handle and
counter-rotates open loop.)

```
src/
  config.h        <- every setting: pins, gains, offsets, yaw mode
  main.cpp        <- the gimbal controller          (env:gimbal)
  setup_test.cpp  <- calibration + direction test   (env:setup)
  imu.cpp/.h      <- MPU6050 DMP wrapper (shared)
  gimbal_servo.h  <- fractional-degree servo helper
```

Libraries (`electroniccats/MPU6050`, the maintained Arduino version of
jrowberg's i2cdevlib MPU6050 code, plus `Servo`) download automatically on the
first build.

## Wiring

| Part | Nano pin |
|---|---|
| Yaw servo signal | D10 |
| Pitch servo signal | D9 |
| Roll servo signal | D8 |
| MPU6050 SDA / SCL | A4 / A5 |
| MPU6050 VCC / GND | 5V / GND |
| MPU6050 INT | not used |

Power the servos from the buck converter, not from the Nano's 5V pin, and tie
all grounds together.

## Step 1: open the project
VS Code → PlatformIO (alien icon) → **Open Project** → choose this
`controlsProject` folder. Wait for it to finish indexing.

## Step 2: run the setup program once
1. In the bottom status bar, switch the environment to **env:setup**
   (or PlatformIO sidebar → `setup` → Upload and Monitor).
2. **Upload**, then open the **Serial Monitor** (plug icon, 115200 baud).
3. Follow the prompts:
   - **Calibration:** platform level and still → press Enter → copy the printed
     `#define ... OFFSET` block into `config.h`.
   - **Direction test:** gimbal on the table, hands off → press Enter. Each servo
     moves 20° and back. Copy the printed `SRC_` / `DIR_` lines into `config.h`.
   - **Live angles:** tilt it by hand and check that the numbers make sense.

## Step 3: run the gimbal
Switch to **env:gimbal**, upload, and open the monitor. On power-up the servos
center for 4 s while the sensor settles (keep it still for the gyro
calibration), then it starts stabilizing. The monitor prints the measured
angles (P R Y), the yaw error, and the servo commands (sP sR sY).

## Tuning (config.h)
Each axis is `servo = center + DIR·(Kp·e + Ki·∫e dt)`.

- **Sluggish, slowly drifts back to level:** raise `KI_*`.
- **Oscillates or buzzes:** lower `KP_*` first, then `KI_*`.
- **Runs straight to an end stop:** that axis's `DIR_` sign is wrong. Re-run
  setup or flip it.
- **Settles slightly tilted:** adjust `TRIM_PITCH` / `TRIM_ROLL`.
- **Yaw too lazy or too twitchy following the handle:** change
  `YAW_FOLLOW_TAU` (seconds).
- **To give up on yaw:** `#define YAW_MODE YAW_MODE_OFF`.

## Troubleshooting
- **Upload "not in sync":** in `platformio.ini`, set `board = nanoatmega328`.
- **Fast-blinking onboard LED / "MPU6050 not found":** check the I2C wiring.
- **Nano resets when the servos move hard:** the supply is browning out. MG996Rs
  can draw over 1 A each, so you need a beefier converter or a capacitor
  (~470–1000 µF) across the servo 5V.

## PID experiments (controls assignment)
`src/pid_experiment.cpp` (**env:pid**) runs a velocity-form PID on pitch and
roll and logs data over USB. `analysis/gimbal_lab.py` runs the tests from your
Mac, saves CSVs to `data/`, makes the plots, and computes metrics.

```
pip install -r analysis/requirements.txt
cd analysis
python gimbal_lab.py run step --axis pitch --amp 20          # model + IMC tuning
python gimbal_lab.py run sp   --axis pitch --kc 0.6 --ti 0.1 --td 0.015
python gimbal_lab.py run dist --axis pitch --kc 0.6 --ti 0.1 --td 0.015 --dist 15
python gimbal_lab.py run log  --axis pitch --kc 0.6 --ti 0.1 --td 0.015 --dur 20
python gimbal_lab.py compare ../data/sp_pitch_*.csv --out ../data/sp_compare.png
```
Close the PlatformIO serial monitor before running the script.
