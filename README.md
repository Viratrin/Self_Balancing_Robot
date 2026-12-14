# Self-balancing robot

A two-wheeled robot that balances upright on an Arduino Uno and can be driven from a phone.

- An MPU-6050 measures the lean.
- Hall encoders measure the wheels.
- A PD controller, with a speed and position loop around it, drives two gearmotors through a TB6612FNG driver.
- An ESP8266 NodeMCU hosts a joystick web page and relays its commands to the Uno over one wire.

The Uno does all the balancing. The ESP only passes commands along.

---

## Folder layout

```
├── balancing_robot.ino     main sketch: setup() and loop(). This is the file you upload.
├── config.h                every pin, tuning value and feature switch
├── motors.h / .cpp         TB6612FNG driver: enable, drive, stop, demand -> PWM
├── encoders.h / .cpp       wheel encoder ticks (interrupts) and wheel speed
├── imu.h / .cpp            MPU-6050 setup, gyro calibration, reading tilt and rate
├── remote.h / .cpp         receives joystick messages from the ESP8266 on D4
├── balance.h / .cpp        tilt filter, start gate, speed/position loop, PD controller
├── crash_recorder.h / .cpp keeps the last 0.8 s in RAM and prints it once after a fall
├── logging.h / .cpp        everything printed to USB: settings line, CSV log, readable log
├── esp_remote/
│   └── esp_remote.ino      ESP8266 sketch: WiFi access point, joystick page, sends to the Uno
├── tools/
│   └── capture_log.py      records the Uno's USB output to files, and plots them
├── logs/                   recorded runs (created by capture_log.py)
└── backups/                earlier single-file versions of the sketch, for reference
```

The Arduino IDE compiles every `.h` and `.cpp` in the folder together with `balancing_robot.ino`, and shows them as tabs. Open and upload only the `.ino`.

The Arduino IDE requires the `.ino` to sit in a folder with the same name. After cloning or downloading this repo, rename the folder to `balancing_robot` before opening the sketch.

---

## What each file does

### `balancing_robot.ino`: main sketch

It holds only `setup()` and `loop()`. Each one calls the modules in a fixed order.

**`setup()`**

1. `motorsBegin()`: motor pins set up, driver off
2. `encodersBegin()`: encoder interrupts on D2 and D3
3. `remoteBegin()`: software serial receiver on D4
4. `Serial.begin(115200)`: USB log
5. `imuBegin()`: MPU-6050 configured
6. `calibrateImu()`: gyro bias measured (about 2 s, robot still)
7. prints `Ready. D7 to GND enables motors`, then the `cfg:` settings line

**`loop()`** runs one control update every `LOOP_US` (5 ms, which is 200 Hz):

1. If D7 has been opened, stop the motors immediately (checked on every pass, not only every 5 ms).
2. Wait until 5 ms have passed since the last update.
3. `readRemote()`: take any joystick bytes that have arrived.
4. `readTilt()`: one 14-byte read from the IMU. If the read fails, skip this update.
5. Subtract `BALANCE_ANGLE_DEG` from the tilt, so 0° means balanced. Subtract `gyroBias` from the rate.
6. `updateAngle()`: complementary filter, which updates `angle`.
7. `startGate()`: decides whether the motors may run (`armed`).
8. `updateSpeedLoop()`: encoders and remote set the lean to hold (`targetAngle`).
9. `balanceDemand()`: the PD controller turns the lean error into `demand`, in PWM units.
10. `motorCommand()` for each motor: demand ± turn, plus that motor's start boost, gives the PWM.
11. `driveMotors()`, then `countSaturation()`.
12. Crash recorder: store a sample, and if the robot has fallen, stop the motors and print the dump.
13. `logUpdate()`: one CSV line every 4 updates (50 Hz).

### `config.h`: settings

This is the only file you normally change. It has no code, only constants and two `#define` switches. The comments next to each value record why it has that value and what was tried before.

| Section | Contents |
|---|---|
| Pins and motor directions | `ARM_PIN`, `STBY`, the driver pins, `RIGHT_SIGN` / `LEFT_SIGN` (flip a motor's direction) |
| Balance controller | `KP`, `KD`, the start PWMs per motor and direction, `MAX_PWM`, `LOOP_US`, `FILTER_TAU_S` |
| Fixed balance angle | `BALANCE_ANGLE_DEG`, the accelerometer angle at which this robot balances |
| Start gate | `START_GATE_DEG` |
| Speed loop | `KV`, `KX`, `TARGET_LIMIT_DEG`, `SPEED_TAU_S` |
| Wheel encoders | pins, `TICKS_PER_REV`, `WHEEL_DIAMETER_M`, noise filter, stop timeout |
| Remote control | pins, baud rate, top speed, turn strength, ramp rates, drive lag limit, timeout |
| Logging | `LOG_MODE`, `LOG_EVERY`, `CRASH_RECORDER` and its sizes and thresholds |

### `motors.h / .cpp`: motor driver

| Function | Purpose |
|---|---|
| `motorsBegin()` | Sets the pin modes (D7 with its pull-up) and starts with the driver off. |
| `driveMotors(pwmR, pwmL)` | Sets direction and PWM (−255..255) on each channel and enables the driver (STBY high). If both commands are 0, or D7 is open, it calls `stopMotors()` instead. It also records each motor's direction in `dirA` / `dirB` for the encoders. |
| `stopMotors()` | Driver off (STBY low) and PWM 0, so the wheels coast. |
| `motorCommand(demand, startPos, startNeg)` | Turns the controller's demand into one motor's PWM. Demand within ±1 gives 0. Above that, the motor's start boost is ramped in between demand 1 and 9, then added. The result is capped at `MAX_PWM`. The boost covers the motor's stiction. Ramping it in avoids a jump from 0 to the full boost, which makes the wheels chatter near upright. |
| `haltWithMessage(msg)` | Stops the motors, prints the message and stops the program for good. Used when the IMU is missing or calibration fails. |
| `driving` | True while the driver is enabled. |

Channel A (pins 13/12/11) is the "right" motor. It's the stiffer one, so it gets the larger start boost.

### `encoders.h / .cpp`: wheel encoders

- Each wheel has a magnet ring and a Hall sensor. Every change of the sensor's output (`CHANGE` interrupt) is one tick: 8 ticks per wheel turn, about 25.5 mm of travel each.
- `onTickA()` / `onTickB()` run as interrupts on D2 and D3. They ignore a tick that comes less than `MIN_TICK_US` (2 ms) after the last one, because that must be electrical noise. Otherwise they count the tick and store the time between ticks.
- The sensors can't tell direction. Each tick is counted in the direction its motor was last driven (`dirA` / `dirB`, set by `driveMotors()`).
- `readEncoders()` copies the counts and times with interrupts paused, so a tick can't change them halfway through the copy.
- `wheelSpeed()`: speed = one tick of travel ÷ time between ticks. If the wheel is slowing down, the time since the last tick is used instead. If there has been no tick for 0.4 s, the wheel counts as stopped.

### `imu.h / .cpp`: MPU-6050

| Function | Purpose |
|---|---|
| `imuBegin()` | I²C at 400 kHz with a 10 ms timeout, and the sensor at 0x68. Settings: ±2 g, ±500 °/s, 44 Hz internal low-pass filter, 1 kHz sample rate. The comments in the code list the other options and why these were chosen. Halts with `MPU6050 missing` if the sensor isn't found. |
| `calibrateImu()` | Averages 400 gyro readings (about 2 s) into `gyroBias`, the gyro's reading at rest. It only needs the robot to be still; any pose works. Readings taken while the robot is shaken are skipped. More than 40 skipped readings halts with `Calibration failed; hold still and reset`. |
| `readTilt(tilt, rate, accelOK)` | Reads accelerometer and gyro in one 14-byte burst. `tilt` = the accelerometer angle, `atan2(-x, z)` in degrees. `rate` = the gyro's Y axis (rotation about the wheel axle) in °/s. `accelOK` = the total acceleration is within 0.75–1.25 g, meaning the robot isn't being bumped, so the accelerometer angle can be trusted. Returns false if the I²C read failed. |

### `remote.h / .cpp`: joystick receiver

- Receives the ESP's messages on D4 with `SoftwareSerial` at 38400 baud. The Uno's hardware serial port stays on USB.
- `readRemote()` takes whatever bytes have arrived and never waits for more.
- A message is 4 bytes: `0xFF` (start marker), `fb` (forward + 100), `tb` (turn + 100), and a check byte `(fb + 3·tb) % 199`. A message with a value above 200 or a wrong check byte is rejected and counted in `remoteBad`.
- A valid message sets:
  - `speedCmd`: up to ±`MAX_DRIVE_SPEED` m/s at full joystick
  - `turnCmd`: up to ±`MAX_TURN_PWM` difference between the wheels
  - `lastRemoteMs`: when it arrived

### `balance.h / .cpp`: the controller

| Function | Purpose |
|---|---|
| `updateAngle()` | Complementary filter. Each update the angle moves by `rate × dt` (gyro), then about 1% of the way toward the accelerometer angle, if `accelOK`. On the very first update after power-on the angle is set straight from the accelerometer (`needsAngleSeed`), so it's right from the start. |
| `startGate(jumperGrounded)` | After D7 is grounded, it returns false until the robot comes within `START_GATE_DEG` of balance. From then on it returns true until D7 is opened. This prevents the motors from starting with a full kick while the robot is held off balance. |
| `updateSpeedLoop(armed, dt)` | Wheel speed (`speedEst`, smoothed) and distance from "home" (`posM`). It ramps the remote's commands into `speedSet` / `turnSet`. While driving, home moves along at `speedSet`, but never more than `DRIVE_LAG_LIMIT_M` ahead of the robot. Result: `targetAngle = −(KV·(speedEst − speedSet) + KX·posM)`, limited to ±`TARGET_LIMIT_DEG`. While D7 is open, or the robot lies fallen, home is reset to where it stands. |
| `balanceDemand(rate)` | PD controller: `demand = KP·(angle − targetAngle) + KD·rate`. |

The two loops work together:

- **The PD (fast, every 5 ms)** keeps the robot at `targetAngle`.
- **The speed loop (slow)** chooses that target. To stop rolling forward, the robot has to lean back, so the loop asks for a lean against the speed and against the distance from home. To drive, it moves home along, and the robot leans into the motion.

### `crash_recorder.h / .cpp`: fall recorder

- Every 2 updates (100 Hz) it stores one 8-byte sample in a ring buffer of 80: lean, rate, demand, target, speed. That covers the last 0.8 s.
- When the lean passes `CRASH_DEG` (30°) with the motors armed, it stops the motors and prints the buffer once, between `crash_begin` and `crash_end`, with each line starting with `c,`.
- It re-arms once the lean is back under `REARM_DEG` (10°), meaning the robot has been picked up.
- Set `CRASH_RECORDER 0` in `config.h` to leave it out.

### `logging.h / .cpp`: USB output

- `printConfig()`: the `cfg:` line, printed once at startup. It records the settings each log was made with: `KP`, `KD`, `KV`, `KX`, mm per tick, the start PWMs, `maxPWM`, `acc0` (= `BALANCE_ANGLE_DEG`) and `gyro0` (the measured gyro bias). In `LOG_MODE 1` it also prints the `csv:` header.
- `logUpdate()`:
  - **`LOG_MODE 1`** (default): one CSV line at 50 Hz. A line is skipped, and counted in `skip`, if the USB buffer isn't empty, so logging never slows the control loop.
  - **`LOG_MODE 0`**: one readable line every 200 ms, for the Arduino Serial Monitor.
- `countSaturation()`: counts updates with a motor at full power (`sat`).

**CSV columns.** Values are integers, scaled as the name says: `deg_x10` = degrees × 10.

| Column | Meaning |
|---|---|
| `t_ms` | time since startup (ms) |
| `d7` | 1 = motors not armed (D7 open, or waiting at the start gate), 0 = armed |
| `deg_x10` | estimated lean (0 = balance point) |
| `dps_x10` | lean rate (°/s) |
| `demand` | PD output, PWM units |
| `pwmR`, `pwmL` | PWM sent to motor A and motor B |
| `tgt_x10` | target lean from the speed loop |
| `spd_x100` | wheel speed (cm/s) |
| `pos_cm` | distance from home (cm) |
| `cmd_x100` | commanded speed after ramping (cm/s) |
| `turn` | commanded PWM difference between the wheels |
| `sat` | updates with a motor at full power since the last line |
| `skip` | CSV lines dropped so far because the USB buffer was full |

### `esp_remote/esp_remote.ino`: ESP8266 sketch

- Creates a WiFi access point, `BalanceBot`. The password is in the sketch.
- Serves a joystick page at `http://192.168.4.1`. The page sends the joystick position every 100 ms.
- Every 100 ms sends the 4-byte message to the Uno from NodeMCU pin D4 (`Serial1`, transmit only) at 38400 baud.
- If the phone stops sending for 0.5 s, it sends centre (stop). The Uno also stops driving on its own if messages stop for 0.5 s.
- `UNO_BAUD` here must match `REMOTE_BAUD` in `config.h`.

### `tools/capture_log.py`: recording and plotting

| Command | What it does |
|---|---|
| `python tools/capture_log.py` | Records from the Uno's USB port. Pass `--port COM5` if more than one port exists. |
| `python tools/capture_log.py --plot logs/run_….csv` | Plots a run: lean and target, demand and PWM, speed / position / command and the lean rate. |
| `python tools/capture_log.py --plot logs/run_…_crash1.csv` | Plots a crash dump. |

Each recording writes three kinds of file to `logs/`:

- `run_<time>.txt`: every line exactly as received
- `run_<time>.csv`: the 50 Hz stream
- `run_<time>_crashN.csv`: one file per crash dump

Opening the port resets the Uno, so start the script first and then calibrate. Close the Arduino Serial Monitor before running it: only one program can use the port at a time.

Needs Python with `pyserial`, plus `pandas` and `matplotlib` for plotting.

---

## Hardware and wiring

| Part | Connection |
|---|---|
| TB6612FNG AIN1 / AIN2 / PWMA | D13 / D12 / D11 (motor A = right, the stiffer motor, on A01/A02) |
| TB6612FNG BIN1 / BIN2 / PWMB | D8 / D9 / D10 (motor B = left, on B01/B02) |
| TB6612FNG STBY | D6 |
| TB6612FNG VM | RedBoard VIN (4×AA pack through the barrel jack) |
| Encoder A / encoder B signal | D2 / D3 (the Uno's two interrupt pins) |
| MPU-6050 | I²C: SDA → A4, SCL → A5, address 0x68 |
| Arm jumper | D7 to GND = motors allowed, open = motors off |
| NodeMCU D4 | Uno D4 (one wire, ESP → Uno only), plus a common GND |
| NodeMCU VIN | RedBoard VIN, with 470 µF from VIN to GND. Disconnect it while the NodeMCU is on USB. |

D5 is reserved as the software serial transmit pin and is left unconnected.

---

## Setting up

**Arduino libraries:** Adafruit MPU6050 (it also installs Adafruit BusIO and Adafruit Unified Sensor). `Wire` and `SoftwareSerial` come with the Arduino IDE.

**Uno:** open `balancing_robot.ino` (from a folder named `balancing_robot`, see above), board "Arduino Uno", and upload.

**ESP8266:** install the ESP8266 board package. Open `esp_remote/esp_remote.ino`, choose the board "NodeMCU 1.0 (ESP-12E Module)", and upload with the arm jumper out.

---

## Running it

1. **Calibrate.** Power on or reset the Uno, or start `capture_log.py`, which resets it. When `Hold still for calibration` appears, keep the robot still for about 2 s. It can lie down or lean on something. Wait for `Ready`.
2. **Arm.** Ground D7. The motors stay off for now (start gate).
3. **Start.** Stand the robot up with your fingertips and tilt it slowly through upright. When it comes within 0.2° of balance the motors engage. **Let go straight away.** Holding it while the motors push gives it a shove when you release it.
4. **Drive (optional).** Join the `BalanceBot` WiFi on your phone and open `http://192.168.4.1`. Up/down = forward/back, left/right = turn, release = stop.
5. **Stop.** Open D7. The motors stop at once. Opening D7 also resets the start gate, so the next start begins at step 3 again.

After a fall the motors keep running until D7 is opened.

---

## Tuning

All tuning is in `config.h`. Change one value at a time, record a run, and compare. The `cfg:` line in each log shows which values it used.

| Setting | What it does | Raise it if… | Lower it if… |
|---|---|---|---|
| `BALANCE_ANGLE_DEG` | Accelerometer angle that counts as balanced. | — | — |
| `KP` | Push per degree of lean. | it sags far before correcting | it oscillates quickly |
| `KD` | Damping from the lean rate. | it overshoots and rocks | it buzzes or jitters |
| `RIGHT_/LEFT_START_*` | Extra PWM to get each motor turning. | wheels don't move at small leans | wheels chatter near upright |
| `KV` | Lean against wheel speed (braking). | it rolls away in one direction | braking overshoots and tips it over |
| `KX` | Lean back toward home. | it wanders far from where it started | it rocks back and forth slowly, growing each time |
| `START_GATE_DEG` | How close to balance the motors engage. | it's hard to get the motors to engage | it starts off balance |
| `MAX_DRIVE_SPEED`, `DRIVE_ACCEL` | Top speed and how fast it's reached. | driving barely moves it | driving tips it over |
| `TURN_SIGN`, `RIGHT_SIGN`, `LEFT_SIGN` | Flip a direction (1 or −1). | — | — |

**`BALANCE_ANGLE_DEG`** isn't raised or lowered; it's measured. Do it after moving the IMU, the battery or anything heavy:

1. Record a run where the robot balances in place, or one with the motors off (D7 open) where you hold it at the point where it feels weightless.
2. Average the `deg` column over the steady part.
3. Add that average to the current value.

---

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `MPU6050 missing` | IMU wiring (SDA/SCL/power) or address. |
| `Calibration failed; hold still and reset` | The robot moved during calibration. |
| `gyro0` in the `cfg:` line far from its usual value | The robot wasn't still during calibration. Reset and keep it still. |
| Motors don't start after grounding D7 | Waiting at the start gate. Tilt it slowly through upright. |
| Always falls the same direction right after starting | `BALANCE_ANGLE_DEG` is off. Re-measure it. |
| Wheels don't turn while it tips over | Check the motor wires and power; with a dead motor, the other can't move the robot alone. |
| Joystick does nothing | `bad=` rising in `LOG_MODE 0` means corrupted messages (check the baud rates match). No messages at all means check the D4 wire and common GND. |
| `skip` keeps rising in the CSV | The laptop isn't reading fast enough. Lines are dropped, but control isn't affected. |
