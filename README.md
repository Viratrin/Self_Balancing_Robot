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
├── backups/                earlier single-file versions of the sketch, for reference
└── 3d_printing/            the printed chassis: ready-to-print plates, single parts, source, assembly guide
    └── print_plates/       the three plates that were printed for this robot
```
---

## File descriptions

### `balancing_robot.ino`: main sketch

It holds only `setup()` and `loop()`. Each one calls the modules in a fixed order.

**`setup()`**

1. `motorsBegin()`: motor pins set up, driver off
2. `encodersBegin()`: encoder interrupts on D2 and D3
3. `remoteBegin()`: software serial receiver on D4
4. `Serial.begin(115200)`: USB log
5. `imuBegin()`: MPU-6050 configured
6. `calibrateImu()`: gyro bias measured (about 2 s, keep robot still)
7. prints `Ready. D7 to GND enables motors`, then the `cfg:` settings line

**`loop()`** runs one control update every `LOOP_US` (5 ms):

1. If D7 has been opened, stop the motors immediately.
2. Wait until 5 ms have passed since the last update.
3. `readRemote()`: take any joystick bytes that have arrived.
4. `readTilt()`: one 14-byte read from the IMU.
5. Subtract `BALANCE_ANGLE_DEG` from the tilt, so 0° means balanced. Subtract `gyroBias` from the rate.
6. `updateAngle()`: complementary filter, which updates `angle`.
7. `startGate()`: decides whether the motors may run (`armed`).
8. `updateSpeedLoop()`: encoders and remote set the lean to hold (`targetAngle`).
9. `balanceDemand()`: the PD controller turns the lean error into `demand`, in PWM units.
10. `motorCommand()` for each motor: demand ± turn, plus that motor's start boost, gives the PWM.
11. `driveMotors()`.
12. Crash recorder: store a sample, and if the robot has fallen, stop the motors and print the dump.
13. `logUpdate()`: one CSV line every 4 updates (50 Hz).

### `config.h`: settings

This is the only file you normally change. 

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
| `stopMotors()` | Driver off (STBY low) and PWM 0. |
| `motorCommand(demand, startPos, startNeg)` | Turns the controller's demand into one motor's PWM. |
| `haltWithMessage(msg)` | Stops the motors, prints the message and stops the program. |
| `driving` | True while the driver is enabled. |

### `encoders.h / .cpp`: wheel encoders

- Each wheel has a magnet ring and a Hall sensor. Every change of the sensor's output (`CHANGE` interrupt) is one tick: 8 ticks per wheel turn, about 25.5 mm of travel each.
- `onTickA()` / `onTickB()` run as interrupts on D2 and D3. They count the tick and store the time between ticks.
- The sensors can't tell direction. Each tick is counted in the direction its motor was last driven (`dirA` / `dirB`, set by `driveMotors()`).
- `readEncoders()` copies the counts and times with interrupts paused, so a tick can't change them halfway through the copy.
- `wheelSpeed()`: speed = one tick of travel ÷ time between ticks.

### `imu.h / .cpp`: MPU-6050

| Function | Purpose |
|---|---|
| `imuBegin()` | I²C at 400 kHz with a 10 ms timeout, and the sensor at 0x68. Settings: ±2 g, ±500 °/s, 44 Hz internal low-pass filter, 1 kHz sample rate. |
| `calibrateImu()` | Averages 400 gyro readings (about 2 s) into `gyroBias`, the gyro's reading at rest. |
| `readTilt(tilt, rate, accelOK)` | Reads accelerometer and gyro in one 14-byte burst. `tilt` = the accelerometer angle, `atan2(-x, z)` in degrees. `rate` = the gyro's Y axis (rotation about the wheel axle) in °/s. `accelOK` = the total acceleration is within 0.75–1.25 g, meaning the robot isn't being bumped, so the accelerometer angle can be trusted. Returns false if the I²C read failed. |

### `remote.h / .cpp`: joystick receiver

- Receives the ESP's messages on D4 with `SoftwareSerial` at 38400 baud.
- `readRemote()` takes whatever bytes have arrived.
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
| `updateSpeedLoop(armed, dt)` | Wheel speed (`speedEst`, smoothed) and distance from "home" (`posM`). It ramps the remote's commands into `speedSet` / `turnSet`. While driving, home moves along at `speedSet`, but never more than `DRIVE_LAG_LIMIT_M` ahead of the robot. Result: `targetAngle = −(KV·(speedEst − speedSet) + KX·posM)`, limited to ±`TARGET_LIMIT_DEG`. Until balancing starts, home follows the robot, so home is the spot where it starts balancing. |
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

- Creates a WiFi access point, `BalanceBot`.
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

## 3D-printed chassis

Everything needed to print the body is in `3d_printing/`. The chassis has two motor side frames ("cheeks"), a lower deck for the battery pack and IMU, and an upper deck for the electronics. The decks slide into slots in the cheeks and are locked by small keys, so no glue is needed. Two rails on the upper deck carry the SparkFun baseplate with the RedBoard and breadboard.

**To print, use the three plates in `3d_printing/print_plates/`.** Each one already has the right number of copies of each part:

| Plate | Contains |
|---|---|
| `01_side_frames.stl` | 2 motor side frames |
| `02_battery_deck_keys_spacers.stl` | lower (battery) deck, 8 locking keys, 4 IMU spacers |
| `03_electronics_deck_holder_rails.stl` | upper (electronics) deck, 2 baseplate rails |

Suggested settings: PLA or PETG, 0.20 mm layers, 3 perimeters, 25% infill. Print every part flat, as exported, at 100% scale. No supports are needed.

The rest of `3d_printing/`:

| File | Purpose |
|---|---|
| `README.md` | fit checks before printing, then assembly step by step |
| `Assembly.svg` | exploded drawing showing where each part goes |
| `Fit_sheet.pdf` | print on US Letter at actual size and compare your parts with the outlines |
| `cheek.stl`, `battery.stl`, `electronics.stl`, `key.stl`, `spacer.stl`, `holderRail.stl` | the same parts one by one, for reprinting a single part |
| `gauge.stl` | small test piece for checking the motor screw holes before the full print |
| `chassis.scad` | the whole assembly, viewable in OpenSCAD |
| `build.cjs`, `check.cjs` | Node.js scripts that regenerate the STLs and check them (`node build.cjs`, then `node check.cjs`) |

`3d_printing/README.md` was written when the plan was for the NodeMCU to run everything, so it describes a breadboard carrying the NodeMCU and driver. The frame is the same. This robot uses its "already bonded to the SparkFun holder" option: the baseplate sits on the two rails.

**Mount the IMU with its Y axis parallel to the wheel axle.** The code reads the gyro's Y axis as the pitch rate. If the IMU, the battery or anything heavy moves, re-measure `BALANCE_ANGLE_DEG`.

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
