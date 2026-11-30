# House-Mapping Robot (Arduino Uno + HC-SR04 + servo)

A 4-motor tank-drive robot pans one ultrasonic sensor on a servo, builds a
15 cm occupancy grid of a room, explores it on its own, and streams the map to
a laptop. `map_receiver.py` saves each map (text, JSON, PNG) and can commit
and push the maps to GitHub.

| File | What it is |
|---|---|
| `house_mapper/house_mapper.ino` | Arduino sketch. One file, every constant at the top. |
| `map_receiver.py` | Reads serial, parses maps and status, saves files, runs git commit and push. |
| `requirements.txt` | Python packages. |
| `maps/` | Where maps are saved and committed. |

Measured build (`arduino-cli compile --fqbn arduino:avr:uno`, AVR core 1.8.8, Servo 1.3.0):
flash 25,376 B (78%), global RAM 998 B (48%), 1,050 B free for the stack.

---

## Segment 1: foundation and manual Serial control

`segments/house_mapper_segment1/house_mapper_segment1.ino` is a separate, standalone sketch
(632 lines) for the first day of the build. Upload it **before** the full mapper.
It has no mapping, exploration, or grid code. It only proves the robot starts safely and
lets you drive it from your laptop to check wiring and tune numbers.

Build: flash 13,032 B (40%), global RAM 318 B (15%), and zero sketch warnings with `--warnings all`.
```bash
arduino-cli compile --fqbn arduino:avr:uno segments/house_mapper_segment1
arduino-cli upload  --fqbn arduino:avr:uno -p /dev/ttyACM0 segments/house_mapper_segment1
```

It uses the same pin map as the full sketch: left ENA/IN1/IN2 = D5/D7/D8, right ENB/IN3/IN4 = D6/D11/D12,
servo D9, TRIG D4, ECHO D2, battery divider A0. Edit the lines tagged `EDIT THESE`.

**Boot sequence:**
1. Motors stopped.
2. Servo centered, then `SERVO centered: confirmed at 0 deg`.
3. 5 sensor warm-up pings.
4. Battery voltage, with a low-battery warning.
5. A brief motor check: left, right, then both at equal PWM. **Lift the wheels.** Set `ENABLE_STARTUP_MOTOR_CHECK 0` to skip it.
6. `HOME SET`.
7. A diagnostic block, then the help list.

**Using it from a laptop:** in the Arduino IDE, open Tools > Serial Monitor. Pick **115200 baud** and the
**Newline** line ending, then type commands and press Enter. Any serial terminal at 115200 8N1 also works.

| Command | Action |
|---|---|
| `F` / `FORWARD [ms]` | Drive forward. Stops if something is closer than `OBSTACLE_STOP_CM` (checked every 60 ms) |
| `B` / `BACK [ms]` | Drive backward |
| `L` / `LEFT [ms]`, `R` / `RIGHT [ms]` | Pivot in place |
| `S` / `STOP` | Stop everything, including calibration |
| `C` / `CENTER` | Servo to 0° (straight ahead) |
| `P <angle>` | Servo to a robot-relative −90…90 (+ = left) |
| `D` / `DISTANCE` | Median-of-3 distance at the current servo angle |
| `STATUS` | PWM, speed, trim, servo angle, battery, pose |
| `SPEED <0-255>` | Drive PWM |
| `CAL_STRAIGHT <ms>` | Distance before, a timed straight run, distance after, and cm/s |
| `CAL_TURN <ms>` | Timed pivot. You measure the angle: deg/s = angle × 1000 / ms |
| `TRIM <-20..20>` | Left/right balance (+ = more left power) |
| `HELP` / `?` | Command list |

Without `[ms]`, a move runs until `S`. It also stops on its own after 3 s with no new command
(`ENABLE_COMMAND_TIMEOUT`). All timed moves use `millis()`. The motor primitives (`stopMotors`,
`setMotorSpeeds`, `driveForward`, `driveReverse`, `pivotLeft`, `pivotRight`) set the pins and return.

---

## 1. Hardware and wiring (edit the pins in section A1 of the sketch)

Parts: an Uno-compatible board, an L298N-style dual H-bridge, 4 DC gear motors
(front and rear on each side wired in parallel), an HC-SR04, a hobby servo with
at least 180° of travel (SG90/MG90S), a 2S Li-ion pack (about 7.4 V), and two resistors
for the voltage divider.

| Function | Uno pin | Connects to | Notes |
|---|---|---|---|
| Left PWM | **D5** | L298N ENA (remove the ENA jumper) | Timer0 PWM |
| Left dir 1 / 2 | **D7 / D8** | IN1 / IN2 | |
| Right PWM | **D6** | L298N ENB (remove the ENB jumper) | Timer0 PWM |
| Right dir 1 / 2 | **D11 / D12** | IN3 / IN4 | D11 is used as a plain digital pin |
| Servo signal | **D9** | servo signal wire | The Servo library uses Timer1, so **no motor PWM on D9/D10** |
| Ultrasonic TRIG | **D4** | HC-SR04 Trig | |
| Ultrasonic ECHO | **D2** | HC-SR04 Echo | Must be D2 or D3 (interrupt). The Uno is 5 V, so no level shifter is needed |
| Battery sense | **A0** | divider midpoint | 20 kΩ from battery+ to A0, 10 kΩ from A0 to GND (15 V max) |
| Status LED | D13 | on-board | Solid = idle, blinking = a mode is running |
| Free | D3, D10, A1–A5 | | |

Power notes:
- Tie every GND together (battery, L298N, Uno, servo, sensor).
- Power the servo from a separate 5 V regulator (BEC), not the Uno's 5 V pin.
  Servo current spikes reset the Uno.
- On USB power alone the motors won't move. The boot DIAG line says
  "no pack - USB only".
- The motor primitives (`applyMotors`, `stopMotors`) only set the pins and return. All timing is done with `millis()`.
- The sketch refuses to compile if a motor PWM pin is 9/10, or if ECHO is not on 2/3.

Servo API: `setServoAngle(angle)` takes robot-relative degrees, and `centerServo()` forces 0°.
Pan convention: 0° = straight ahead, + = left, so −90…+90 covers 180°.
"Servo 0°" at boot means *pointing forward*, which is servo command 90 (`SERVO_CENTER_DEG`).
Set `SERVO_DIR = -1` if a positive angle turns the sensor right.

## 2. Build and upload

Arduino IDE: open `house_mapper/house_mapper.ino`, choose board "Arduino Uno",
and upload. Servo ships with the IDE.

arduino-cli:
```bash
arduino-cli core install arduino:avr
arduino-cli lib install Servo
arduino-cli compile --fqbn arduino:avr:uno house_mapper
arduino-cli upload  --fqbn arduino:avr:uno -p /dev/ttyACM0 house_mapper
```

First-run checklist (wheels off the floor):
1. Open Serial Monitor at **115200** baud with line ending set to "Newline". You should see
   `SERVO centered: confirmed at 0 deg …`, then `HOME SET`, then the `DIAG …` lines, then `READY`.
   Send `P 90`, `P -90`, and `P 0` to check the servo direction and the readings.
2. Check that `free_ram` is about 1000 and that `sensor_front_cm` matches a ruler.
3. Send `START_MODE_SCAN`. The servo pans, then the wheels turn. If a side spins backwards, set
   `LEFT_MOTOR_INVERT` / `RIGHT_MOTOR_INVERT` to 1. If the robot turns the wrong way, swap them.
4. Send `STOP`, put the robot on the floor, and run `CALIBRATE` (see below).

## 3. Serial commands (PC → robot, one per line, case-insensitive)

| Command | Effect |
|---|---|
| `START_MODE_LAWN` / `_1` | Lawn-mower lanes with adaptive lane width |
| `START_MODE_WALL` / `_2` | Wall-follow (right wall by default, `WALL_SIDE`). Stops when the loop closes |
| `START_MODE_FRONTIER` / `_3` | Goes to the cheapest frontier (distance + turn cost). Heads home when none are left |
| `START_MODE_SCAN` / `_4` | Stop, full pan, go toward the most open and least explored bearing, repeat |
| `SET_PROFILE_SPEED` / `SET_PROFILE_QUALITY` | Speed (default): 30° pans, early exit, scan-while-moving. Quality: 10° pans, median-of-5, slower, stop-and-pan each leg |
| `STOP` | Motors off, mode IDLE |
| `DUMP_MAP` | Stream the grid |
| `GO_HOME` | Drive back to (0,0) and face 0° |
| `CALIBRATE` | Measure sensor noise, straight speed, and spin rate |
| `REPORT_STATUS` | One STATUS line now |
| `FORCE_PAN` | Full pan now (interleaves safety looks if moving) |
| `CAL_STRAIGHT <ms>` | Average 3 front distances, drive straight at `CAL_PWM` for `<ms>` (200–5000, default 1500), then print before/after cm and the cm/s estimate. Needs a wall ahead |
| `CAL_TURN <ms>` | Pivot left at `CAL_PWM` for `<ms>` (default 1000). Measure the angle, then `DEG_PER_SEC_TURN = angle × 1000 / ms` |
| `TRIM <-20..20>` | Left/right PWM balance (+ = more left power). Use it if `CAL_STRAIGHT` curves. Copy the value to `MOTOR_TRIM_DEFAULT` |
| `P <angle>` | Idle only: point the sensor at a robot-relative angle (−90…90, 0 = ahead) and print one `PING angle= cm=` reading. `P 0` returns to normal |
| Extras: `CLEAR_MAP`, `RESET_POSE`, `SET_CMPS <cm/s>`, `SET_DPS <deg/s>`, `HELP` | |

Every command is answered with `OK <cmd>` or `ERR UNKNOWN_CMD <cmd>`. If the battery is
critical, mode starts are refused with `ERR BATTERY_CRITICAL`.

## 4. Serial protocol (robot → PC), line-based, 115200 8N1

```
MAP_BEGIN w=40 h=40 cell=15 ox=20 oy=20 rx=21 ry=20 th=12.5 seq=3
ROW 0 ????????..........####....????...
...                         (h rows, row 0 = TOP = max y)
MAP_END seq=3 rows=40 chk=48211
STATUS ms=81234 mode=LAWN profile=speed sub=2 x=112.4 y=-30.1 th=88.0 odo=640 front=95 fage=120 bat=7.38 pwmL=180 pwmR=180 reads=950 ram=1010
EVT MODE_DONE reason=LAWN_COMPLETE
SERVO … / HOME SET / PING angle=… cm=… / TRIM now=… / CAL_STRAIGHT … / CAL_TURN …
DIAG … / CAL … / HELP … / OK … / ERR … / READY
```
- Cell chars: `?` unknown, `.` free, `o` occupied (seen once), `#` occupied (confirmed).
- `ox,oy` is the home cell and `rx,ry` is the robot's cell. Grid x = east (initial forward), y = north (initial left).
- `chk` is the sum of the ASCII codes of every row character, mod 65536.
- Rows go out one per loop, only when the TX buffer has room, so other lines
  (STATUS, EVT) can appear between ROW lines. Parsers must allow this.
- Maps are sent on `DUMP_MAP`, every 30 s while exploring, and whenever a mode finishes.

## 5. Python receiver

```bash
python -m venv .venv && source .venv/bin/activate     # Windows: .venv\Scripts\activate
pip install -r requirements.txt
python map_receiver.py --port /dev/ttyACM0 --no-push                 # save only
python map_receiver.py --port COM5 --send SET_PROFILE_QUALITY --send START_MODE_FRONTIER
python map_receiver.py --replay session.log --no-push                # re-parse a saved log
```
Type commands into the terminal while it runs; they are forwarded to the robot.
Close the Arduino Serial Monitor first, because only one program can hold the port.
Output goes in `maps/`: `map_<YYYYmmdd_HHMMSS>_seq<N>.txt/.json/.png` plus `latest.txt/.json/.png`.
The JSON holds the map metadata, cell counts, checksum status, and the last STATUS line.

### GitHub push (optional)
1. Clone the repo and run the receiver inside the clone, or pass `--repo-dir`.
   The suggested repo is `trividsenthilvenkatesh-IJAS/house-mapping-robot`.
2. Pick one way to sign in:
   - **Token:** create a fine-grained personal access token limited to this repo with
     *Contents: Read and write*, then set it for the session only:
     `export GITHUB_TOKEN=...` (PowerShell: `$env:GITHUB_TOKEN="..."`).
     The script builds the push URL at runtime and never prints it or saves it to `.git/config`.
     Any git error text has the token masked.
   - **Credential helper / SSH:** leave `GITHUB_TOKEN` unset. The script runs `git push origin`.
3. Owner, repo, and branch come from `--owner/--repo/--branch` or the env vars
   `HMR_OWNER/HMR_REPO/HMR_BRANCH`. The defaults are the repo above and `main`.
4. Pushes are rate-limited (`--push-interval`, default 60 s). Commits still happen for every map.
   `--no-push` turns git off completely.
Never put a token in the code or commit a `.env` file (`.gitignore` blocks `.env`).

## 6. Calibration (do this on the floor you will map)

`CALIBRATE` runs three steps:
1. **Noise.** The robot stays still, facing a wall **110–250 cm** away, and takes 10 readings.
   It prints the mean, min, and max. A spread over about 3 cm means a soft or angled wall.
2. **Straight speed.** It drives for 1.5 s at `CAL_PWM`. The change in wall distance
   gives `CM_PER_SEC_AT_CAL_PWM`, which is applied for this session.
3. **Spin rate.** It spins left for 1 s at `CAL_PWM`. **You** measure the angle (tape on the floor, phone protractor).
   `DEG_PER_SEC_TURN = angle × 1000 / CAL_SPIN_MS`, which is just the angle with the default 1000 ms. Send `SET_DPS <value>`.

After calibrating, the pose resets to (0,0,0) and the map is cleared. Copy the
two numbers into section A2 so they survive a reboot. Battery voltage changes the
speed, so recalibrate when the pack is noticeably lower.

## 7. Tuning guide (all in section A of the sketch)

| Symptom | Change |
|---|---|
| Stops too late or bumps things | Raise `stopDistCm` in the profile, raise `SLOW_ZONE_CM`, or lower `cruisePwm` |
| Jerky "pause" while driving | The forward reading went stale. Lower `sweepDeg`, or raise `safetyIntervalMs` *and* lower speed |
| Map smeared or curved | Recalibrate, keep runs short, use `SET_PROFILE_QUALITY` |
| Phantom obstacles | Raise `FILTER_DEFAULT_N` (odd number), lower `MAP_MAX_RANGE_CM` |
| Open doorways read as walls | Lower `noEchoFreeCm` (0 = never assume free on no echo) |
| Lanes too far apart or too close | `LANE_MIN_CM`, `LANE_MAX_CM`, `LANE_WIDTH_FRACTION` |
| Wall-follow wobbles | Lower `WALL_KP` or `WALL_MAX_CORR_PWM` |
| Servo misses the ends of the pan | Tune `SERVO_MIN_US` / `SERVO_MAX_US`, raise `SERVO_MS_PER_DEG` |
| Motors only hum at low PWM | Raise `MOTOR_DEADBAND_PWM` and keep profile PWMs above it |
| Bigger house | `GRID_W/H` 48×48 = 576 B still fits. 64×64 does **not**. Or use `CELL_CM` 20 |

Memory: the grid uses 2 bits per cell, so 40×40 = 400 bytes. One byte per cell
would need 1600 B, 78% of the Uno's RAM. All strings are in flash (`F()`, `PSTR()`).
Keep at least about 400 B free; the boot `DIAG free_ram` and the `ram=` status field show it.

## 8. Honest limitations

- **No encoders, IMU, or compass.** Pose is dead reckoning from time × calibrated speed.
  Slip, carpet, battery sag, and skid-steer scrub cause drift. Expect 10–30% distance
  error and heading drift after a few metres, so the map bends. There is no loop
  closure or SLAM. Treat the output as a sketch of the room.
- The HC-SR04 beam is about 15–30° wide. Only the centre ray is mapped, so walls look
  thicker and narrow gaps can look closed. Soft furniture, glass, and steep angles may not echo at all.
  Thin chair and table legs are often missed, so watch the robot.
- With one sensor on a servo, "forward safety" means the scheduler returns the
  servo to the front before the guaranteed interval runs out. If the reading is late anyway, the motors
  pause until a fresh one arrives. There is no sensing directly to the sides or behind
  during a forward look, and no rear sensor when reversing (it never reverses on its own).
- The map is limited to the grid (6 m × 6 m by default). The edge is treated as a wall.
- A STATUS line is longer than the 64-byte TX buffer, so it can block for about 10 ms once a second.
  Map rows never block.
