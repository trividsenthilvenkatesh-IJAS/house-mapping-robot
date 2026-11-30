/*
 * ============================================================================
 *  house_mapper_segment1.ino  -  SEGMENT 1: FOUNDATION + MANUAL SERIAL CONTROL
 * ============================================================================
 *
 *  GOAL OF THIS SEGMENT
 *  --------------------
 *  Before any mapping can happen, the robot must (a) start up SAFELY and
 *  (b) be fully drivable from your laptop so you can check wiring and tune
 *  numbers. This sketch does exactly that and nothing more:
 *    - one config block at the top (pins, speeds, thresholds, battery ...)
 *    - motor primitives that set the hardware and return immediately
 *    - servo control in robot-relative degrees (0 = straight ahead)
 *    - an HC-SR04 distance read with timeout + range rejection
 *    - a careful setup() with a multi-line diagnostic report
 *    - a Serial command interface (drive, look, measure, calibrate)
 *  No mapping, exploration or occupancy grid lives here - those come in
 *  later segments (see the full house_mapper.ino).
 *
 *  HOW TO USE
 *  ----------
 *  1. Edit the pins marked "EDIT THESE" if your wiring differs.
 *  2. Upload to an Arduino Uno (board: "Arduino Uno").
 *  3. Tools > Serial Monitor, set 115200 baud and "Newline" line ending.
 *  4. Type HELP (or ?) and press Enter.
 *
 *  SAFETY
 *  ------
 *  - Lift the wheels off the table for the first upload (startup motor test).
 *  - Driving forward auto-stops near obstacles (OBSTACLE_STOP_CM).
 *  - Untimed moves auto-stop after COMMAND_TIMEOUT_MS without a new command.
 *  - S (or STOP) always stops everything.
 * ============================================================================
 */

#include <Servo.h>

// ============================================================================
// 1. PINS  (default pin map - same as the full house_mapper.ino)
// ============================================================================
// L298N-style dual H-bridge. Each SIDE (front + rear motor in parallel) has
// one PWM "enable" pin and two direction pins.
// Motor PWM must be on 3, 5, 6 or 11 - NEVER 9 or 10, because the Servo
// library uses Timer1 and that disables analogWrite() on pins 9 and 10.
#define PIN_LEFT_PWM     5    // L298N ENA (remove the ENA jumper)   EDIT THESE
#define PIN_LEFT_IN1     7    // L298N IN1                           EDIT THESE
#define PIN_LEFT_IN2     8    // L298N IN2                           EDIT THESE
#define PIN_RIGHT_PWM    6    // L298N ENB (remove the ENB jumper)   EDIT THESE
#define PIN_RIGHT_IN1    11   // L298N IN3                           EDIT THESE
#define PIN_RIGHT_IN2    12   // L298N IN4                           EDIT THESE
#define PIN_SERVO        9    // pan servo signal                    EDIT THESE
#define PIN_US_TRIG      4    // HC-SR04 Trig                        EDIT THESE
#define PIN_US_ECHO      2    // HC-SR04 Echo                        EDIT THESE
#define PIN_BATTERY      A0   // voltage-divider midpoint            EDIT THESE

#if (PIN_LEFT_PWM == 9) || (PIN_LEFT_PWM == 10) || (PIN_RIGHT_PWM == 9) || (PIN_RIGHT_PWM == 10)
#error "Motor PWM cannot be on pins 9 or 10 (Servo library disables PWM there)."
#endif

// ============================================================================
// 2. MOTORS + SPEEDS
// ============================================================================
#define LEFT_MOTOR_INVERT   0     // 1 if the left side runs backwards     EDIT THESE
#define RIGHT_MOTOR_INVERT  0     // 1 if the right side runs backwards    EDIT THESE
const int8_t  MOTOR_TRIM_DEFAULT = 0;   // +N = more LEFT power, less RIGHT  EDIT THESE
const int8_t  MOTOR_TRIM_LIMIT   = 20;  // TRIM accepts -20..+20
const int16_t MOTOR_MAX_PWM      = 255;
const int16_t DRIVE_SPEED_PWM    = 180; // default straight speed (SPEED cmd) EDIT THESE
const int16_t TURN_SPEED_PWM     = 170; // pivot speed                        EDIT THESE
const int16_t MOTOR_MIN_USEFUL_PWM = 70;// below this most motors only hum
const int16_t CAL_PWM            = 180; // PWM used by CAL_STRAIGHT/CAL_TURN

// ============================================================================
// 3. ULTRASONIC SENSOR + THRESHOLDS
// ============================================================================
const unsigned long ECHO_TIMEOUT_US = 25000; // max wait for echo (~4.3 m)
const uint8_t  US_PER_CM          = 58;      // round-trip microseconds per cm
const int16_t  RANGE_MIN_CM       = 3;       // closer = unreliable
const int16_t  RANGE_MAX_CM       = 400;     // farther = unreliable
const int16_t  DIST_INVALID       = -1;      // "no valid reading"
const uint8_t  FILTER_LENGTH      = 3;       // median-of-3 for D and calibration
const uint8_t  WARMUP_READINGS    = 5;       // discarded-style boot readings
const int16_t  OBSTACLE_STOP_CM   = 20;      // stop forward motion inside this EDIT THESE

// ============================================================================
// 4. SERVO (robot-relative angles)
// ============================================================================
// ANGLE CONVENTION: every angle in this sketch is ROBOT-RELATIVE degrees:
//     0 = straight ahead,  +90 = full LEFT,  -90 = full RIGHT.
// A hobby servo takes 0..180 with its middle at 90, so we convert with
//     servo_command = SERVO_CENTER_DEG + SERVO_DIR * angle + SERVO_TRIM_DEG
// centerServo() "forces 0 deg", which is servo command 90.
const int8_t   SERVO_CENTER_DEG  = 90;   // servo command that looks ahead    EDIT THESE
const int8_t   SERVO_DIR         = 1;    // -1 if + angles look RIGHT         EDIT THESE
const int8_t   SERVO_TRIM_DEG    = 0;    // small correction for 0 = ahead    EDIT THESE
const uint16_t SERVO_MIN_US      = 544;  // pulse limits for a full 180 deg
const uint16_t SERVO_MAX_US      = 2400;
const int8_t   SERVO_MIN_ANGLE   = -90;
const int8_t   SERVO_MAX_ANGLE   = 90;
const uint8_t  SERVO_MS_PER_DEG  = 2;    // travel-time estimate (SG90 ~1.7)
const uint8_t  SERVO_SETTLE_MS   = 30;   // extra wait after travel

// ============================================================================
// 5. TIMING INTERVALS
// ============================================================================
const uint16_t OBSTACLE_CHECK_MS     = 60;    // forward check while driving fwd
#define ENABLE_COMMAND_TIMEOUT 1              // 1 = untimed moves auto-stop   EDIT THESE
const uint16_t COMMAND_TIMEOUT_MS    = 3000;  // ...after this long w/o command
const uint16_t CAL_SETTLE_MS         = 400;   // wait after a CAL move stops
const uint16_t CAL_MIN_MS            = 200;   // CAL_STRAIGHT/CAL_TURN limits
const uint16_t CAL_MAX_MS            = 5000;
const uint16_t BATTERY_CHECK_MS      = 5000;  // periodic low-battery warning
#define ENABLE_STARTUP_MOTOR_CHECK 1          // 0 = skip the boot motor test  EDIT THESE
const uint16_t STARTUP_CHECK_WARN_MS = 3000;  // "lift wheels" countdown
const uint16_t STARTUP_CHECK_RUN_MS  = 400;   // each step of the motor test

// ============================================================================
// 6. MAPPING CONSTANTS  (used in later segments - not used here yet)
// ============================================================================
const uint8_t  CELL_CM             = 15;   // occupancy-grid cell size  (used in later segments)
const uint8_t  GRID_W              = 40;   // grid width in cells       (used in later segments)
const uint8_t  GRID_H              = 40;   // grid height in cells      (used in later segments)
const uint16_t SCAN_STEP_INTERVAL_MS = 120;// pan step timing           (used in later segments)

// ============================================================================
// 7. BATTERY
// ============================================================================
// Divider: battery+ -> R_TOP -> A0 -> R_BOTTOM -> GND. 20k/10k = up to 15 V.
const float ADC_REF_V          = 5.0;
const float DIVIDER_R_TOP      = 20000.0;  //                              EDIT THESE
const float DIVIDER_R_BOTTOM   = 10000.0;  //                              EDIT THESE
const float BATTERY_LOW_V      = 6.8;      // 2S Li-ion warning level      EDIT THESE
const float BATTERY_ABSENT_V   = 1.0;      // below this = USB power only

// ============================================================================
// 8. SERIAL
// ============================================================================
const uint32_t SERIAL_BAUD = 115200;
const uint8_t  CMD_BUF_LEN = 24;

// ============================================================================
// GLOBAL STATE
// ============================================================================
Servo panServo;

// What the motors are doing right now (set by the move commands).
enum MoveKind : uint8_t { MOVE_NONE, MOVE_FORWARD, MOVE_REVERSE, MOVE_PIVOT_LEFT, MOVE_PIVOT_RIGHT };
MoveKind      currentMove   = MOVE_NONE;
unsigned long moveEndMs     = 0;      // 0 = untimed (runs until STOP/timeout)
unsigned long lastCommandMs = 0;      // for the command-timeout auto-stop
unsigned long lastObstacleCheckMs = 0;
unsigned long lastBatteryCheckMs  = 0;

int16_t driveSpeed = DRIVE_SPEED_PWM; // changed by SPEED <0-255>
int8_t  motorTrim  = MOTOR_TRIM_DEFAULT;
int16_t outLeft = 0, outRight = 0;    // last PWM written (for STATUS)

int8_t        servoAngle   = 0;       // last commanded robot-relative angle
unsigned long servoReadyMs = 0;       // servo assumed settled after this

struct Pose { float x, y, th; } pose; // home = (0, 0, 0 deg); moved in later segments

// Simple calibration state machine (CAL_STRAIGHT / CAL_TURN).
enum CalState : uint8_t { CAL_IDLE, CAL_STRAIGHT_RUN, CAL_STRAIGHT_SETTLE, CAL_TURN_RUN };
CalState      calState    = CAL_IDLE;
unsigned long calStartMs  = 0, calRanMs = 0;
int16_t       calBeforeCm = DIST_INVALID;

char    cmdBuf[CMD_BUF_LEN];
uint8_t cmdLen = 0;

// ============================================================================
// MOTOR PRIMITIVES  -  each one sets the hardware and RETURNS (never waits)
// ============================================================================

// Drive one side of the H-bridge with a signed PWM (-255..255).
void writeMotorSide(uint8_t pwmPin, uint8_t in1, uint8_t in2, int16_t pwm, bool invert) {
  if (invert) pwm = -pwm;
  pwm = constrain(pwm, -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
  digitalWrite(in1, pwm > 0 ? HIGH : LOW);
  digitalWrite(in2, pwm < 0 ? HIGH : LOW);
  analogWrite(pwmPin, abs(pwm));
}

// Add the TRIM balance to a PWM magnitude (works forward and backward).
int16_t applyTrim(int16_t pwm, int8_t delta) {
  if (pwm == 0) return 0;
  return (pwm > 0) ? pwm + delta : pwm - delta;
}

// Set both sides. Positive = forward, negative = backward.
void setMotorSpeeds(int16_t leftPWM, int16_t rightPWM) {
  outLeft  = constrain(applyTrim(leftPWM,  motorTrim), -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
  outRight = constrain(applyTrim(rightPWM, -motorTrim), -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
  writeMotorSide(PIN_LEFT_PWM,  PIN_LEFT_IN1,  PIN_LEFT_IN2,  outLeft,  LEFT_MOTOR_INVERT);
  writeMotorSide(PIN_RIGHT_PWM, PIN_RIGHT_IN1, PIN_RIGHT_IN2, outRight, RIGHT_MOTOR_INVERT);
}

void stopMotors()             { setMotorSpeeds(0, 0); }
void driveForward(int16_t pwm){ setMotorSpeeds(pwm, pwm); }
void driveReverse(int16_t pwm){ setMotorSpeeds(-pwm, -pwm); }
void pivotLeft(int16_t pwm)   { setMotorSpeeds(-pwm, pwm); }   // spin CCW in place
void pivotRight(int16_t pwm)  { setMotorSpeeds(pwm, -pwm); }   // spin CW in place

// Pins to outputs with everything OFF - the very first thing setup() does.
void initMotorPins() {
  pinMode(PIN_LEFT_PWM, OUTPUT);  pinMode(PIN_LEFT_IN1, OUTPUT);  pinMode(PIN_LEFT_IN2, OUTPUT);
  pinMode(PIN_RIGHT_PWM, OUTPUT); pinMode(PIN_RIGHT_IN1, OUTPUT); pinMode(PIN_RIGHT_IN2, OUTPUT);
  stopMotors();
}

// ============================================================================
// SERVO  -  robot-relative angles (-90..90, 0 = straight ahead)
// ============================================================================

// Point the sensor. Returns at once; servoReadyMs says when it has arrived.
void setServoAngle(int8_t angle) {
  angle = constrain(angle, SERVO_MIN_ANGLE, SERVO_MAX_ANGLE);
  uint16_t travel = (uint16_t)abs(angle - servoAngle) * SERVO_MS_PER_DEG + SERVO_SETTLE_MS;
  servoReadyMs = millis() + travel;
  servoAngle = angle;
  panServo.write(constrain(SERVO_CENTER_DEG + SERVO_DIR * angle + SERVO_TRIM_DEG, 0, 180));
}

// Force the sensor to 0 deg (straight ahead = servo command 90).
void centerServo() { setServoAngle(0); }

// Has the servo had time to reach its last commanded angle?
bool servoSettled() { return (long)(millis() - servoReadyMs) >= 0; }

// ============================================================================
// ULTRASONIC  -  one bounded read (max ECHO_TIMEOUT_US = 25 ms) + median-of-3
// ============================================================================

// Fire one ping and return the distance in cm, or DIST_INVALID on timeout or
// when the result is outside RANGE_MIN_CM..RANGE_MAX_CM.
int16_t readUltrasonicCm() {
  digitalWrite(PIN_US_TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(PIN_US_TRIG, HIGH); delayMicroseconds(10);       // 10 us trigger
  digitalWrite(PIN_US_TRIG, LOW);
  unsigned long us = pulseIn(PIN_US_ECHO, HIGH, ECHO_TIMEOUT_US);  // 0 = timeout
  if (us == 0) return DIST_INVALID;
  long cm = (long)(us / US_PER_CM);
  if (cm < RANGE_MIN_CM || cm > RANGE_MAX_CM) return DIST_INVALID;
  return (int16_t)cm;
}

// Median of three values; DIST_INVALID entries are ignored.
int16_t medianOf3(int16_t a, int16_t b, int16_t c) {
  int16_t v[3]; uint8_t n = 0;
  if (a != DIST_INVALID) v[n++] = a;
  if (b != DIST_INVALID) v[n++] = b;
  if (c != DIST_INVALID) v[n++] = c;
  if (n == 0) return DIST_INVALID;
  if (n == 1) return v[0];
  if (n == 2) return (v[0] + v[1]) / 2;
  if (v[0] > v[1]) { int16_t t = v[0]; v[0] = v[1]; v[1] = t; }
  if (v[1] > v[2]) { int16_t t = v[1]; v[1] = v[2]; v[2] = t; }
  if (v[0] > v[1]) { int16_t t = v[0]; v[0] = v[1]; v[1] = t; }
  return v[1];
}

// FILTER_LENGTH (3) quick pings -> one cleaner distance (~75 ms worst case).
int16_t readFilteredCm() {
  int16_t a = readUltrasonicCm(); delay(2);   // tiny gap lets echoes die down
  int16_t b = readUltrasonicCm(); delay(2);
  int16_t c = readUltrasonicCm();
  return medianOf3(a, b, c);
}

void printDistance(int16_t cm) {
  if (cm == DIST_INVALID) Serial.print(F("invalid (no echo / out of range)"));
  else { Serial.print(cm); Serial.print(F(" cm")); }
}

// ============================================================================
// BATTERY
// ============================================================================
float readBatteryVolts() {
  float adcV = analogRead(PIN_BATTERY) * (ADC_REF_V / 1023.0);
  return adcV * (DIVIDER_R_TOP + DIVIDER_R_BOTTOM) / DIVIDER_R_BOTTOM;
}

// Print the voltage plus a plain-English verdict.
void printBattery(float v) {
  Serial.print(v, 2); Serial.print(F(" V"));
  if (v < BATTERY_ABSENT_V)   Serial.print(F("  (no pack: USB power only - motors will not move)"));
  else if (v < BATTERY_LOW_V) Serial.print(F("  WARNING: LOW BATTERY - charge before driving"));
  else                        Serial.print(F("  ok"));
}

// ============================================================================
// MOVES  -  start a motion (optionally timed) and return; loop() ends it
// ============================================================================
void startMove(MoveKind kind, unsigned long durationMs) {
  currentMove = kind;
  moveEndMs = (durationMs > 0) ? millis() + durationMs : 0;
  if (kind == MOVE_FORWARD && servoAngle != 0) centerServo();   // look where we go
  switch (kind) {
    case MOVE_FORWARD:     driveForward(driveSpeed);  break;
    case MOVE_REVERSE:     driveReverse(driveSpeed);  break;
    case MOVE_PIVOT_LEFT:  pivotLeft(TURN_SPEED_PWM); break;
    case MOVE_PIVOT_RIGHT: pivotRight(TURN_SPEED_PWM);break;
    default:               stopMotors();              break;
  }
}

void stopMove() {
  currentMove = MOVE_NONE;
  moveEndMs = 0;
  stopMotors();
}

// Ends timed moves (millis-based, never blocks).
void serviceTimedMove() {
  if (currentMove != MOVE_NONE && moveEndMs != 0 && (long)(millis() - moveEndMs) >= 0) {
    stopMove();
    if (calState == CAL_IDLE) Serial.println(F("EVT move_done"));
  }
}

// While driving forward, check the distance ahead every OBSTACLE_CHECK_MS.
void serviceObstacleGuard() {
  if (currentMove != MOVE_FORWARD || !servoSettled()) return;
  if (millis() - lastObstacleCheckMs < OBSTACLE_CHECK_MS) return;
  lastObstacleCheckMs = millis();
  int16_t cm = readUltrasonicCm();
  if (cm != DIST_INVALID && cm < OBSTACLE_STOP_CM) {
    stopMove();
    Serial.print(F("EVT obstacle_stop at ")); Serial.print(cm); Serial.println(F(" cm"));
  }
}

// Untimed moves stop on their own if the laptop goes quiet.
void serviceCommandTimeout() {
#if ENABLE_COMMAND_TIMEOUT
  if (currentMove != MOVE_NONE && moveEndMs == 0 && millis() - lastCommandMs > COMMAND_TIMEOUT_MS) {
    stopMove();
    Serial.println(F("EVT command_timeout_stop (send a command at least every 3 s, or use F <ms>)"));
  }
#endif
}

void serviceBatteryWarning() {
  if (millis() - lastBatteryCheckMs < BATTERY_CHECK_MS) return;
  lastBatteryCheckMs = millis();
  float v = readBatteryVolts();
  if (v >= BATTERY_ABSENT_V && v < BATTERY_LOW_V) { Serial.print(F("WARN battery ")); printBattery(v); Serial.println(); }
}

// ============================================================================
// CALIBRATION  -  CAL_STRAIGHT <ms> and CAL_TURN <ms>
// ============================================================================
// CAL_STRAIGHT: face a wall 1-2.5 m away. Measures distance, drives straight
// at CAL_PWM for <ms>, waits to settle, measures again, prints cm/s.
// CAL_TURN: pivots left at CAL_PWM for <ms>; you measure the angle turned.
uint16_t clampCalMs(long ms, uint16_t def) {
  if (ms <= 0) return def;
  return (uint16_t)constrain(ms, (long)CAL_MIN_MS, (long)CAL_MAX_MS);
}

void startCalStraight(uint16_t ms) {
  centerServo();
  while (!servoSettled()) { }                 // bounded (<= ~210 ms), command-time only
  calBeforeCm = readFilteredCm();
  Serial.print(F("CAL_STRAIGHT before: ")); printDistance(calBeforeCm); Serial.println();
  int16_t saved = driveSpeed; driveSpeed = CAL_PWM;
  startMove(MOVE_FORWARD, ms);
  driveSpeed = saved;
  calStartMs = millis();
  calState = CAL_STRAIGHT_RUN;
}

void startCalTurn(uint16_t ms) {
  currentMove = MOVE_PIVOT_LEFT;
  moveEndMs = millis() + ms;
  pivotLeft(CAL_PWM);
  calRanMs = ms;
  calState = CAL_TURN_RUN;
}

void serviceCalibration() {
  switch (calState) {
    case CAL_STRAIGHT_RUN:
      if (currentMove != MOVE_NONE) return;                 // still driving
      calRanMs = millis() - calStartMs;                     // may be short if obstacle
      calStartMs = millis();
      calState = CAL_STRAIGHT_SETTLE;
      return;
    case CAL_STRAIGHT_SETTLE: {
      if (millis() - calStartMs < CAL_SETTLE_MS) return;
      int16_t after = readFilteredCm();
      Serial.print(F("CAL_STRAIGHT after: ")); printDistance(after); Serial.println();
      if (calBeforeCm != DIST_INVALID && after != DIST_INVALID) {
        float cmps = (calBeforeCm - after) * 1000.0 / calRanMs;
        Serial.print(F("CAL_STRAIGHT moved ")); Serial.print(calBeforeCm - after);
        Serial.print(F(" cm in ")); Serial.print(calRanMs);
        Serial.print(F(" ms at PWM ")); Serial.print(CAL_PWM);
        Serial.print(F(" -> ")); Serial.print(cmps, 1); Serial.println(F(" cm/s"));
        Serial.println(F("CAL_STRAIGHT tip: curved? adjust TRIM and repeat"));
      } else {
        Serial.println(F("CAL_STRAIGHT could not measure: need a flat wall 1-2.5 m ahead"));
      }
      calState = CAL_IDLE;
      return;
    }
    case CAL_TURN_RUN:
      if (currentMove != MOVE_NONE) return;
      Serial.print(F("CAL_TURN pivoted ")); Serial.print(calRanMs);
      Serial.print(F(" ms at PWM ")); Serial.println(CAL_PWM);
      Serial.println(F("CAL_TURN measure the angle; deg_per_sec = angle * 1000 / ms"));
      calState = CAL_IDLE;
      return;
    default: return;
  }
}

// ============================================================================
// SERIAL COMMANDS
// ============================================================================
void printHelp() {
  Serial.println(F("---------------- COMMANDS (end each with Enter) ----------------"));
  Serial.println(F(" F / FORWARD [ms]   drive forward (stops at obstacles)"));
  Serial.println(F(" B / BACK [ms]      drive backward"));
  Serial.println(F(" L / LEFT [ms]      pivot left in place"));
  Serial.println(F(" R / RIGHT [ms]     pivot right in place"));
  Serial.println(F(" S / STOP           stop everything"));
  Serial.println(F(" C / CENTER         servo to 0 deg (straight ahead)"));
  Serial.println(F(" P <angle>          servo to -90..90 (+ = left)"));
  Serial.println(F(" D / DISTANCE       median-of-3 distance at current servo angle"));
  Serial.println(F(" STATUS             speeds, trim, servo, battery, pose"));
  Serial.println(F(" SPEED <0-255>      set drive PWM"));
  Serial.println(F(" CAL_STRAIGHT <ms>  timed straight run, prints cm/s"));
  Serial.println(F(" CAL_TURN <ms>      timed pivot, you measure the angle"));
  Serial.println(F(" TRIM <-20..20>     balance left/right (+ = more left power)"));
  Serial.println(F(" HELP / ?           this list"));
  Serial.println(F(" No [ms] = run until S, auto-stop after 3 s without a command."));
}

void printStatus() {
  Serial.println(F("---------------- STATUS ----------------"));
  Serial.print(F(" move=")); Serial.print(currentMove);
  Serial.print(F(" (0 none,1 fwd,2 rev,3 left,4 right)  pwmL=")); Serial.print(outLeft);
  Serial.print(F(" pwmR=")); Serial.println(outRight);
  Serial.print(F(" speed=")); Serial.print(driveSpeed);
  Serial.print(F(" turn=")); Serial.print(TURN_SPEED_PWM);
  Serial.print(F(" trim=")); Serial.println(motorTrim);
  Serial.print(F(" servo_angle=")); Serial.print(servoAngle); Serial.println(F(" deg"));
  Serial.print(F(" battery=")); printBattery(readBatteryVolts()); Serial.println();
  Serial.print(F(" pose x=")); Serial.print(pose.x, 1); Serial.print(F(" y="));
  Serial.print(pose.y, 1); Serial.print(F(" th=")); Serial.print(pose.th, 1);
  Serial.println(F(" (dead reckoning arrives in a later segment)"));
}

// Does `cmd` equal the short or long name? (both stored in flash)
bool isCmd(const char *cmd, const char *shortName, const char *longName) {
  return strcmp_P(cmd, shortName) == 0 || strcmp_P(cmd, longName) == 0;
}

// Execute one upper-cased line: "<WORD> [number]".
void handleCommand(char *line) {
  char *arg = strchr(line, ' ');                 // split word and argument
  long num = 0; bool hasNum = false;
  if (arg) { *arg = '\0'; arg++; num = atol(arg); hasNum = true; }
  unsigned long ms = (hasNum && num > 0) ? (unsigned long)num : 0;
  lastCommandMs = millis();
  if (calState != CAL_IDLE && !isCmd(line, PSTR("S"), PSTR("STOP"))) {
    Serial.println(F("ERR busy calibrating (send S to abort)")); return;
  }

  if      (isCmd(line, PSTR("F"), PSTR("FORWARD"))) startMove(MOVE_FORWARD, ms);
  else if (isCmd(line, PSTR("B"), PSTR("BACK")))    startMove(MOVE_REVERSE, ms);
  else if (isCmd(line, PSTR("L"), PSTR("LEFT")))    startMove(MOVE_PIVOT_LEFT, ms);
  else if (isCmd(line, PSTR("R"), PSTR("RIGHT")))   startMove(MOVE_PIVOT_RIGHT, ms);
  else if (isCmd(line, PSTR("S"), PSTR("STOP")))    { stopMove(); calState = CAL_IDLE; }
  else if (isCmd(line, PSTR("C"), PSTR("CENTER")))  centerServo();
  else if (isCmd(line, PSTR("P"), PSTR("POINT"))) {
    if (!hasNum) { Serial.println(F("ERR usage: P <angle -90..90>")); return; }
    setServoAngle((int8_t)constrain(num, SERVO_MIN_ANGLE, SERVO_MAX_ANGLE));
  }
  else if (isCmd(line, PSTR("D"), PSTR("DISTANCE"))) {
    while (!servoSettled()) { }                  // bounded by servo travel (<= ~390 ms)
    Serial.print(F("DIST angle=")); Serial.print(servoAngle); Serial.print(F(" deg: "));
    printDistance(readFilteredCm()); Serial.println();
  }
  else if (isCmd(line, PSTR("STATUS"), PSTR("ST")))  printStatus();
  else if (isCmd(line, PSTR("?"), PSTR("HELP")))     printHelp();
  else if (isCmd(line, PSTR("SPEED"), PSTR("SP"))) {
    if (!hasNum) { Serial.println(F("ERR usage: SPEED <0-255>")); return; }
    driveSpeed = constrain(num, 0, MOTOR_MAX_PWM);
    if (driveSpeed > 0 && driveSpeed < MOTOR_MIN_USEFUL_PWM) Serial.println(F("WARN speed below ~70 may only hum"));
  }
  else if (isCmd(line, PSTR("CAL_STRAIGHT"), PSTR("CS"))) startCalStraight(clampCalMs(num, 1500));
  else if (isCmd(line, PSTR("CAL_TURN"), PSTR("CT")))     startCalTurn(clampCalMs(num, 1000));
  else if (isCmd(line, PSTR("TRIM"), PSTR("TR"))) {
    if (!hasNum) { Serial.println(F("ERR usage: TRIM <-20..20>")); return; }
    motorTrim = (int8_t)constrain(num, -MOTOR_TRIM_LIMIT, MOTOR_TRIM_LIMIT);
    Serial.println(F("TRIM set - copy to MOTOR_TRIM_DEFAULT to keep it after reset"));
  }
  else { Serial.print(F("ERR unknown command: ")); Serial.print(line); Serial.println(F("  (type ? for help)")); return; }
  Serial.print(F("OK ")); Serial.println(line);
}

// Non-blocking line reader: takes whatever bytes are waiting, acts on Enter.
void serviceSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      cmdBuf[cmdLen] = '\0';
      if (cmdLen > 0) handleCommand(cmdBuf);
      cmdLen = 0;
    } else if (cmdLen < CMD_BUF_LEN - 1) {
      cmdBuf[cmdLen++] = toupper(ch);
    }
  }
}

// ============================================================================
// SETUP STEPS  (each prints what it did)
// ============================================================================
void stepCenterServo() {
  panServo.attach(PIN_SERVO, SERVO_MIN_US, SERVO_MAX_US);
  servoAngle = SERVO_MAX_ANGLE;               // unknown start: assume worst-case travel
  centerServo();
  while (!servoSettled()) { }                 // boot-only wait, ~210 ms
  // A hobby servo has no position feedback: "confirmed" means commanded to
  // 0 deg AND the full worst-case travel + settle time has passed.
  Serial.print(F("SERVO centered: confirmed at 0 deg (straight ahead, servo_cmd="));
  Serial.print(SERVO_CENTER_DEG + SERVO_TRIM_DEG); Serial.println(F(")"));
}

int16_t stepWarmUpSensor() {
  int16_t last = DIST_INVALID; uint8_t valid = 0;
  for (uint8_t i = 0; i < WARMUP_READINGS; i++) {
    last = readUltrasonicCm();
    if (last != DIST_INVALID) valid++;
    delay(30);                                // boot-only gap between pings
  }
  Serial.print(F("SENSOR warm-up: ")); Serial.print(valid); Serial.print('/');
  Serial.print(WARMUP_READINGS); Serial.print(F(" valid, last = ")); printDistance(last); Serial.println();
  if (valid == 0) Serial.println(F("SENSOR WARNING: no echoes - check TRIG/ECHO wiring and 5V/GND"));
  return last;
}

float stepBatteryCheck() {
  float v = readBatteryVolts();
  Serial.print(F("BATTERY ")); printBattery(v); Serial.println();
  return v;
}

// Brief equal-PWM check: left only, right only, then both at the same PWM.
// Watch that each side spins FORWARD and both look about equally fast.
void stepMotorCheck() {
#if ENABLE_STARTUP_MOTOR_CHECK
  Serial.println(F("MOTOR CHECK: LIFT THE WHEELS OFF THE GROUND! starting in 3 s"));
  Serial.println(F("MOTOR CHECK: (set ENABLE_STARTUP_MOTOR_CHECK to 0 to skip)"));
  delay(STARTUP_CHECK_WARN_MS);
  Serial.println(F("MOTOR CHECK: left side forward"));  setMotorSpeeds(DRIVE_SPEED_PWM, 0);
  delay(STARTUP_CHECK_RUN_MS); stopMotors(); delay(150);
  Serial.println(F("MOTOR CHECK: right side forward")); setMotorSpeeds(0, DRIVE_SPEED_PWM);
  delay(STARTUP_CHECK_RUN_MS); stopMotors(); delay(150);
  Serial.println(F("MOTOR CHECK: both sides, equal PWM")); driveForward(DRIVE_SPEED_PWM);
  delay(STARTUP_CHECK_RUN_MS); stopMotors();
  Serial.println(F("MOTOR CHECK: done. Wrong direction? set *_MOTOR_INVERT. Uneven? use TRIM."));
#else
  Serial.println(F("MOTOR CHECK: skipped (ENABLE_STARTUP_MOTOR_CHECK = 0)"));
#endif
}

void stepSetHome() {
  pose.x = 0; pose.y = 0; pose.th = 0;
  Serial.println(F("HOME SET"));
}

void printDiagnostics(int16_t firstCm, float batteryV) {
  Serial.println(F("================ DIAGNOSTICS ================"));
  Serial.println(F(" sketch    : house_mapper_segment1 (foundation + manual control)"));
  Serial.print(F(" serial    : ")); Serial.print(SERIAL_BAUD); Serial.println(F(" baud, Newline line ending"));
  Serial.print(F(" left  pins: PWM=")); Serial.print(PIN_LEFT_PWM);
  Serial.print(F(" IN1=")); Serial.print(PIN_LEFT_IN1); Serial.print(F(" IN2=")); Serial.print(PIN_LEFT_IN2);
  Serial.print(F(" invert=")); Serial.println(LEFT_MOTOR_INVERT);
  Serial.print(F(" right pins: PWM=")); Serial.print(PIN_RIGHT_PWM);
  Serial.print(F(" IN3=")); Serial.print(PIN_RIGHT_IN1); Serial.print(F(" IN4=")); Serial.print(PIN_RIGHT_IN2);
  Serial.print(F(" invert=")); Serial.println(RIGHT_MOTOR_INVERT);
  Serial.print(F(" servo pin : ")); Serial.print(PIN_SERVO);
  Serial.print(F("  center_cmd=")); Serial.print(SERVO_CENTER_DEG);
  Serial.print(F(" dir=")); Serial.print(SERVO_DIR); Serial.print(F(" trim=")); Serial.println(SERVO_TRIM_DEG);
  Serial.print(F(" ultrasonic: TRIG=")); Serial.print(PIN_US_TRIG); Serial.print(F(" ECHO="));
  Serial.print(PIN_US_ECHO); Serial.print(F("  ahead = ")); printDistance(firstCm); Serial.println();
  Serial.print(F(" battery   : ")); printBattery(batteryV); Serial.println();
  Serial.print(F(" speeds    : drive=")); Serial.print(driveSpeed); Serial.print(F(" turn="));
  Serial.print(TURN_SPEED_PWM); Serial.print(F(" trim=")); Serial.println(motorTrim);
  Serial.print(F(" safety    : obstacle stop < ")); Serial.print(OBSTACLE_STOP_CM);
  Serial.print(F(" cm, command timeout ")); Serial.println(ENABLE_COMMAND_TIMEOUT ? F("ON") : F("OFF"));
  Serial.println(F(" pose      : (0, 0, 0 deg) = home"));
  Serial.println(F("============================================="));
}

// ============================================================================
// setup() and loop()
// ============================================================================
void setup() {
  initMotorPins();                            // 1. motors OFF before anything else
  Serial.begin(SERIAL_BAUD);
  pinMode(PIN_US_TRIG, OUTPUT); digitalWrite(PIN_US_TRIG, LOW);
  pinMode(PIN_US_ECHO, INPUT);
  Serial.println();
  Serial.println(F("house_mapper_segment1 booting..."));
  Serial.println(F("MOTORS stopped"));

  stepCenterServo();                          // 2. servo centered + confirmed at 0 deg
  int16_t firstCm = stepWarmUpSensor();       // 3. sensor warm-up readings
  float batteryV = stepBatteryCheck();        // 4. battery + low warning
  stepMotorCheck();                           // 5. brief equal-PWM L/R check
  stepSetHome();                              // 6. pose (0,0,0) + "HOME SET"
  printDiagnostics(firstCm, batteryV);        // 7. multi-line diagnostic block
  printHelp();
  Serial.println(F("READY - type a command"));
  lastCommandMs = millis();
}

// Every service returns quickly; the slowest step is one ultrasonic ping
// (bounded by ECHO_TIMEOUT_US = 25 ms) every OBSTACLE_CHECK_MS while driving.
void loop() {
  serviceSerial();          // read commands (non-blocking)
  serviceTimedMove();       // end timed moves with millis()
  serviceObstacleGuard();   // forward safety while driving forward
  serviceCommandTimeout();  // auto-stop if the laptop goes quiet
  serviceCalibration();     // CAL_STRAIGHT / CAL_TURN steps
  serviceBatteryWarning();  // periodic low-battery warning
}
