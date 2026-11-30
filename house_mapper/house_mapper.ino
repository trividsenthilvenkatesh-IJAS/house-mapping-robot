/*
 * ============================================================================
 *  house_mapper.ino  -  Encoder-less house-mapping robot (Arduino Uno)
 * ============================================================================
 *
 *  WHAT THIS DOES
 *  --------------
 *  A 4-motor tank-drive robot pans one HC-SR04 ultrasonic sensor on a hobby
 *  servo, builds a 2-D occupancy grid of a room, explores it in one of four
 *  modes, and streams the map + status over USB serial to map_receiver.py.
 *
 *  DATA PIPELINE (one pass per finished sensor reading)
 *  ----------------------------------------------------
 *    1. RAW      : interrupt-timed echo pulse -> microseconds -> centimetres
 *    2. CLEAN    : reject timeouts / too-close / out-of-range samples
 *    3. FILTER   : median of N samples taken at the same servo angle (N=3)
 *    4. PROCESS  : update the cached scan summary, forward guard, side cache
 *    5. POSE     : dead-reckoning pose brought up to date (time x speed)
 *    6. MAP      : Bresenham ray cast -> FREE cells along beam, OCCUPIED at hit
 *    7. DECISION : exploration-mode state machine picks the next motion
 *    8. OUTPUT   : STATUS lines + streamed MAP dumps (non-blocking)
 *
 *  !!! HONEST LIMITATION: POSE WITHOUT ENCODERS !!!
 *  ------------------------------------------------
 *  There are no wheel encoders, IMU or compass. Position is DEAD RECKONING:
 *      distance = time x CM_PER_SEC_AT_CAL_PWM x (pwm / CAL_PWM)
 *      rotation = time x DEG_PER_SEC_TURN     x (pwm / CAL_PWM)
 *  Battery sag, carpet vs tile, wheel slip and skid-steer scrubbing all make
 *  this drift - expect 10-30 % error after a few metres and heading drift
 *  that bends the map. Run CALIBRATE on the floor you will map, keep runs
 *  short, and treat the map as a sketch, not a survey.
 *
 *  MEMORY MATH (ATmega328P: 2048 B SRAM, 32 KB flash)
 *  --------------------------------------------------
 *    Grid  : 40 x 40 cells x 2 bits = 3200 bits = 400 bytes (6 m x 6 m @15 cm)
 *            (1 byte/cell would be 1600 B = 78 % of all SRAM -> impossible)
 *    Serial: 64 B RX + 64 B TX ring buffers + ~30 B object       ~ 160 B
 *    Servo : library table                                        ~  40 B
 *    Scan cache 19 x int16, filter buffer, pose floats, state     ~ 200 B
 *    All strings live in flash via F() / PSTR() -> 0 B of SRAM.
 *    Target: global RAM <= ~1600 B so >= 400 B stay free for the stack.
 *    Bigger grid? 48 x 48 = 576 B still fits; 64 x 64 = 1024 B does NOT
 *    leave enough stack. Check "Global variables use ..." when compiling and
 *    the DIAG free_ram line printed at boot.
 *
 *  Serial protocol and wiring: see README.md (summary near the bottom of the
 *  CONFIG section and in printHelp()).
 *
 *  FILE LAYOUT
 *    A. CONFIG  (pins, motors, sensor, servo, scanning, safety, map,
 *                exploration, profiles, battery, serial)
 *    B. TYPES + GLOBAL STATE
 *    C. HARDWARE DRIVERS (motors, servo, ultrasonic ISR, battery)
 *    D. PIPELINE STAGES (raw -> clean -> filter -> process -> pose -> map)
 *    E. SCAN SCHEDULER (safety visits, pans, sweeps)
 *    F. MOTION ACTIONS + SAFETY GUARD
 *    G. EXPLORATION MODES (lawn, wall, frontier, scan, home, calibrate)
 *    H. SERIAL COMMANDS + OUTPUT
 *    I. setup() / loop()
 * ============================================================================
 */

#include <Servo.h>
#include <avr/pgmspace.h>
#include <math.h>

// ============================================================================
// A. CONFIG  -  every tunable lives here
// ============================================================================
// Lines tagged "EDIT THESE" are the ones a student is expected to change for
// their own robot. Everything else is a sensible default you CAN tune.
// The key groups the spec asks for are all below:
//   timing intervals ...... A3 (ping/echo), A5 (servo), A7 (safety),
//                           A9 (decision/drive), A11 (battery), A12 (serial)
//   filter length ......... A4 (FILTER_DEFAULT_N = median-of-3)
//   cell size ............. A8 (CELL_CM = 15 cm, GRID_W/H)
// Every constant here is used in THIS file (no "used in later segments"
// items remain - the whole system is in this one sketch).

// ---------------------------------------------------------------- A1. PINS
// >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>  EDIT THESE  <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<
// L298N-style dual H-bridge: each SIDE (front+rear motor wired in parallel)
// gets ONE PWM "enable" pin and TWO direction pins.
// RULES: motor PWM must be on 3, 5, 6 or 11. NEVER 9 or 10 - the Servo
// library takes Timer1 and kills analogWrite() on pins 9 and 10.
#define PIN_LEFT_PWM     5    // L298N ENA  (Timer0 PWM)          EDIT THESE
#define PIN_LEFT_IN1     7    // L298N IN1                         EDIT THESE
#define PIN_LEFT_IN2     8    // L298N IN2                         EDIT THESE
#define PIN_RIGHT_PWM    6    // L298N ENB  (Timer0 PWM)          EDIT THESE
#define PIN_RIGHT_IN1    11   // L298N IN3  (used as plain digital) EDIT THESE
#define PIN_RIGHT_IN2    12   // L298N IN4                         EDIT THESE
#define PIN_SERVO        9    // pan servo signal (9 is fine for SERVO) EDIT THESE
#define PIN_US_TRIG      4    // HC-SR04 TRIG                      EDIT THESE
#define PIN_US_ECHO      2    // HC-SR04 ECHO - MUST be 2 or 3 (interrupt) EDIT
#define PIN_BATTERY      A0   // voltage-divider midpoint          EDIT THESE
#define PIN_STATUS_LED   13   // on-board LED
// >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>><<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<

// Compile-time wiring checks so a wrong edit fails loudly instead of silently.
#if (PIN_LEFT_PWM == 9) || (PIN_LEFT_PWM == 10) || (PIN_RIGHT_PWM == 9) || (PIN_RIGHT_PWM == 10)
#error "Motor PWM cannot use pins 9/10: the Servo library disables PWM there."
#endif
#if (PIN_US_ECHO != 2) && (PIN_US_ECHO != 3)
#error "PIN_US_ECHO must be 2 or 3 (external interrupt pins on the Uno)."
#endif

// ---------------------------------------------------------------- A2. MOTORS
#define LEFT_MOTOR_INVERT    0     // set 1 if left side drives backwards  // EDIT THESE
#define RIGHT_MOTOR_INVERT   0     // set 1 if right side drives backwards  // EDIT THESE
const int16_t MOTOR_MAX_PWM       = 255;
const int8_t  MOTOR_TRIM_DEFAULT  = 0;    // +N = more power LEFT / less RIGHT  // EDIT THESE
const int8_t  MOTOR_TRIM_LIMIT    = 20;   // TRIM command accepts -20..+20
const int16_t MOTOR_DEADBAND_PWM  = 70;   // below this the motors just hum  // EDIT THESE
                                          // (pose model treats it as 0)

// Dead-reckoning calibration (measure with CALIBRATE, then edit here).
const int16_t CAL_PWM               = 180;   // PWM used when calibrating  // EDIT THESE
const float   CM_PER_SEC_AT_CAL_PWM = 30.0;  // straight speed at CAL_PWM  // EDIT THESE
const float   DEG_PER_SEC_TURN      = 90.0;  // spin-in-place rate at CAL_PWM  // EDIT THESE
// Speeds at other PWMs are scaled linearly: speed = k * pwm / CAL_PWM.
// (Real motors are not linear - calibrate at the PWM you actually use.)

// ---------------------------------------------------------------- A3. SENSOR
const uint8_t  ECHO_TIMEOUT_MS   = 25;   // ~4.3 m round trip; hard upper bound
const uint8_t  PING_INTERVAL_MS  = 30;   // min gap between triggers (> timeout)
const uint8_t  US_PER_CM         = 58;   // round-trip microseconds per cm
const int16_t  RANGE_MIN_CM      = 3;    // closer = garbage on HC-SR04
const int16_t  RANGE_MAX_CM      = 400;  // farther = treated as "no echo"
const int16_t  MAP_MAX_RANGE_CM  = 250;  // hits beyond this are not trusted
const int16_t  SENSOR_OFFSET_CM  = 8;    // sensor ahead of robot centre  // EDIT THESE
const uint8_t  WARMUP_READINGS   = 6;    // boot readings through the pipeline

// ---------------------------------------------------------------- A4. FILTER
const uint8_t  FILTER_MAX_SAMPLES = 5;   // buffer size (max samples/angle)
const uint8_t  FILTER_DEFAULT_N   = 3;   // median-of-3 default  // EDIT THESE
const int16_t  SPREAD_REJECT_CM   = 40;  // quality profile: samples that
                                         // disagree more than this = discard
const uint8_t  FORWARD_RING_SIZE  = 3;   // rolling median for forward guard

// ---------------------------------------------------------------- A5. SERVO
// ANGLE CONVENTION (read this once):
//   Everywhere in this sketch a servo angle is ROBOT-RELATIVE degrees:
//       0 deg = straight ahead,  +90 = full LEFT,  -90 = full RIGHT.
//   The hobby servo itself takes 0..180 with 90 at its middle, so
//       servo_command = SERVO_CENTER_DEG + SERVO_DIR * angle + SERVO_TRIM_DEG
//   "Force to 0 deg" (centerServo) therefore sends servo command 90.
//   Mount the sensor so that command 90 looks straight ahead, then use
//   SERVO_TRIM_DEG for the last few degrees.
const int8_t   SERVO_CENTER_DEG   = 90;  // servo command that points FORWARD  // EDIT THESE
const int8_t   SERVO_DIR          = 1;   // -1 if +angle turns the sensor right  // EDIT THESE
const int8_t   SERVO_TRIM_DEG     = 0;   // fine trim so 0 deg = dead ahead  // EDIT THESE
const uint16_t SERVO_MIN_US       = 544; // widen/narrow for a full 180 deg  // EDIT THESE
const uint16_t SERVO_MAX_US       = 2400;  // EDIT THESE
const uint8_t  SERVO_MS_PER_DEG   = 2;   // travel time estimate (SG90 ~1.7)
const uint8_t  SERVO_SETTLE_MS    = 30;  // wait after travel before pinging
const int8_t   PAN_MIN_DEG        = -90; // robot-relative; + = LEFT (CCW)
const int8_t   PAN_MAX_DEG        = 90;

// ---------------------------------------------------------------- A6. SCANNING
const uint8_t  SLOT_DEG           = 10;  // scan cache resolution
const uint8_t  SLOT_COUNT         = (PAN_MAX_DEG - PAN_MIN_DEG) / SLOT_DEG + 1; // 19
const uint8_t  FORWARD_CONE_DEG   = 10;  // |angle| <= this counts as "forward"
const int16_t  OPEN_ENOUGH_CM     = 150; // early-exit: this far = clearly open
const uint8_t  EARLY_EXIT_STREAK  = 2;   // consecutive open steps to exit pan
const uint32_t SUMMARY_MAX_AGE_MS = 8000;// older summary = re-pan before use

// ---------------------------------------------------------------- A7. SAFETY
const int16_t  EMERGENCY_STOP_CM  = 12;  // single raw reading this close = stop
const int16_t  SLOW_ZONE_CM       = 60;  // scale speed down inside this
const uint8_t  SLOW_ZONE_MIN_PCT  = 60;  // slowest = 60 % of cruise
const uint16_t SAFETY_HARD_MARGIN_MS = 250; // forward data older than
                                         // interval+margin -> motors paused

// ---------------------------------------------------------------- A8. MAP
const uint8_t  CELL_CM   = 15;           // default 15 cm cells  // EDIT THESE
const uint8_t  GRID_W    = 40;           // cells  (40 x 15 cm = 6 m)  // EDIT THESE
const uint8_t  GRID_H    = 40;  // EDIT THESE
const uint8_t  GRID_ORIGIN_X = GRID_W / 2;   // home cell (robot starts here)
const uint8_t  GRID_ORIGIN_Y = GRID_H / 2;
const uint16_t GRID_CELLS = (uint16_t)GRID_W * GRID_H;
const uint16_t GRID_BYTES = (GRID_CELLS + 3) / 4;    // 2 bits per cell
// Cell states (2 bits). OCC_WEAK/OCC_STRONG are the "simple confidence".
#define CELL_UNKNOWN     0   // never observed          dump char '?'
#define CELL_FREE        1   // a beam passed through   dump char '.'
#define CELL_OCC_WEAK    2   // hit once                dump char 'o'
#define CELL_OCC_STRONG  3   // hit repeatedly          dump char '#'

// ---------------------------------------------------------------- A9. EXPLORATION
const uint16_t DECISION_INTERVAL_MS  = 50;   // brain tick
const uint16_t DRIVE_CHUNK_MS        = 600;  // forward motion re-planned this often
const int16_t  MAP_EDGE_MARGIN_CELLS = 2;    // treat grid edge as a wall
// Lawn-mower
const int16_t  LANE_MIN_CM           = 25;
const int16_t  LANE_MAX_CM           = 60;
const float    LANE_WIDTH_FRACTION   = 0.4;  // lane = side_reach x fraction
const uint8_t  LANE_MAX_FAILS        = 2;
// Wall-follow
const int8_t   WALL_SIDE             = -1;   // -1 = wall on RIGHT, +1 = LEFT  // EDIT THESE
const int16_t  WALL_TARGET_CM        = 25;  // EDIT THESE
const int16_t  WALL_LOST_CM          = 70;
const float    WALL_KP               = 2.0;  // PWM per cm of error
const int16_t  WALL_MAX_CORR_PWM     = 60;
const uint16_t WALL_CONTROL_MS       = 150;
const uint32_t SIDE_MAX_AGE_MS       = 1200;
const float    LOOP_CLOSE_CM         = 40;   // back near start = lap done
const float    WALL_MIN_LOOP_CM      = 300;
// Frontier
const uint8_t  FRONTIER_ROWS_PER_TICK = 4;   // incremental grid search
const int16_t  TURN_COST_PER_10DEG    = 1;   // travel-cost: 10 deg turn = 1 cell
const int16_t  FRONTIER_MAX_LEG_CM    = 90;
const uint8_t  FRONTIER_MIN_CELLS     = 2;   // ignore frontiers right under us
// Stop-and-scan
const int16_t  SNS_STEP_CM            = 60;
const int16_t  NOVELTY_PROBE_CM       = 60;  // look this far for UNKNOWN cells
const int16_t  NOVELTY_BONUS_CM       = 80;
// Go-home
const float    HOME_TOLERANCE_CM      = 15;
const int16_t  DETOUR_STEP_CM         = 40;
// Auto dumps
const uint32_t AUTO_DUMP_INTERVAL_MS  = 30000;
const uint8_t  MAX_MODE_FAILS         = 5;   // give up after this many blocks
// Calibration (CALIBRATE command)
const uint8_t  CAL_NOISE_SAMPLES      = 10;  // stationary readings for noise
const uint16_t CAL_DRIVE_MS           = 1500;// straight run at CAL_PWM
const uint16_t CAL_SPIN_MS            = 1000;// spin run at CAL_PWM
const uint16_t CAL_SETTLE_MS          = 400; // wait after stopping
const int16_t  CAL_MIN_WALL_CM        = 110; // wall must be this far ahead...
const int16_t  CAL_MAX_WALL_CM        = 250; // ...but not farther than this
const uint16_t CAL_BURST_MIN_MS       = 200; // CAL_STRAIGHT / CAL_TURN limits
const uint16_t CAL_BURST_MAX_MS       = 5000;
const uint8_t  CAL_READINGS           = 3;   // before/after readings to average

// ---------------------------------------------------------------- A10. PROFILES
struct ProfileParams {
  int16_t  cruisePwm;        // forward drive PWM
  int16_t  turnPwm;          // spin PWM
  uint8_t  samplesPerAngle;  // median-of-N
  uint8_t  panStepDeg;       // pan step (multiple of SLOT_DEG)
  bool     panEarlyExit;     // stop pan once a clearly open sector is found
  uint8_t  sweepDeg;         // side angle sampled while moving
  int16_t  stopDistCm;       // forward obstacle threshold
  uint16_t safetyIntervalMs; // guaranteed forward-reading interval
  int16_t  noEchoFreeCm;     // no echo -> assume free this far (0 = never)
  bool     panEachLeg;       // stop-and-pan between legs (quality only)
};
const ProfileParams PROFILE_SPEED_PARAMS   = {180, 170, FILTER_DEFAULT_N, 30, true,  45, 25, 450, 100, false};  // EDIT THESE
const ProfileParams PROFILE_QUALITY_PARAMS = {140, 140, 5, 10, false, 90, 30, 700,  60, true };  // EDIT THESE

// ---------------------------------------------------------------- A11. BATTERY
const float    ADC_REF_V           = 5.0;
const float    DIVIDER_R_TOP       = 20000.0; // battery+ -> R_TOP -> A0  // EDIT THESE
const float    DIVIDER_R_BOTTOM    = 10000.0; // A0 -> R_BOTTOM -> GND  (max 15 V)  // EDIT THESE
const float    BATTERY_LOW_V       = 6.8;     // 2S Li-ion: warn  // EDIT THESE
const float    BATTERY_CRITICAL_V  = 6.2;     // stop motors, refuse to start  // EDIT THESE
const float    BATTERY_ABSENT_V    = 1.0;     // below = USB only, no pack
const uint16_t BATTERY_INTERVAL_MS = 1000;
const float    BATTERY_EMA_ALPHA   = 0.2;

// ---------------------------------------------------------------- A12. SERIAL
const uint32_t SERIAL_BAUD        = 115200;
const uint8_t  CMD_BUF_LEN        = 24;
const uint16_t STATUS_INTERVAL_MS = 1000;
const uint8_t  LED_BLINK_MS       = 250;
#define FIRMWARE_VERSION "1.0.0"

// ============================================================================
// B. TYPES + GLOBAL STATE
// ============================================================================
enum Mode : uint8_t { MODE_IDLE, MODE_LAWN, MODE_WALL, MODE_FRONTIER, MODE_SCAN,
                      MODE_HOME, MODE_CALIBRATE, MODE_CAL_STRAIGHT, MODE_CAL_TURN };
enum ProfileId : uint8_t { PROFILE_SPEED, PROFILE_QUALITY };
enum ScanPurpose : uint8_t { PURPOSE_IDLE, PURPOSE_SAFETY, PURPOSE_PAN, PURPOSE_SWEEP };
enum ActionType : uint8_t { ACT_NONE, ACT_DRIVE, ACT_SPIN, ACT_ARC };
enum ActionResult : uint8_t { RES_NONE, RES_DONE, RES_BLOCKED, RES_ABORTED };

// Special distance codes produced by the CLEAN stage.
const int16_t READ_NO_ECHO = -1;   // nothing within range (open space)
const int16_t READ_INVALID = -2;   // garbage / disagreeing samples

ProfileId     profileId = PROFILE_SPEED;
ProfileParams prof      = PROFILE_SPEED_PARAMS;   // active copy
Mode          mode      = MODE_IDLE;
uint8_t       sub       = 0;                      // mode sub-state

float cmPerSecAtCal = CM_PER_SEC_AT_CAL_PWM;      // runtime copies, settable
float degPerSecAtCal = DEG_PER_SEC_TURN;          // via SET_CMPS / SET_DPS

Servo panServo;

// --- Ultrasonic (shared with ISR) ---
volatile unsigned long echoRiseUs  = 0;
volatile unsigned long echoWidthUs = 0;
volatile bool          echoDone    = false;

struct SensorState {
  bool          waiting;                       // ping in flight
  unsigned long triggerMs, triggerUs;
  int16_t       samples[FILTER_MAX_SAMPLES];   // cleaned samples (cm/codes)
  uint8_t       count, wanted;
  uint16_t      totalReadings;
} sensor;

struct ScannerState {
  int8_t        currentDeg;    // where the servo was last commanded
  unsigned long readyMs;       // servo should be settled after this
  bool          sampling;      // collecting samples at currentDeg
  ScanPurpose   purpose;
  bool          sweepLeft;     // alternate sweep side
  bool          manualHold;    // P <angle>: hold this angle while IDLE
  int8_t        manualDeg;
  bool          reportNext;    // print the next reading (after P)
} scanner;

struct PanState {
  bool    active;
  int8_t  nextDeg;
  int8_t  stepDeg;             // signed: + sweeps right->left, - left->right
  uint8_t samples, openStreak;
  unsigned long startMs;       // used to require a FRESH forward reading
  bool    earlyExit;
  bool    finished;            // latched until the decision layer consumes it
} pan;

// Cached scan summary: one slot per 10 deg, refreshed incrementally.
int16_t slotDist[SLOT_COUNT];                  // cm or READ_* code
struct ScanSummary {
  int16_t right, frontRight, front, frontLeft, left;   // min cm per sector
  int8_t  bestDeg;                                     // most open bearing
  unsigned long timeMs;
  bool    valid;
} summary;

struct ForwardGuard {
  int16_t ring[FORWARD_RING_SIZE];
  uint8_t idx, n;
  int16_t cleanCm;             // median (READ_NO_ECHO -> RANGE_MAX_CM)
  unsigned long timeMs;
} fwd;

struct SideCache { int16_t cm; unsigned long timeMs; } sideLeft, sideRight;

struct Pose {
  float x, y;                  // cm, home = (0,0), +x = initial forward
  float th;                    // deg, CCW positive, (-180,180]
  float odomCm;                // total distance driven
  unsigned long lastMs;
} pose;

struct MotorPair { int16_t left, right; };
MotorPair motorCmd = {0, 0};   // what the current action wants
MotorPair motorOut = {0, 0};   // what is actually applied (after safety)

struct Action {
  ActionType    type;
  unsigned long endMs;
  ActionResult  result;        // result of the LAST finished action
  bool          safetyPaused;
  unsigned long lastServiceMs;
} action;

uint8_t grid[GRID_BYTES];      // 2-bit occupancy grid (see memory math)

struct DumpState { bool active; uint8_t row; uint16_t seq; uint16_t chk; } dump;

struct BatteryState { float volts; bool low, critical, absent; } battery;

// Per-mode working variables (kept small; only one mode runs at a time).
struct ModeVars {
  unsigned long timerMs;       // generic timer
  unsigned long lastDumpMs;
  int8_t   turnSign;           // lawn: +1 left / -1 right
  int16_t  laneWidthCm;
  uint8_t  fails;
  float    startX, startY, startOdom;
  float    targetX, targetY;   // frontier / home goal (cm)
  uint8_t  searchRow;          // frontier incremental search cursor
  int32_t  bestCost;
  int8_t   bestCx, bestCy;
  float    calPreCm;           // calibration
  int32_t  calSum;
  int16_t  calMin, calMax;
  uint8_t  calCount;
  unsigned long calStartMs;
} mv;

char    cmdBuf[CMD_BUF_LEN];
uint8_t cmdLen = 0;
unsigned long lastStatusMs = 0, lastBatteryMs = 0, lastDecisionMs = 0, lastLedMs = 0;

// ============================================================================
// C. HARDWARE DRIVERS
// ============================================================================

// ---- C1. Motors -------------------------------------------------------------
// Motor primitives only SET THE HARDWARE AND RETURN. They never wait; timing
// (how long to drive/turn) is done by the action layer with millis().
int8_t motorTrim = MOTOR_TRIM_DEFAULT;    // runtime copy, changed by TRIM
// Drive one side of the H-bridge with a signed PWM (-255..255).
void writeMotorSide(uint8_t pwmPin, uint8_t in1, uint8_t in2, int16_t pwm, bool invert) {
  if (invert) pwm = -pwm;
  pwm = constrain(pwm, -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
  digitalWrite(in1, pwm > 0 ? HIGH : LOW);
  digitalWrite(in2, pwm < 0 ? HIGH : LOW);
  analogWrite(pwmPin, abs(pwm));
}

void servicePose(unsigned long now);   // forward declaration (section D)

// Apply PWM to both sides. Pose is integrated FIRST so the old speeds are
// credited for the time they were actually running.
// TRIM balances the sides: +trim adds power to the left, removes it from the
// right (magnitudes only, so it works the same driving forward or backward).
int16_t trimmed(int16_t pwm, int8_t delta) {
  if (pwm == 0) return 0;
  return (pwm > 0) ? pwm + delta : pwm - delta;
}

void applyMotors(int16_t left, int16_t right) {
  servicePose(millis());
  motorOut.left = left;              // pose model uses the untrimmed request
  motorOut.right = right;
  writeMotorSide(PIN_LEFT_PWM, PIN_LEFT_IN1, PIN_LEFT_IN2, trimmed(left, motorTrim), LEFT_MOTOR_INVERT);
  writeMotorSide(PIN_RIGHT_PWM, PIN_RIGHT_IN1, PIN_RIGHT_IN2, trimmed(right, -motorTrim), RIGHT_MOTOR_INVERT);
}

void stopMotors() { applyMotors(0, 0); }   // primitive: set hardware, return

void initMotorsSafe() {
  pinMode(PIN_LEFT_PWM, OUTPUT);  pinMode(PIN_LEFT_IN1, OUTPUT);  pinMode(PIN_LEFT_IN2, OUTPUT);
  pinMode(PIN_RIGHT_PWM, OUTPUT); pinMode(PIN_RIGHT_IN1, OUTPUT); pinMode(PIN_RIGHT_IN2, OUTPUT);
  digitalWrite(PIN_LEFT_PWM, LOW);  digitalWrite(PIN_RIGHT_PWM, LOW);   // enable off first
  digitalWrite(PIN_LEFT_IN1, LOW);  digitalWrite(PIN_LEFT_IN2, LOW);
  digitalWrite(PIN_RIGHT_IN1, LOW); digitalWrite(PIN_RIGHT_IN2, LOW);
}

// ---- C2. Servo --------------------------------------------------------------
// Estimated travel + settle time between two robot-relative angles.
uint16_t servoTravelMs(int8_t fromDeg, int8_t toDeg) {
  if (fromDeg == toDeg) return 0;
  return (uint16_t)abs(toDeg - fromDeg) * SERVO_MS_PER_DEG + SERVO_SETTLE_MS;
}

// PUBLIC SERVO API --------------------------------------------------------
// setServoAngle(angle): angle is ROBOT-RELATIVE degrees, -90..+90
//   (0 = straight ahead, + = left). Sends the command and returns at once;
//   scanner.readyMs records when the servo should have arrived + settled.
void setServoAngle(int8_t angle) {
  angle = constrain(angle, PAN_MIN_DEG, PAN_MAX_DEG);
  scanner.readyMs = millis() + servoTravelMs(scanner.currentDeg, angle);
  scanner.currentDeg = angle;
  int16_t cmd = SERVO_CENTER_DEG + SERVO_DIR * angle + SERVO_TRIM_DEG;
  panServo.write(constrain(cmd, 0, 180));
}

// centerServo(): force the sensor to 0 deg (straight ahead = servo cmd 90).
void centerServo() { setServoAngle(0); }

// Has the servo had time to reach its last commanded angle?
bool servoSettled() { return (long)(millis() - scanner.readyMs) >= 0; }

// Scheduler wrapper (kept so the scheduler reads naturally).
void commandServo(int8_t relDeg, unsigned long now) { (void)now; setServoAngle(relDeg); }

// ---- C3. Ultrasonic (interrupt-driven, never blocks) -----------------------
// ISR on ECHO CHANGE: rising edge stamps the start, falling edge the width.
void echoISR() {
  unsigned long t = micros();
  if (digitalRead(PIN_US_ECHO)) {
    echoRiseUs = t;
  } else {
    echoWidthUs = t - echoRiseUs;
    echoDone = true;
  }
}

// Fire a 10 us trigger pulse (the only microsecond wait in the sketch).
void triggerPing(unsigned long now) {
  noInterrupts(); echoDone = false; interrupts();
  digitalWrite(PIN_US_TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(PIN_US_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_US_TRIG, LOW);
  sensor.triggerUs = micros();
  sensor.triggerMs = now;
  sensor.waiting = true;
}

// ---- C4. Battery ------------------------------------------------------------
float readBatteryVoltsRaw() {
  float adcV = analogRead(PIN_BATTERY) * (ADC_REF_V / 1023.0);
  return adcV * (DIVIDER_R_TOP + DIVIDER_R_BOTTOM) / DIVIDER_R_BOTTOM;
}

void classifyBattery() {
  battery.absent   = battery.volts < BATTERY_ABSENT_V;
  battery.critical = !battery.absent && battery.volts < BATTERY_CRITICAL_V;
  battery.low      = !battery.absent && battery.volts < BATTERY_LOW_V;
}

// ============================================================================
// D. PIPELINE STAGES
// ============================================================================

// ---- D1. RAW: has the echo for the in-flight ping arrived (or timed out)? --
// Returns true when a raw result is ready; rawCm gets cm or READ_NO_ECHO.
bool pollRawReading(unsigned long now, int16_t &rawCm) {
  if (!sensor.waiting) return false;
  noInterrupts();
  bool done = echoDone;
  unsigned long width = echoWidthUs, rise = echoRiseUs;
  interrupts();
  // Accept only an echo whose rising edge came AFTER our trigger (rejects a
  // late edge left over from the previous ping).
  if (done && (long)(rise - sensor.triggerUs) >= 0) {
    sensor.waiting = false;
    rawCm = (int16_t)min(width / US_PER_CM, 32000UL);
    return true;
  }
  if (now - sensor.triggerMs >= ECHO_TIMEOUT_MS) {
    sensor.waiting = false;
    rawCm = READ_NO_ECHO;
    return true;
  }
  return false;
}

// ---- D2. CLEAN: map one raw sample to cm or a READ_* code -------------------
int16_t cleanSample(int16_t rawCm) {
  if (rawCm == READ_NO_ECHO) return READ_NO_ECHO;
  if (rawCm < RANGE_MIN_CM)  return READ_INVALID;
  if (rawCm > RANGE_MAX_CM)  return READ_NO_ECHO;
  return rawCm;
}

// ---- D3. FILTER: median of valid samples (insertion sort, N <= 5) ----------
int16_t medianOf(int16_t *v, uint8_t n) {
  for (uint8_t i = 1; i < n; i++) {
    int16_t key = v[i]; int8_t j = i - 1;
    while (j >= 0 && v[j] > key) { v[j + 1] = v[j]; j--; }
    v[j + 1] = key;
  }
  return v[n / 2];
}

// Combine the samples taken at one angle into one filtered reading.
int16_t filterSamples(int16_t *s, uint8_t n) {
  int16_t valid[FILTER_MAX_SAMPLES];
  uint8_t nv = 0, noEcho = 0;
  for (uint8_t i = 0; i < n; i++) {
    if (s[i] >= 0) valid[nv++] = s[i];
    else if (s[i] == READ_NO_ECHO) noEcho++;
  }
  if (nv * 2 <= n) return (noEcho * 2 > n) ? READ_NO_ECHO : READ_INVALID;  // no majority
  int16_t med = medianOf(valid, nv);
  // Quality profile: reject when the samples disagree badly (multipath).
  if (profileId == PROFILE_QUALITY && nv >= 3 && (valid[nv - 1] - valid[0]) > SPREAD_REJECT_CM)
    return READ_INVALID;
  return med;
}

// ---- D4. PROCESS: caches ----------------------------------------------------
int8_t slotIndex(int8_t relDeg) { return (relDeg - PAN_MIN_DEG + SLOT_DEG / 2) / SLOT_DEG; }
int8_t slotAngle(uint8_t i)     { return PAN_MIN_DEG + i * SLOT_DEG; }

// Distance to use for "how open is it": no-echo counts as far away.
int16_t openness(int16_t cm) {
  if (cm == READ_NO_ECHO) return RANGE_MAX_CM;
  if (cm < 0) return 0;          // invalid/unknown = assume blocked
  return cm;
}

void updateForwardGuard(int16_t cm, unsigned long now) {
  if (cm == READ_INVALID) return;
  fwd.ring[fwd.idx] = openness(cm);
  fwd.idx = (fwd.idx + 1) % FORWARD_RING_SIZE;
  if (fwd.n < FORWARD_RING_SIZE) fwd.n++;
  int16_t tmp[FORWARD_RING_SIZE];
  for (uint8_t i = 0; i < fwd.n; i++) tmp[i] = fwd.ring[i];
  fwd.cleanCm = medianOf(tmp, fwd.n);
  // A single very close valid reading overrides the median (emergency).
  if (cm >= 0 && cm < EMERGENCY_STOP_CM) fwd.cleanCm = cm;
  fwd.timeMs = now;
}

void updateSideCache(int8_t relDeg, int16_t cm, unsigned long now) {
  if (cm == READ_INVALID) return;
  if (relDeg >= 80)  { sideLeft.cm  = openness(cm); sideLeft.timeMs  = now; }
  if (relDeg <= -80) { sideRight.cm = openness(cm); sideRight.timeMs = now; }
}

int16_t sectorMin(int8_t fromDeg, int8_t toDeg) {
  int16_t m = 32767;
  for (int8_t i = slotIndex(fromDeg); i <= slotIndex(toDeg); i++) {
    if (slotDist[i] == READ_INVALID) continue;
    m = min(m, openness(slotDist[i]));
  }
  return (m == 32767) ? 0 : m;
}

// Rebuild the 5-sector summary from the slot cache (19 slots: microseconds).
void rebuildSummary(unsigned long now) {
  summary.right      = sectorMin(-90, -50);
  summary.frontRight = sectorMin(-40, -20);
  summary.front      = sectorMin(-10, 10);
  summary.frontLeft  = sectorMin(20, 40);
  summary.left       = sectorMin(50, 90);
  int16_t best = -1;
  for (uint8_t i = 0; i < SLOT_COUNT; i++) {
    // Prefer near-forward bearings on ties: subtract 1 cm per 10 deg off-axis.
    int16_t score = openness(slotDist[i]) - abs(slotAngle(i)) / 10;
    if (score > best) { best = score; summary.bestDeg = slotAngle(i); }
  }
  summary.timeMs = now;
  summary.valid = true;
}

void clearScanCache() {
  for (uint8_t i = 0; i < SLOT_COUNT; i++) slotDist[i] = READ_INVALID;
  summary.valid = false;
}

// ---- D5. POSE: dead reckoning from applied PWM and elapsed time ------------
float normalizedSide(int16_t pwm) {
  if (abs(pwm) < MOTOR_DEADBAND_PWM) return 0.0;
  return (float)pwm / CAL_PWM;
}

float wrapDeg(float a) {
  while (a > 180.0) a -= 360.0;
  while (a <= -180.0) a += 360.0;
  return a;
}

void servicePose(unsigned long now) {
  float dt = (now - pose.lastMs) / 1000.0;
  pose.lastMs = now;
  if (dt <= 0) return;
  float l = normalizedSide(motorOut.left), r = normalizedSide(motorOut.right);
  float v = cmPerSecAtCal * (l + r) * 0.5;           // cm/s
  float w = degPerSecAtCal * (r - l) * 0.5;          // deg/s (CCW +)
  float midTh = (pose.th + w * dt * 0.5) * DEG_TO_RAD;
  pose.x += v * dt * cos(midTh);
  pose.y += v * dt * sin(midTh);
  pose.th = wrapDeg(pose.th + w * dt);
  pose.odomCm += fabs(v * dt);
}

// ---- D6. MAP: 2-bit grid access + ray casting -------------------------------
bool inGrid(int16_t cx, int16_t cy) { return cx >= 0 && cy >= 0 && cx < GRID_W && cy < GRID_H; }

uint8_t getCell(int16_t cx, int16_t cy) {
  if (!inGrid(cx, cy)) return CELL_OCC_STRONG;       // outside = wall
  uint16_t i = (uint16_t)cy * GRID_W + cx;
  return (grid[i >> 2] >> ((i & 3) * 2)) & 0x03;
}

void setCell(int16_t cx, int16_t cy, uint8_t v) {
  if (!inGrid(cx, cy)) return;
  uint16_t i = (uint16_t)cy * GRID_W + cx;
  uint8_t shift = (i & 3) * 2;
  grid[i >> 2] = (grid[i >> 2] & ~(0x03 << shift)) | ((v & 0x03) << shift);
}

// Simple confidence: a hit raises occupancy one level, a pass-through lowers it.
void markHit(int16_t cx, int16_t cy) {
  uint8_t c = getCell(cx, cy);
  setCell(cx, cy, (c == CELL_OCC_WEAK || c == CELL_OCC_STRONG) ? CELL_OCC_STRONG : CELL_OCC_WEAK);
}
void markFree(int16_t cx, int16_t cy) {
  uint8_t c = getCell(cx, cy);
  setCell(cx, cy, (c == CELL_OCC_STRONG) ? CELL_OCC_WEAK : CELL_FREE);
}

int16_t worldToCellX(float x) { return (int16_t)floor(x / CELL_CM) + GRID_ORIGIN_X; }
int16_t worldToCellY(float y) { return (int16_t)floor(y / CELL_CM) + GRID_ORIGIN_Y; }
float   cellCenterX(int16_t cx) { return (cx - GRID_ORIGIN_X + 0.5) * CELL_CM; }
float   cellCenterY(int16_t cy) { return (cy - GRID_ORIGIN_Y + 0.5) * CELL_CM; }

// Bresenham line from (x0,y0) to (x1,y1): free along the way, hit at the end.
void castRay(int16_t x0, int16_t y0, int16_t x1, int16_t y1, bool hitAtEnd) {
  int16_t dx = abs(x1 - x0), dy = -abs(y1 - y0);
  int8_t sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1;
  int16_t err = dx + dy;
  while (true) {
    bool last = (x0 == x1 && y0 == y1);
    if (last) { if (hitAtEnd) markHit(x0, y0); else markFree(x0, y0); break; }
    markFree(x0, y0);
    int16_t e2 = 2 * err;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
}

// Turn one CLEANED reading into map updates (raw samples never reach here).
void mapUpdateFromReading(int8_t relDeg, int16_t cm) {
  if (cm == READ_INVALID) return;
  int16_t len; bool hit;
  if (cm == READ_NO_ECHO)            { if (prof.noEchoFreeCm == 0) return; len = prof.noEchoFreeCm; hit = false; }
  else if (cm > MAP_MAX_RANGE_CM)    { len = MAP_MAX_RANGE_CM; hit = false; }
  else                               { len = cm; hit = true; }
  float th = pose.th * DEG_TO_RAD, a = (pose.th + relDeg) * DEG_TO_RAD;
  float sx = pose.x + SENSOR_OFFSET_CM * cos(th), sy = pose.y + SENSOR_OFFSET_CM * sin(th);
  castRay(worldToCellX(sx), worldToCellY(sy),
          worldToCellX(sx + len * cos(a)), worldToCellY(sy + len * sin(a)), hit);
}

void clearMap() {
  memset(grid, 0, sizeof(grid));
  for (int8_t dy = -1; dy <= 1; dy++)               // robot footprint is free
    for (int8_t dx = -1; dx <= 1; dx++) setCell(GRID_ORIGIN_X + dx, GRID_ORIGIN_Y + dy, CELL_FREE);
}

// ---- D7. One full pipeline pass for a filtered reading ---------------------
void advancePan(int16_t cm);          // section E
void calibrationOnReading(int8_t relDeg, int16_t cm);   // section G

void processReading(int8_t relDeg, int16_t cm, ScanPurpose purpose, unsigned long now) {
  servicePose(now);                                         // POSE stage
  slotDist[slotIndex(relDeg)] = cm;                         // PROCESS stage
  if (abs(relDeg) <= FORWARD_CONE_DEG) updateForwardGuard(cm, now);
  updateSideCache(relDeg, cm, now);
  mapUpdateFromReading(relDeg, cm);                         // MAP stage
  if (purpose == PURPOSE_PAN) advancePan(cm);
  if (mode == MODE_CALIBRATE || mode == MODE_CAL_STRAIGHT) calibrationOnReading(relDeg, cm);
  if (scanner.reportNext && relDeg == scanner.manualDeg) {   // reading AT the P angle
    scanner.reportNext = false;
    Serial.print(F("PING angle=")); Serial.print(relDeg);
    Serial.print(F(" cm=")); Serial.println(cm);       // -1 no echo, -2 invalid
  }
  sensor.totalReadings++;
}

// ============================================================================
// E. SCAN SCHEDULER  -  decides where the sensor looks next
// ============================================================================
bool robotMovingForward() { return (motorCmd.left + motorCmd.right) > 0; }

// Start an on-demand pan. Coarse + early exit in SPEED, fine + full in QUALITY.
void startPan(bool forceFull) {
  pan.active = true;
  pan.finished = false;
  pan.stepDeg = (int8_t)prof.panStepDeg;
  pan.startMs = millis();
  pan.samples = prof.samplesPerAngle;
  pan.earlyExit = prof.panEarlyExit && !forceFull;
  pan.openStreak = 0;
  // Sweep from whichever end is closer to where the servo is now.
  pan.nextDeg = (scanner.currentDeg <= 0) ? PAN_MIN_DEG : PAN_MAX_DEG;
  if (pan.nextDeg == PAN_MAX_DEG) pan.stepDeg = -pan.stepDeg;
}

void finishPan(unsigned long now) {
  pan.active = false;
  pan.finished = true;
  rebuildSummary(now);
}

// Called by the pipeline after each pan reading: step on or exit early.
void advancePan(int16_t cm) {
  pan.openStreak = (openness(cm) >= OPEN_ENOUGH_CM) ? pan.openStreak + 1 : 0;
  bool frontSeen = fwd.n > 0 && (long)(fwd.timeMs - pan.startMs) >= 0;   // fresh this pan
  int8_t next = pan.nextDeg + pan.stepDeg;
  if ((pan.earlyExit && frontSeen && pan.openStreak >= EARLY_EXIT_STREAK) ||
      next < PAN_MIN_DEG || next > PAN_MAX_DEG) {
    finishPan(millis());
  } else {
    pan.nextDeg = next;
  }
}

// Time a visit to relDeg with n samples will take from the current angle.
uint16_t visitCostMs(int8_t fromDeg, int8_t toDeg, uint8_t n) {
  return servoTravelMs(fromDeg, toDeg) + (uint16_t)n * PING_INTERVAL_MS;
}

// Side angle to sample while driving (scan-while-moving).
int8_t nextSweepAngle() {
  scanner.sweepLeft = !scanner.sweepLeft;
  if (mode == MODE_WALL) return scanner.sweepLeft ? WALL_SIDE * 90 : WALL_SIDE * 45;
  return scanner.sweepLeft ? (int8_t)prof.sweepDeg : -(int8_t)prof.sweepDeg;
}

// The GUARANTEED forward interval: while driving forward, a non-forward
// visit is only started if (age of forward data + that visit + the trip back
// + one ping) still fits inside prof.safetyIntervalMs. Otherwise look ahead.
void chooseNextScanTarget(unsigned long now) {
  bool moving = robotMovingForward();
  int8_t deg = 0; uint8_t n = prof.samplesPerAngle; ScanPurpose purpose = PURPOSE_IDLE;

  if (pan.active)                        { deg = pan.nextDeg; purpose = PURPOSE_PAN; }
  else if (moving || action.type == ACT_ARC) { deg = nextSweepAngle(); purpose = PURPOSE_SWEEP; }
  else if (scanner.manualHold && mode == MODE_IDLE) deg = scanner.manualDeg;   // P <angle>

  if (moving && purpose != PURPOSE_IDLE && abs(deg) > FORWARD_CONE_DEG) {
    uint32_t age = now - fwd.timeMs;
    uint32_t need = age + visitCostMs(scanner.currentDeg, deg, n) + visitCostMs(deg, 0, 1);
    if (need > prof.safetyIntervalMs) { deg = 0; n = 1; purpose = PURPOSE_SAFETY; }
  }
  commandServo(deg, now);
  sensor.count = 0;
  sensor.wanted = n;
  scanner.purpose = purpose;
  scanner.sampling = true;
}

// Runs every loop: RAW -> CLEAN -> FILTER -> (PROCESS/POSE/MAP via processReading)
void serviceSensorPipeline(unsigned long now) {
  int16_t raw;
  if (pollRawReading(now, raw)) {
    sensor.samples[sensor.count++] = cleanSample(raw);                  // CLEAN
    if (sensor.count >= sensor.wanted) {
      int16_t filtered = filterSamples(sensor.samples, sensor.count);   // FILTER
      scanner.sampling = false;
      processReading(scanner.currentDeg, filtered, scanner.purpose, now);
    }
    return;
  }
  if (sensor.waiting) return;
  if (!scanner.sampling) { chooseNextScanTarget(now); return; }
  if ((long)(now - scanner.readyMs) >= 0 && now - sensor.triggerMs >= PING_INTERVAL_MS)
    triggerPing(now);                                                   // RAW
}

// ============================================================================
// F. MOTION ACTIONS + SAFETY GUARD (all timed, never blocking)
// ============================================================================
float cmPerSecAt(int16_t pwm)  { return max(cmPerSecAtCal * abs(pwm) / CAL_PWM, 1.0); }
float degPerSecAt(int16_t pwm) { return max(degPerSecAtCal * abs(pwm) / CAL_PWM, 1.0); }

void startAction(ActionType t, int16_t l, int16_t r, unsigned long durMs) {
  unsigned long now = millis();
  action.type = t;
  action.endMs = now + durMs;
  action.safetyPaused = false;
  action.lastServiceMs = now;
  action.result = RES_NONE;
  motorCmd.left = l; motorCmd.right = r;
  applyMotors(l, r);
}

// Drive straight cm (negative = reverse) at the profile cruise speed.
void startDriveCm(float cm) {
  int16_t pwm = prof.cruisePwm;
  unsigned long ms = (unsigned long)(fabs(cm) / cmPerSecAt(pwm) * 1000.0);
  if (cm < 0) pwm = -pwm;
  startAction(ACT_DRIVE, pwm, pwm, ms);
}

// Spin in place by deg (+ = left/CCW).
void startSpinDeg(float deg) {
  int16_t pwm = prof.turnPwm;
  unsigned long ms = (unsigned long)(fabs(deg) / degPerSecAt(pwm) * 1000.0);
  if (deg >= 0) startAction(ACT_SPIN, -pwm, pwm, ms);
  else          startAction(ACT_SPIN, pwm, -pwm, ms);
}

void startArc(int16_t l, int16_t r, unsigned long ms) { startAction(ACT_ARC, l, r, ms); }

void stopAction(ActionResult res) {
  action.type = ACT_NONE;
  action.result = res;
  action.safetyPaused = false;
  motorCmd.left = motorCmd.right = 0;
  applyMotors(0, 0);
}

bool actionIdle() { return action.type == ACT_NONE; }

// Forward guard: blocks, slows or pauses forward motion. Runs every loop.
void serviceSafety(unsigned long now) {
  if (actionIdle()) return;
  if (battery.critical) { stopAction(RES_ABORTED); return; }
  if (!robotMovingForward()) return;
  if (fwd.n > 0 && fwd.cleanCm < prof.stopDistCm) { stopAction(RES_BLOCKED); return; }

  uint32_t age = now - fwd.timeMs;
  if (age > (uint32_t)prof.safetyIntervalMs + SAFETY_HARD_MARGIN_MS) {
    if (!action.safetyPaused) { action.safetyPaused = true; applyMotors(0, 0); }
    return;                                     // wait for a fresh forward reading
  }
  // Slow zone: scale between SLOW_ZONE_MIN_PCT and 100 %.
  uint8_t pct = 100;
  if (fwd.cleanCm < SLOW_ZONE_CM)
    pct = map(max(fwd.cleanCm, prof.stopDistCm), prof.stopDistCm, SLOW_ZONE_CM, SLOW_ZONE_MIN_PCT, 100);
  int16_t l = (int32_t)motorCmd.left * pct / 100, r = (int32_t)motorCmd.right * pct / 100;
  action.safetyPaused = false;
  if (l != motorOut.left || r != motorOut.right) applyMotors(l, r);
}

// Ends timed actions. Time spent safety-paused is added back to the action.
void serviceMotion(unsigned long now) {
  if (actionIdle()) return;
  if (action.safetyPaused) action.endMs += now - action.lastServiceMs;
  action.lastServiceMs = now;
  if ((long)(now - action.endMs) >= 0) stopAction(RES_DONE);
}

// ============================================================================
// G. EXPLORATION MODES  (each tick is a tiny state machine step)
// ============================================================================
void printModeName(Mode m);
void startMapDump();

// ---- G0. Shared helpers -----------------------------------------------------
void emitEvent(const __FlashStringHelper *what) {
  Serial.print(F("EVT ")); Serial.println(what);
}

float distanceTo(float x, float y) { return sqrt(sq(x - pose.x) + sq(y - pose.y)); }
float bearingTo(float x, float y)  { return atan2(y - pose.y, x - pose.x) * RAD_TO_DEG; }

// Spin so the robot faces an absolute heading (deg).
void turnToHeading(float headingDeg) { startSpinDeg(wrapDeg(headingDeg - pose.th)); }

// Is the cell `cm` straight ahead still inside the grid (minus a margin)?
bool aheadInsideMap(float cm) {
  float a = pose.th * DEG_TO_RAD;
  int16_t cx = worldToCellX(pose.x + cm * cos(a)), cy = worldToCellY(pose.y + cm * sin(a));
  return cx >= MAP_EDGE_MARGIN_CELLS && cy >= MAP_EDGE_MARGIN_CELLS &&
         cx < GRID_W - MAP_EDGE_MARGIN_CELLS && cy < GRID_H - MAP_EDGE_MARGIN_CELLS;
}

// Forward clear for at least `extraCm` beyond the stop distance?
bool frontClear(int16_t extraCm) { return fwd.n == 0 || fwd.cleanCm >= prof.stopDistCm + extraCm; }

float driveChunkCm() { return cmPerSecAt(prof.cruisePwm) * DRIVE_CHUNK_MS / 1000.0; }

// Cached scan summary recent enough to skip a new pan?
bool summaryFresh() { return summary.valid && millis() - summary.timeMs < SUMMARY_MAX_AGE_MS; }

// A pan finished since the last check? (consumes the latch)
bool takePanResult() {
  if (!pan.finished) return false;
  pan.finished = false;
  return true;
}

// Leave the current mode cleanly, report why, and send a fresh map.
void finishMode(const __FlashStringHelper *why) {
  stopAction(RES_ABORTED);
  pan.active = false;
  Serial.print(F("EVT MODE_DONE reason=")); Serial.println(why);
  mode = MODE_IDLE; sub = 0;
  startMapDump();
}

void enterMode(Mode m) {
  stopAction(RES_ABORTED);
  pan.active = false; pan.finished = false;
  memset(&mv, 0, sizeof(mv));
  scanner.manualHold = false;                         // leave any P <angle> hold
  mv.turnSign = 1;
  mv.lastDumpMs = millis();
  mv.startX = pose.x; mv.startY = pose.y; mv.startOdom = pose.odomCm;
  mode = m; sub = 0;
  action.result = RES_NONE;
  Serial.print(F("EVT MODE_START mode=")); printModeName(m); Serial.println();
}

// ---- G1. LAWN-MOWER (boustrophedon, adaptive lane width) -------------------
// Drive a lane until blocked or at the map edge, pan, pick a lane width from
// how far the sensor can see sideways, U-turn by lane width, repeat.
enum { L_START, L_PAN0, L_DRIVE, L_END_PAN, L_TURN1, L_SHIFT, L_TURN2 };

int16_t adaptiveLaneWidth() {
  int16_t side = (mv.turnSign > 0) ? summary.left : summary.right;
  int16_t reach = min(side, MAP_MAX_RANGE_CM);
  return constrain((int16_t)(reach * LANE_WIDTH_FRACTION), LANE_MIN_CM, LANE_MAX_CM);
}

void tickLawn() {
  switch (sub) {
    case L_START:                                   // reuse a fresh cached summary
      if (summaryFresh()) { mv.startOdom = pose.odomCm; sub = L_DRIVE; }
      else { startPan(false); sub = L_PAN0; }
      break;
    case L_PAN0:  if (takePanResult()) { mv.startOdom = pose.odomCm; sub = L_DRIVE; } break;
    case L_DRIVE:
      if (!actionIdle()) break;
      if (action.result == RES_BLOCKED || !frontClear(10) || !aheadInsideMap(driveChunkCm() + CELL_CM)) {
        if (pose.odomCm - mv.startOdom < CELL_CM) mv.fails++;    // lane of length ~0
        if (mv.fails >= LANE_MAX_FAILS) { finishMode(F("LAWN_COMPLETE")); break; }
        startPan(false); sub = L_END_PAN;
      } else {
        startDriveCm(driveChunkCm());
      }
      break;
    case L_END_PAN:
      if (!takePanResult()) break;
      mv.laneWidthCm = adaptiveLaneWidth();
      Serial.print(F("EVT LANE_WIDTH cm=")); Serial.println(mv.laneWidthCm);
      startSpinDeg(90 * mv.turnSign); sub = L_TURN1;
      break;
    case L_TURN1: if (actionIdle()) { startDriveCm(mv.laneWidthCm); sub = L_SHIFT; } break;
    case L_SHIFT:
      if (!actionIdle()) break;
      if (action.result == RES_BLOCKED) mv.fails++; else mv.fails = 0;
      startSpinDeg(90 * mv.turnSign); sub = L_TURN2;
      break;
    case L_TURN2:
      if (!actionIdle()) break;
      mv.turnSign = -mv.turnSign;                 // next U-turn the other way
      mv.startOdom = pose.odomCm;
      action.result = RES_NONE; sub = L_DRIVE;
      break;
  }
}

// ---- G2. WALL-FOLLOW (P-controller on side distance) -----------------------
enum { W_START, W_PAN, W_FOLLOW, W_TURN };

// Steering correction toward (+) or away from (-) the wall, in PWM.
int16_t wallCorrection(unsigned long now) {
  SideCache &s = (WALL_SIDE < 0) ? sideRight : sideLeft;
  if (now - s.timeMs > SIDE_MAX_AGE_MS) return 0;              // stale: go straight
  if (s.cm > WALL_LOST_CM) return WALL_MAX_CORR_PWM;           // lost: curve in
  int16_t c = (int16_t)(WALL_KP * (s.cm - WALL_TARGET_CM));
  return constrain(c, -WALL_MAX_CORR_PWM, WALL_MAX_CORR_PWM);
}

void tickWall(unsigned long now) {
  switch (sub) {
    case W_START: startPan(false); sub = W_PAN; break;
    case W_PAN:   if (takePanResult()) { mv.startOdom = pose.odomCm; sub = W_FOLLOW; } break;
    case W_FOLLOW:
      if (pose.odomCm - mv.startOdom > WALL_MIN_LOOP_CM && distanceTo(mv.startX, mv.startY) < LOOP_CLOSE_CM) {
        finishMode(F("WALL_LOOP_CLOSED")); break;
      }
      if (action.result == RES_BLOCKED || !frontClear(5)) {
        stopAction(RES_NONE);
        startSpinDeg(-WALL_SIDE * 90.0);             // turn away from the wall
        sub = W_TURN; break;
      }
      if (now - mv.timerMs >= WALL_CONTROL_MS) {
        mv.timerMs = now;
        int16_t c = wallCorrection(now), base = prof.cruisePwm;
        startArc(base - WALL_SIDE * c, base + WALL_SIDE * c, WALL_CONTROL_MS * 2);
      }
      break;
    case W_TURN: if (actionIdle()) { action.result = RES_NONE; sub = W_FOLLOW; } break;
  }
}

// ---- G3. FRONTIER (nearest FREE cell bordering UNKNOWN, travel-cost aware) -
enum { F_START, F_PAN, F_SEARCH, F_TURN, F_DRIVE };

bool isFrontier(int16_t cx, int16_t cy) {
  if (getCell(cx, cy) != CELL_FREE) return false;
  const int8_t d[4][2] = {{1,0},{-1,0},{0,1},{0,-1}};
  for (uint8_t k = 0; k < 4; k++) {
    int16_t nx = cx + d[k][0], ny = cy + d[k][1];
    if (inGrid(nx, ny) && getCell(nx, ny) == CELL_UNKNOWN) return true;
  }
  return false;
}

// Cost in tenths of a cell: octile distance + a penalty for turning.
int32_t frontierCost(int16_t cx, int16_t cy, int16_t rx, int16_t ry) {
  int16_t ax = abs(cx - rx), ay = abs(cy - ry);
  int32_t dist = (int32_t)max(ax, ay) * 10 + (int32_t)min(ax, ay) * 4;
  float turn = fabs(wrapDeg(bearingTo(cellCenterX(cx), cellCenterY(cy)) - pose.th));
  return dist + (int32_t)(turn / 10.0) * TURN_COST_PER_10DEG * 10;
}

void beginFrontierSearch() { mv.searchRow = 0; mv.bestCost = INT32_MAX; sub = F_SEARCH; }

// Scans FRONTIER_ROWS_PER_TICK rows per call so the loop never stalls.
// Returns true when the whole grid has been searched.
bool stepFrontierSearch() {
  int16_t rx = worldToCellX(pose.x), ry = worldToCellY(pose.y);
  for (uint8_t n = 0; n < FRONTIER_ROWS_PER_TICK && mv.searchRow < GRID_H; n++, mv.searchRow++) {
    int16_t cy = mv.searchRow;
    if (cy < MAP_EDGE_MARGIN_CELLS || cy >= GRID_H - MAP_EDGE_MARGIN_CELLS) continue;
    for (int16_t cx = MAP_EDGE_MARGIN_CELLS; cx < GRID_W - MAP_EDGE_MARGIN_CELLS; cx++) {
      if (abs(cx - rx) < FRONTIER_MIN_CELLS && abs(cy - ry) < FRONTIER_MIN_CELLS) continue;
      if (!isFrontier(cx, cy)) continue;
      int32_t c = frontierCost(cx, cy, rx, ry);
      if (c < mv.bestCost) { mv.bestCost = c; mv.bestCx = cx; mv.bestCy = cy; }
    }
  }
  return mv.searchRow >= GRID_H;
}

void tickFrontier() {
  switch (sub) {
    case F_START: if (summaryFresh()) beginFrontierSearch(); else { startPan(false); sub = F_PAN; } break;
    case F_PAN:   if (takePanResult()) beginFrontierSearch(); break;
    case F_SEARCH:
      if (!stepFrontierSearch()) break;
      if (mv.bestCost == INT32_MAX) { finishMode(F("NO_FRONTIERS_LEFT")); enterMode(MODE_HOME); break; }
      mv.targetX = cellCenterX(mv.bestCx); mv.targetY = cellCenterY(mv.bestCy);
      Serial.print(F("EVT FRONTIER cx=")); Serial.print(mv.bestCx);
      Serial.print(F(" cy=")); Serial.print(mv.bestCy);
      Serial.print(F(" cost=")); Serial.println(mv.bestCost);
      turnToHeading(bearingTo(mv.targetX, mv.targetY)); sub = F_TURN;
      break;
    case F_TURN:
      if (!actionIdle()) break;
      startDriveCm(min(distanceTo(mv.targetX, mv.targetY), (float)FRONTIER_MAX_LEG_CM));
      sub = F_DRIVE;
      break;
    case F_DRIVE:
      if (!actionIdle()) break;
      if (action.result == RES_BLOCKED) {
        if (++mv.fails >= MAX_MODE_FAILS) { finishMode(F("FRONTIER_STUCK")); break; }
        startPan(true); sub = F_PAN;                 // look around, then re-plan
      } else {
        mv.fails = 0;
        if (prof.panEachLeg) { startPan(true); sub = F_PAN; } else beginFrontierSearch();
      }
      break;
  }
}

// ---- G4. STOP-AND-SCAN (full pan, go toward the most open + novel bearing) -
enum { S_START, S_PAN, S_TURN, S_DRIVE };

// Bonus if the cell NOVELTY_PROBE_CM along this bearing is still UNKNOWN.
int16_t noveltyBonus(int8_t relDeg) {
  float a = (pose.th + relDeg) * DEG_TO_RAD;
  int16_t cx = worldToCellX(pose.x + NOVELTY_PROBE_CM * cos(a));
  int16_t cy = worldToCellY(pose.y + NOVELTY_PROBE_CM * sin(a));
  return (inGrid(cx, cy) && getCell(cx, cy) == CELL_UNKNOWN) ? NOVELTY_BONUS_CM : 0;
}

int8_t pickScanBearing(int16_t &openCm) {
  int16_t best = -1; int8_t bestDeg = 0; openCm = 0;
  for (uint8_t i = 0; i < SLOT_COUNT; i++) {
    int16_t open = min(openness(slotDist[i]), MAP_MAX_RANGE_CM);
    if (open < prof.stopDistCm + 15) continue;             // too tight to drive
    int16_t score = open + noveltyBonus(slotAngle(i));
    if (score > best) { best = score; bestDeg = slotAngle(i); openCm = open; }
  }
  return bestDeg;
}

void tickStopAndScan() {
  switch (sub) {
    case S_START: startPan(true); sub = S_PAN; break;
    case S_PAN: {
      if (!takePanResult()) break;
      int16_t openCm; int8_t deg = pickScanBearing(openCm);
      if (openCm == 0) {                                     // boxed in: turn around
        if (++mv.fails >= MAX_MODE_FAILS) { finishMode(F("SCAN_BOXED_IN")); break; }
        startSpinDeg(120); sub = S_DRIVE; break;
      }
      mv.fails = 0;
      mv.laneWidthCm = min((int16_t)SNS_STEP_CM, (int16_t)(openCm - prof.stopDistCm));
      startSpinDeg(deg); sub = S_TURN;
      break;
    }
    case S_TURN:  if (actionIdle()) { startDriveCm(mv.laneWidthCm); sub = S_DRIVE; } break;
    case S_DRIVE: if (actionIdle()) sub = S_START; break;
  }
}

// ---- G5. GO_HOME (turn-and-drive legs, pan + detour when blocked) ----------
enum { H_START, H_TURN, H_DRIVE, H_PAN, H_DETOUR_TURN, H_DETOUR_DRIVE, H_FACE };

void tickHome() {
  switch (sub) {
    case H_START:
      if (distanceTo(0, 0) <= HOME_TOLERANCE_CM) { turnToHeading(0); sub = H_FACE; break; }
      turnToHeading(bearingTo(0, 0)); sub = H_TURN;
      break;
    case H_TURN:
      if (!actionIdle()) break;
      startDriveCm(min(distanceTo(0, 0), (float)FRONTIER_MAX_LEG_CM)); sub = H_DRIVE;
      break;
    case H_DRIVE:
      if (!actionIdle()) break;
      if (action.result == RES_BLOCKED) {
        if (++mv.fails >= MAX_MODE_FAILS) { finishMode(F("HOME_UNREACHABLE")); break; }
        startPan(false); sub = H_PAN;
      } else sub = H_START;
      break;
    case H_PAN:          if (takePanResult()) { startSpinDeg(summary.bestDeg); sub = H_DETOUR_TURN; } break;
    case H_DETOUR_TURN:  if (actionIdle()) { startDriveCm(DETOUR_STEP_CM); sub = H_DETOUR_DRIVE; } break;
    case H_DETOUR_DRIVE: if (actionIdle()) sub = H_START; break;
    case H_FACE:         if (actionIdle()) finishMode(F("HOME_REACHED")); break;
  }
}

// ---- G6. CALIBRATE (measure sensor noise, straight speed, spin rate) -------
// 1) robot still, facing a wall 1.1-2.5 m away: 10 readings -> noise stats
// 2) drives CAL_DRIVE_MS at CAL_PWM; wall distance before/after -> cm/s
// 3) spins CAL_SPIN_MS at CAL_PWM; YOU measure the angle -> deg/s
enum { C_START, C_NOISE, C_DRIVE, C_SETTLE, C_POST, C_SPIN, C_SPIN_WAIT };
enum { CS_START, CS_PRE, CS_DRIVE, CS_SETTLE, CS_POST };   // CAL_STRAIGHT
enum { CT_START, CT_SPIN };                                // CAL_TURN

void resetCalStats() { mv.calSum = 0; mv.calCount = 0; mv.calMin = 32767; mv.calMax = -1; }

// Pipeline hook: collect forward readings while the robot is still.
void calibrationOnReading(int8_t relDeg, int16_t cm) {
  bool collecting = (mode == MODE_CALIBRATE) ? (sub == C_NOISE || sub == C_POST)
                                             : (sub == CS_PRE || sub == CS_POST);
  if (!collecting || abs(relDeg) > FORWARD_CONE_DEG || cm < 0) return;
  mv.calSum += cm; mv.calCount++;
  mv.calMin = min(mv.calMin, cm); mv.calMax = max(mv.calMax, cm);
}

void tickCalibrate(unsigned long now) {
  switch (sub) {
    case C_START:
      Serial.println(F("CAL step=1 noise: keep robot still, facing a wall 110-250 cm away"));
      resetCalStats(); sub = C_NOISE;
      break;
    case C_NOISE: {
      if (mv.calCount < CAL_NOISE_SAMPLES) break;
      float mean = (float)mv.calSum / mv.calCount;
      Serial.print(F("CAL noise mean_cm=")); Serial.print(mean, 1);
      Serial.print(F(" min=")); Serial.print(mv.calMin);
      Serial.print(F(" max=")); Serial.println(mv.calMax);
      if (mean < CAL_MIN_WALL_CM || mean > CAL_MAX_WALL_CM) {
        Serial.println(F("CAL step=2 skipped: wall not 110-250 cm ahead"));
        sub = C_SPIN; break;
      }
      mv.calPreCm = mean;
      Serial.println(F("CAL step=2 straight run at CAL_PWM"));
      mv.calStartMs = now;
      startAction(ACT_DRIVE, CAL_PWM, CAL_PWM, CAL_DRIVE_MS);
      sub = C_DRIVE;
      break;
    }
    case C_DRIVE:
      if (!actionIdle()) break;
      mv.calStartMs = now - mv.calStartMs;            // reuse: elapsed drive ms
      mv.timerMs = now; sub = C_SETTLE;
      break;
    case C_SETTLE: if (now - mv.timerMs >= CAL_SETTLE_MS) { resetCalStats(); sub = C_POST; } break;
    case C_POST: {
      if (mv.calCount < CAL_NOISE_SAMPLES / 2) break;
      float post = (float)mv.calSum / mv.calCount;
      float cmps = (mv.calPreCm - post) * 1000.0 / max(mv.calStartMs, 1UL);
      Serial.print(F("CAL drive moved_cm=")); Serial.print(mv.calPreCm - post, 1);
      Serial.print(F(" ms=")); Serial.print(mv.calStartMs);
      Serial.print(F(" CM_PER_SEC_AT_CAL_PWM=")); Serial.println(cmps, 1);
      if (cmps > 1.0) { cmPerSecAtCal = cmps; Serial.println(F("CAL applied for this session; copy into the sketch")); }
      sub = C_SPIN;
      break;
    }
    case C_SPIN:
      Serial.println(F("CAL step=3 spin left at CAL_PWM: measure the angle turned"));
      startAction(ACT_SPIN, -CAL_PWM, CAL_PWM, CAL_SPIN_MS);
      sub = C_SPIN_WAIT;
      break;
    case C_SPIN_WAIT:
      if (!actionIdle()) break;
      Serial.print(F("CAL spin ms=")); Serial.print(CAL_SPIN_MS);
      Serial.println(F(" -> DEG_PER_SEC_TURN = measured_deg * 1000 / ms ; send SET_DPS <value>"));
      pose.x = pose.y = pose.th = 0;                  // re-home after test moves
      clearMap(); clearScanCache();
      Serial.println(F("CAL done: pose reset to (0,0,0), map cleared"));
      finishMode(F("CALIBRATE_DONE"));
      break;
  }
}

// ---- G6b. Quick Serial calibration tools ------------------------------------
// CAL_STRAIGHT <ms>: average CAL_READINGS forward distances, drive straight
//   at CAL_PWM for <ms> (timed with millis, safety guard still active),
//   settle, measure again, print before/after and the cm/s estimate.
// CAL_TURN <ms>: pivot left at CAL_PWM for <ms>; the student measures the
//   angle and computes DEG_PER_SEC_TURN = angle * 1000 / ms.
// TRIM <-20..20>: handled in handleCommand(); balances left/right PWM.
uint16_t calBurstMs = CAL_DRIVE_MS;       // set by the command argument

void tickCalStraight(unsigned long now) {
  switch (sub) {
    case CS_START: resetCalStats(); sub = CS_PRE; break;
    case CS_PRE:
      if (mv.calCount < CAL_READINGS) break;
      mv.calPreCm = (float)mv.calSum / mv.calCount;
      Serial.print(F("CAL_STRAIGHT before_cm=")); Serial.println(mv.calPreCm, 1);
      mv.calStartMs = now;
      startAction(ACT_DRIVE, CAL_PWM, CAL_PWM, calBurstMs);
      sub = CS_DRIVE;
      break;
    case CS_DRIVE:
      if (!actionIdle()) break;
      if (action.result == RES_BLOCKED) Serial.println(F("CAL_STRAIGHT note=stopped_early_obstacle"));
      mv.calStartMs = now - mv.calStartMs;            // reuse: elapsed ms
      mv.timerMs = now; sub = CS_SETTLE;
      break;
    case CS_SETTLE: if (now - mv.timerMs >= CAL_SETTLE_MS) { resetCalStats(); sub = CS_POST; } break;
    case CS_POST: {
      if (mv.calCount < CAL_READINGS) break;
      float post = (float)mv.calSum / mv.calCount;
      float cmps = (mv.calPreCm - post) * 1000.0 / max(mv.calStartMs, 1UL);
      Serial.print(F("CAL_STRAIGHT after_cm=")); Serial.print(post, 1);
      Serial.print(F(" moved_cm=")); Serial.print(mv.calPreCm - post, 1);
      Serial.print(F(" ms=")); Serial.print(mv.calStartMs);
      Serial.print(F(" pwm=")); Serial.print(CAL_PWM);
      Serial.print(F(" cm_per_s=")); Serial.println(cmps, 1);
      Serial.println(F("CAL_STRAIGHT tip: if it curved, use TRIM; send SET_CMPS <cm_per_s> to apply"));
      finishMode(F("CAL_STRAIGHT_DONE"));
      break;
    }
  }
}

void tickCalTurn() {
  switch (sub) {
    case CT_START:
      startAction(ACT_SPIN, -CAL_PWM, CAL_PWM, calBurstMs);   // pivot left
      sub = CT_SPIN;
      break;
    case CT_SPIN:
      if (!actionIdle()) break;
      Serial.print(F("CAL_TURN ms=")); Serial.print(calBurstMs);
      Serial.print(F(" pwm=")); Serial.print(CAL_PWM);
      Serial.println(F(" -> measure angle; DEG_PER_SEC_TURN = angle*1000/ms ; send SET_DPS <value>"));
      finishMode(F("CAL_TURN_DONE"));
      break;
  }
}

// ---- G7. Decision dispatcher ------------------------------------------------
bool isExploring() { return mode == MODE_LAWN || mode == MODE_WALL || mode == MODE_FRONTIER || mode == MODE_SCAN; }

void serviceDecision(unsigned long now) {
  if (now - lastDecisionMs < DECISION_INTERVAL_MS) return;
  lastDecisionMs = now;
  if (battery.critical && mode != MODE_IDLE) { finishMode(F("BATTERY_CRITICAL")); return; }
  switch (mode) {
    case MODE_LAWN:      tickLawn(); break;
    case MODE_WALL:      tickWall(now); break;
    case MODE_FRONTIER:  tickFrontier(); break;
    case MODE_SCAN:      tickStopAndScan(); break;
    case MODE_HOME:      tickHome(); break;
    case MODE_CALIBRATE: tickCalibrate(now); break;
    case MODE_CAL_STRAIGHT: tickCalStraight(now); break;
    case MODE_CAL_TURN:  tickCalTurn(); break;
    default: break;
  }
  if (isExploring() && now - mv.lastDumpMs >= AUTO_DUMP_INTERVAL_MS) {   // periodic map
    mv.lastDumpMs = now;
    startMapDump();
  }
}

// ============================================================================
// H. SERIAL COMMANDS + OUTPUT
// ============================================================================
void printModeName(Mode m) {
  switch (m) {
    case MODE_LAWN:      Serial.print(F("LAWN")); break;
    case MODE_WALL:      Serial.print(F("WALL")); break;
    case MODE_FRONTIER:  Serial.print(F("FRONTIER")); break;
    case MODE_SCAN:      Serial.print(F("SCAN")); break;
    case MODE_HOME:      Serial.print(F("HOME")); break;
    case MODE_CALIBRATE: Serial.print(F("CALIBRATE")); break;
    case MODE_CAL_STRAIGHT: Serial.print(F("CAL_STRAIGHT")); break;
    case MODE_CAL_TURN:  Serial.print(F("CAL_TURN")); break;
    default:             Serial.print(F("IDLE")); break;
  }
}

int freeRam() {
  extern int __heap_start, *__brkval;
  int v;
  return (int)&v - (__brkval == 0 ? (int)&__heap_start : (int)__brkval);
}

// STATUS key=value line (one line, parsed by map_receiver.py).
void printStatus() {
  unsigned long now = millis();
  Serial.print(F("STATUS ms=")); Serial.print(now);
  Serial.print(F(" mode="));     printModeName(mode);
  Serial.print(F(" profile="));  Serial.print(profileId == PROFILE_SPEED ? F("speed") : F("quality"));
  Serial.print(F(" sub="));      Serial.print(sub);
  Serial.print(F(" x="));        Serial.print(pose.x, 1);
  Serial.print(F(" y="));        Serial.print(pose.y, 1);
  Serial.print(F(" th="));       Serial.print(pose.th, 1);
  Serial.print(F(" odo="));      Serial.print(pose.odomCm, 0);
  Serial.print(F(" front="));    Serial.print(fwd.cleanCm);
  Serial.print(F(" fage="));     Serial.print(now - fwd.timeMs);
  Serial.print(F(" bat="));      Serial.print(battery.volts, 2);
  Serial.print(F(" pwmL="));     Serial.print(motorOut.left);
  Serial.print(F(" pwmR="));     Serial.print(motorOut.right);
  Serial.print(F(" trim="));     Serial.print(motorTrim);
  Serial.print(F(" reads="));    Serial.print(sensor.totalReadings);
  Serial.print(F(" ram="));      Serial.println(freeRam());
}

// Map dump: header now, then one ROW per loop when the TX buffer has room,
// so a 40-row dump never blocks the safety loop.
void startMapDump() {
  if (dump.active) return;
  dump.active = true; dump.row = 0; dump.chk = 0; dump.seq++;
  Serial.print(F("MAP_BEGIN w=")); Serial.print(GRID_W);
  Serial.print(F(" h="));    Serial.print(GRID_H);
  Serial.print(F(" cell=")); Serial.print(CELL_CM);
  Serial.print(F(" ox="));   Serial.print(GRID_ORIGIN_X);
  Serial.print(F(" oy="));   Serial.print(GRID_ORIGIN_Y);
  Serial.print(F(" rx="));   Serial.print(worldToCellX(pose.x));
  Serial.print(F(" ry="));   Serial.print(worldToCellY(pose.y));
  Serial.print(F(" th="));   Serial.print(pose.th, 1);
  Serial.print(F(" seq="));  Serial.println(dump.seq);
}

char cellChar(uint8_t c) {
  switch (c) { case CELL_FREE: return '.'; case CELL_OCC_WEAK: return 'o';
               case CELL_OCC_STRONG: return '#'; default: return '?'; }
}

void serviceMapDump() {
  if (!dump.active) return;
  const int need = min(GRID_W + 10, SERIAL_TX_BUFFER_SIZE - 1);
  if (Serial.availableForWrite() < need) return;
  int16_t cy = GRID_H - 1 - dump.row;          // row 0 = top = max y (north)
  char line[GRID_W];
  for (uint8_t cx = 0; cx < GRID_W; cx++) { line[cx] = cellChar(getCell(cx, cy)); dump.chk += (uint8_t)line[cx]; }
  Serial.print(F("ROW ")); Serial.print(dump.row); Serial.print(' ');
  Serial.write((const uint8_t *)line, GRID_W); Serial.println();
  if (++dump.row >= GRID_H) {
    dump.active = false;
    Serial.print(F("MAP_END seq=")); Serial.print(dump.seq);
    Serial.print(F(" rows="));       Serial.print(GRID_H);
    Serial.print(F(" chk="));        Serial.println(dump.chk);
  }
}

void printHelp() {
  Serial.println(F("HELP commands: START_MODE_LAWN|WALL|FRONTIER|SCAN (or _1.._4), SET_PROFILE_SPEED|QUALITY,"));
  Serial.println(F("HELP  STOP, DUMP_MAP, GO_HOME, CALIBRATE, REPORT_STATUS, FORCE_PAN,"));
  Serial.println(F("HELP  CAL_STRAIGHT <ms>, CAL_TURN <ms>, TRIM <-20..20>, P <angle -90..90>,"));
  Serial.println(F("HELP  CLEAR_MAP, RESET_POSE, SET_CMPS <cm/s>, SET_DPS <deg/s>, HELP"));
}

void setProfile(ProfileId id) {
  profileId = id;
  prof = (id == PROFILE_SPEED) ? PROFILE_SPEED_PARAMS : PROFILE_QUALITY_PARAMS;
}

// Start a mode unless the battery says no.
void requestMode(Mode m) {
  if (battery.critical) { Serial.println(F("ERR BATTERY_CRITICAL")); return; }
  enterMode(m);
}

bool cmdIs(const char *cmd, const char *pgmName) { return strcmp_P(cmd, pgmName) == 0; }
bool cmdStarts(const char *cmd, const char *pgmName) { return strncmp_P(cmd, pgmName, strlen_P(pgmName)) == 0; }

// CAL_STRAIGHT / CAL_TURN: parse "<ms>" (default CAL_DRIVE_MS / CAL_SPIN_MS).
void startCalBurst(Mode m, const char *arg, uint16_t defMs) {
  long ms = atol(arg);
  calBurstMs = (ms <= 0) ? defMs : (uint16_t)constrain(ms, (long)CAL_BURST_MIN_MS, (long)CAL_BURST_MAX_MS);
  requestMode(m);
}

// TRIM <-20..20>
void setTrim(const char *arg) {
  motorTrim = (int8_t)constrain(atoi(arg), -MOTOR_TRIM_LIMIT, MOTOR_TRIM_LIMIT);
  Serial.print(F("TRIM now=")); Serial.print(motorTrim);
  Serial.println(F(" (+ = more left power). Copy to MOTOR_TRIM_DEFAULT to keep it."));
}

// P <angle>: point the sensor (robot-relative -90..90) and report one reading.
// Only while IDLE; P 0 (or any mode start) returns to normal scanning.
void pointSensor(const char *arg) {
  if (mode != MODE_IDLE) { Serial.println(F("ERR P_ONLY_WHEN_IDLE (send STOP first)")); return; }
  int8_t a = (int8_t)constrain(atoi(arg), PAN_MIN_DEG, PAN_MAX_DEG);
  scanner.manualHold = (a != 0);
  scanner.manualDeg = a;
  scanner.reportNext = true;
  Serial.print(F("SERVO angle=")); Serial.print(a);
  Serial.print(F(" servo_cmd=")); Serial.println(constrain(SERVO_CENTER_DEG + SERVO_DIR * a + SERVO_TRIM_DEG, 0, 180));
}

// Execute one complete, upper-cased command line.
void handleCommand(char *c) {
  bool ok = true;
  if      (cmdIs(c, PSTR("START_MODE_LAWN"))     || cmdIs(c, PSTR("START_MODE_1"))) requestMode(MODE_LAWN);
  else if (cmdIs(c, PSTR("START_MODE_WALL"))     || cmdIs(c, PSTR("START_MODE_2"))) requestMode(MODE_WALL);
  else if (cmdIs(c, PSTR("START_MODE_FRONTIER")) || cmdIs(c, PSTR("START_MODE_3"))) requestMode(MODE_FRONTIER);
  else if (cmdIs(c, PSTR("START_MODE_SCAN"))     || cmdIs(c, PSTR("START_MODE_4"))) requestMode(MODE_SCAN);
  else if (cmdIs(c, PSTR("SET_PROFILE_SPEED")))   setProfile(PROFILE_SPEED);
  else if (cmdIs(c, PSTR("SET_PROFILE_QUALITY"))) setProfile(PROFILE_QUALITY);
  else if (cmdIs(c, PSTR("STOP")))           { enterMode(MODE_IDLE); }   // motors off, mode IDLE
  else if (cmdIs(c, PSTR("DUMP_MAP")))       startMapDump();
  else if (cmdIs(c, PSTR("GO_HOME")))        requestMode(MODE_HOME);
  else if (cmdIs(c, PSTR("CALIBRATE")))      requestMode(MODE_CALIBRATE);
  else if (cmdStarts(c, PSTR("CAL_STRAIGHT"))) startCalBurst(MODE_CAL_STRAIGHT, c + 12, CAL_DRIVE_MS);
  else if (cmdStarts(c, PSTR("CAL_TURN")))   startCalBurst(MODE_CAL_TURN, c + 8, CAL_SPIN_MS);
  else if (cmdStarts(c, PSTR("TRIM ")))      setTrim(c + 5);
  else if (cmdStarts(c, PSTR("P ")))         pointSensor(c + 2);
  else if (cmdIs(c, PSTR("REPORT_STATUS")))  printStatus();
  else if (cmdIs(c, PSTR("FORCE_PAN")))      startPan(true);
  else if (cmdIs(c, PSTR("CLEAR_MAP")))      { clearMap(); clearScanCache(); }
  else if (cmdIs(c, PSTR("RESET_POSE")))     { pose.x = pose.y = pose.th = 0; }
  else if (cmdStarts(c, PSTR("SET_CMPS ")))  cmPerSecAtCal = max(atof(c + 9), 1.0);
  else if (cmdStarts(c, PSTR("SET_DPS ")))   degPerSecAtCal = max(atof(c + 8), 1.0);
  else if (cmdIs(c, PSTR("HELP")))           printHelp();
  else ok = false;
  Serial.print(ok ? F("OK ") : F("ERR UNKNOWN_CMD ")); Serial.println(c);
}

// Non-blocking line reader: consume whatever bytes are waiting, act on '\n'.
void serviceSerialInput() {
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

void serviceStatusOutput(unsigned long now) {
  if (now - lastStatusMs < STATUS_INTERVAL_MS) return;
  lastStatusMs = now;
  printStatus();
}

void serviceBattery(unsigned long now) {
  if (now - lastBatteryMs < BATTERY_INTERVAL_MS) return;
  lastBatteryMs = now;
  bool wasLow = battery.low, wasCrit = battery.critical;
  battery.volts += BATTERY_EMA_ALPHA * (readBatteryVoltsRaw() - battery.volts);
  classifyBattery();
  if (battery.low && !wasLow)       emitEvent(F("BATTERY_LOW"));
  if (battery.critical && !wasCrit) emitEvent(F("BATTERY_CRITICAL"));
}

// LED: solid = idle, blink = a mode is running.
void serviceStatusLed(unsigned long now) {
  if (mode == MODE_IDLE) { digitalWrite(PIN_STATUS_LED, HIGH); return; }
  if (now - lastLedMs >= LED_BLINK_MS) { lastLedMs = now; digitalWrite(PIN_STATUS_LED, !digitalRead(PIN_STATUS_LED)); }
}

// ============================================================================
// I. setup() / loop()
// ============================================================================
void printDiagnostics() {
  Serial.println(F("DIAG ==== house_mapper " FIRMWARE_VERSION " ===="));
  Serial.print(F("DIAG grid=")); Serial.print(GRID_W); Serial.print('x'); Serial.print(GRID_H);
  Serial.print(F(" cell_cm=")); Serial.print(CELL_CM);
  Serial.print(F(" grid_bytes=")); Serial.print(GRID_BYTES);
  Serial.print(F(" free_ram=")); Serial.println(freeRam());
  Serial.print(F("DIAG pins L(pwm,in1,in2)=")); Serial.print(PIN_LEFT_PWM); Serial.print(',');
  Serial.print(PIN_LEFT_IN1); Serial.print(','); Serial.print(PIN_LEFT_IN2);
  Serial.print(F(" R=")); Serial.print(PIN_RIGHT_PWM); Serial.print(','); Serial.print(PIN_RIGHT_IN1);
  Serial.print(','); Serial.print(PIN_RIGHT_IN2);
  Serial.print(F(" servo=")); Serial.print(PIN_SERVO);
  Serial.print(F(" trig=")); Serial.print(PIN_US_TRIG);
  Serial.print(F(" echo=")); Serial.println(PIN_US_ECHO);
  Serial.print(F("DIAG cal_pwm=")); Serial.print(CAL_PWM);
  Serial.print(F(" cm_per_s=")); Serial.print(cmPerSecAtCal, 1);
  Serial.print(F(" deg_per_s=")); Serial.println(degPerSecAtCal, 1);
  Serial.print(F("DIAG profile=")); Serial.print(profileId == PROFILE_SPEED ? F("speed") : F("quality"));
  Serial.print(F(" samples=")); Serial.print(prof.samplesPerAngle);
  Serial.print(F(" pan_step=")); Serial.print(prof.panStepDeg);
  Serial.print(F(" safety_ms=")); Serial.println(prof.safetyIntervalMs);
  Serial.print(F("DIAG battery_v=")); Serial.print(battery.volts, 2);
  Serial.println(battery.absent ? F(" (no pack - USB only, motors will not move)")
               : battery.critical ? F(" CRITICAL") : battery.low ? F(" LOW") : F(" ok"));
  Serial.print(F("DIAG sensor_front_cm=")); Serial.print(fwd.cleanCm);
  Serial.print(F(" readings=")); Serial.println(sensor.totalReadings);
  Serial.print(F("DIAG pose x=0 y=0 th=0 (home)  mode=")); printModeName(mode); Serial.println();
  printHelp();
}

// Boot-only: pump the real pipeline until WARMUP_READINGS readings arrive
// (bounded by a 3 s timeout so a dead sensor cannot hang boot).
void warmUpSensor() {
  unsigned long t0 = millis();
  while (sensor.totalReadings < WARMUP_READINGS && millis() - t0 < 3000) serviceSensorPipeline(millis());
  if (sensor.totalReadings < WARMUP_READINGS) emitEvent(F("SENSOR_WARMUP_TIMEOUT check TRIG/ECHO wiring"));
}

void setup() {
  initMotorsSafe();                                   // 1. motors off before anything else
  Serial.begin(SERIAL_BAUD);
  pinMode(PIN_STATUS_LED, OUTPUT);
  pinMode(PIN_US_TRIG, OUTPUT); digitalWrite(PIN_US_TRIG, LOW);
  pinMode(PIN_US_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_US_ECHO), echoISR, CHANGE);

  panServo.attach(PIN_SERVO, SERVO_MIN_US, SERVO_MAX_US);   // 2. servo to 0 deg (forward)
  scanner.currentDeg = PAN_MAX_DEG;                   // unknown start -> assume worst travel
  centerServo();
  while (!servoSettled()) { }                         // boot-only, bounded (~210 ms)
  // No position feedback exists on a hobby servo: "confirmed" = commanded to
  // 0 deg AND the full worst-case travel + settle time has elapsed.
  Serial.print(F("SERVO centered: confirmed at 0 deg (straight ahead, servo_cmd="));
  Serial.print(SERVO_CENTER_DEG + SERVO_TRIM_DEG); Serial.println(F(")"));

  pose.x = pose.y = pose.th = 0; pose.odomCm = 0;     // 3. home pose (0,0,0)
  pose.lastMs = millis();
  Serial.println(F("HOME SET"));                      // exact line required by spec
  clearMap(); clearScanCache();
  setProfile(PROFILE_SPEED);

  float sum = 0;                                      // 4. battery check (8-sample mean)
  for (uint8_t i = 0; i < 8; i++) sum += readBatteryVoltsRaw();
  battery.volts = sum / 8; classifyBattery();

  warmUpSensor();                                     // 5. sensor warm-up via pipeline
  printDiagnostics();                                 // 6. full diagnostic print
  Serial.println(F("READY"));
}

// Every call returns in well under a few milliseconds: each service checks
// its own millis() timer and does at most one small step.
void loop() {
  unsigned long now = millis();
  serviceSerialInput();         // commands in
  serviceBattery(now);          // health check (1 Hz)
  serviceSensorPipeline(now);   // RAW -> CLEAN -> FILTER -> PROCESS -> POSE -> MAP
  servicePose(now);             // keep dead reckoning current between readings
  serviceSafety(now);           // forward guard: stop / slow / pause
  serviceDecision(now);         // exploration brain (20 Hz)
  serviceMotion(now);           // end timed actions
  serviceMapDump();             // stream one map row if TX has room
  serviceStatusOutput(now);     // STATUS line (1 Hz)
  serviceStatusLed(now);
}
