/*
  102b Trash Cart - MAIN PROGRAM (cart + trapdoor, encoder version)
  MEC ENG 102B, Group 24
  Board: ESP32 DevKitC V4 (Arduino IDE, ESP32 board package 3.x)
  Fallback if the encoder fails: Trash_Cart_Timed.ino (same pins, position by travel time).

  What it does:
    CLOSING_AT_START    -> after power-up, close the flap (pot control)
    HOMING              -> drive slowly toward the home switch, zero the encoder
    CALIBRATING_TO_FAR  -> drive home -> far switch, measure FAR_COUNTS
    CALIBRATING_TO_HOME -> drive back onto the home switch, zero the encoder
    IDLE                -> wait at home for a bin command (1, 2 or 3)
    MOVING_TO_BIN       -> position + velocity control to the bin
    OPENING_FLAP        -> pay the cord out until the pot reads "open"
    DUMPING             -> flap open, wait while the trash falls out (timer)
    CLOSING_FLAP        -> wind the cord in until the pot reads "closed" (or the flap lies on its stop)
    RETURNING_HOME      -> drive back until the home switch is pressed, zero the encoder, print "Bin n done"
    FAULT               -> motors off; wait for the reset button (or r)

  Real sensors used for the events:
    - Home / far limit switch (Omron D2F-01L, wired NC, INPUT_PULLUP)  digital, EXTERNAL interrupt
    - Motor encoder           (JGB37-520 Hall encoder, A / B)           EXTERNAL interrupts, position + speed
    - Flap potentiometer      (TT P160 on the hinge, ADC1 pin 35)       analog
    - Reset button            (push button to GND, INPUT_PULLUP)        digital, EXTERNAL interrupt
    - Bin command             (Serial: 1, 2 or 3, typed or sent by the camera PC)

  Control:
    CART: cascaded control on the encoder, 100 Hz from the hardware timer.
      POSITION LOOP -> speed set-point: trapezoid profile (speed up, cruise at V_MAX, brake with DECEL).
      VELOCITY LOOP: duty = DUTY_ZERO + |v| / COUNTS_PER_DUTY (measured: about 33 counts/s per duty point
        above 139) + PI on the speed error, plus a start kick against static friction.
      Every move onto a switch creeps the last SWITCH_SLOW_COUNTS and keeps creeping until the switch is
      really pressed (the encoder drifts from motor PWM noise). Home = count 0, far = FAR_COUNTS (re-measured).
    FLAP: P controller on the pot with a minimum duty. It also detects that the flap lies on its stop
      (re-learns POT_CLOSED, the pot slips a little in its holder) and times every move (2nd measurement).

  Serial Monitor: 115200 baud, line ending "Newline". Type h for the menu.

  Course structure:
    STATE MACHINE: switch-case in loop().
    INTERRUPTS (set up in setup()): hardware TIMER 1 kHz (onTickTimer), EXTERNAL interrupts on the encoder,
      the limit switches and the reset button.
    EVENT CHECKERS: functions check...()      SERVICES: functions service...()
*/

// ---------------- Pins ----------------
const int PIN_HOME_SWITCH = 18;   // Omron D2F wired NC: COM to GND, NC to pin -> HIGH = pressed (or wire broken)
const int PIN_FAR_SWITCH = 19;    // Omron D2F wired NC -> HIGH = pressed
const int PIN_RESET_BUTTON = 27;  // push button to GND -> LOW = pressed
const int PIN_POT = 35;           // flap pot wiper (ADC1, input-only pin)
const int PIN_ENC_A = 25;         // cart encoder A
const int PIN_ENC_B = 26;         // cart encoder B
const int PIN_CART_IN1 = 16;      // DRV8871 cart: PWM on IN1 = forward (away from home)
const int PIN_CART_IN2 = 17;
const int PIN_WINCH_IN1 = 32;     // DRV8871 winch: 32 = winch UP (flap closes)
const int PIN_WINCH_IN2 = 33;     //                33 = winch DOWN (flap opens)

// ---------------- Constants (measured on the cart 2026-11-29) ----------------
// cart position: encoder counts, 0 = home switch, + = away from home
long FAR_COUNTS_HARD = 30845;                      // home -> far (re-measured at every power-up)
const float BIN_FRACTION[4] = {0, 0.0, 0.5, 1.0};  // bin 1 = home, bin 2 = middle, bin 3 = far
const long BIN_OFFSET[4] = {0, 0, 0, 0};           // fine tuning in counts (+ = further from home)

// cart profile (counts/s, counts/s^2): duty 230 = about 3000 counts/s
const float V_MAX = 2400;    // cruise speed
const float V_MIN = 500;     // approach speed for the last part
const float V_HOME = 600;    // homing speed (1200 coasted over the home switch)
const float V_SWITCH = 600;  // approach speed onto a switch
const float ACCEL = 3000;    // speed-up (gentle: the belt slips in its clamps under hard pulls)
const float DECEL = 3000;    // slow-down toward the target
const long POS_TOL = 25;     // target reached within this many counts

// switch search and self-calibration
const long SWITCH_SLOW_COUNTS = 3000;  // creep the last 3000 counts before a switch (drift up to ~2600)
const long OVERRUN_COUNTS = 12000;     // switch still not found this far past where expected = FAULT
const bool CALIBRATE_AT_START = true;  // power-up: home -> far -> home, measure FAR_COUNTS
const float FAR_PLAUSIBLE = 0.15;      // a far count more than 15 % off FAR_COUNTS_HARD is ignored

// cart velocity loop (duty 0..255)
const float DUTY_ZERO = 139;                  // feed-forward: duty where the cart speed reaches zero
const float COUNTS_PER_DUTY = 33.0;           // feed-forward: counts/s per duty point above DUTY_ZERO
const float KP_V = 0.02;                      // duty per (count/s) of speed error
const float KI_V = 0.06;                      // duty per (count/s * s)
const float I_LIMIT = 40;                     // anti-windup: integral share at most +-40 duty
const int DUTY_KICK = 190;                    // at least this duty until the cart rolls (static friction)
const float ROLLING_SPEED = 250;              // counts/s: above this the cart counts as rolling
const int DUTY_MAX = 250;
const unsigned long STALL_TIME_MS = 600;      // duty >= DUTY_KICK but speed < ROLLING_SPEED this long = FAULT
const unsigned long MOVE_TIMEOUT_MS = 60000;  // any cart move longer than this = FAULT
const unsigned long SWITCH_DEBOUNCE_MS = 5;

// flap / winch (pot position control)
const int WINCH_OPEN_SIGN = -1;               // -1 = pin 33 pays the cord out (checked with the bring-up 'o')
const int POT_CLOSED = 1220;                  // closing target ('z' sets it live)
const int POT_OPEN = 2321;                    // flap open
const int WINCH_MAX_DUTY = 255;
const int WINCH_MIN_DUTY = 200;               // near closed the winch carries the whole flap: 90 stalled 15 deg open
const float FLAP_SLOW_ZONE = 0.10;            // slow down in the last 10 % before the target
const float FLAP_TOL = 0.015;                 // stop within 1.5 % of the travel (about 17 pot counts)
const float FLAP_CLOSED_OK = 0.10;            // the cart may drive when the flap is within 10 % of closed
const unsigned long FLAP_TIMEOUT_MS = 60000;  // closing took about 38 s
const unsigned long STALL_MS = 1500;          // winch on, pot moved less than STALL_COUNTS = stall
const int STALL_COUNTS = 12;
const unsigned long STALL_IGNORE_MS = 4000;   // closing: first the slack cord is wound up
const unsigned long OPEN_STALL_IGNORE_MS = 5000;  // opening: first the tension from closing is unwound
const int POT_RANGE_MARGIN = 400;                 // pot this far outside the range = wire off
const unsigned long DUMP_TIME_MS = 3000;          // flap stays open this long

// flap-on-its-stop detection while closing (the pot slips / has play in its holder)
const float STOP_ZONE = 0.15;        // only within 15 % of closed
const unsigned long STOP_MS = 1000;  // slow pot moved less than STOP_COUNTS in this time = on the stop
const int STOP_COUNTS = 8;
const float POT_SLOW_ALPHA = 0.05;   // extra low-pass for this check (time constant 0.2 s)
const int CLOSED_MARGIN = 23;        // new closing target = stop + 23 counts (toward open)
const int LEARN_LIMIT = 250;         // learned closed value may move at most this far from POT_CLOSED

// flap time check (2nd measurement): learned from full moves, used for moves with start error > 30 %
const float FLAP_TIME_FACTOR = 1.25;            // stop when the move takes 25 % longer than learned ...
const unsigned long FLAP_TIME_EXTRA_MS = 2000;  // ... plus 2 s
const float FLAP_TIME_LIMIT_POS = 0.30;         // closing stopped by time counts as closed only below 30 % open

// general
const int PWM_FREQ = 20000, PWM_BITS = 8;  // 20 kHz: above hearing
const int POT_SAMPLES = 64;                // no capacitor on pin 35: average + low-pass
const float POT_ALPHA = 0.3;
const uint32_t CONTROL_PERIOD_MS = 10;     // cart and flap loops at 100 Hz
const float DT = CONTROL_PERIOD_MS / 1000.0f;

// ---------------- States ----------------
enum State {
  CLOSING_AT_START,
  HOMING,
  CALIBRATING_TO_FAR,
  CALIBRATING_TO_HOME,
  IDLE,
  MOVING_TO_BIN,
  OPENING_FLAP,
  DUMPING,
  CLOSING_FLAP,
  RETURNING_HOME,
  FAULT
};
State state = CLOSING_AT_START;

// results of one 10 ms step of the cart / flap control loop (the event checkers read them)
enum CartResult { CART_MOVING, CART_AT_TARGET, CART_AT_SWITCH, CART_STALL, CART_OVERRUN, CART_WRONG_DIR, CART_TIMEOUT };
enum FlapResult { FLAP_MOVING, FLAP_DONE, FLAP_AT_STOP, FLAP_TIME_UP, FLAP_STALL, FLAP_BADPOT, FLAP_WRONG_WAY };

const char* stateName(State s) {
  switch (s) {
    case CLOSING_AT_START: return "CLOSING_AT_START";
    case HOMING: return "HOMING";
    case CALIBRATING_TO_FAR: return "CALIBRATING_TO_FAR";
    case CALIBRATING_TO_HOME: return "CALIBRATING_TO_HOME";
    case IDLE: return "IDLE";
    case MOVING_TO_BIN: return "MOVING_TO_BIN";
    case OPENING_FLAP: return "OPENING_FLAP";
    case DUMPING: return "DUMPING";
    case CLOSING_FLAP: return "CLOSING_FLAP";
    case RETURNING_HOME: return "RETURNING_HOME";
    case FAULT: return "FAULT (motors off, press reset or type r)";
  }
  return "?";
}

// ---------------- Variables ----------------
unsigned long stateStartMs = 0;
long farCounts = 0;          // home -> far in counts (hard-coded, then measured)
bool positionKnown = false;  // true once the cart has touched the home switch
int jobBin = 0;              // bin of the running job (0 = none / test move)
int requestedBin = 0;        // set by the bin-command event checker
bool calibrateRequested = false;
bool debugCart = false;
char cmd = 0;                         // command typed this loop (0 = none)
CartResult cartResult = CART_MOVING;  // result of this loop's cart control step
FlapResult flapResult = FLAP_MOVING;  // result of this loop's flap control step

// =====================================================================
//              INTERRUPTS: hardware timer + external pin interrupts
// =====================================================================
hw_timer_t* tickTimer = NULL;
volatile uint32_t tickMs = 0;       // +1 every ms (TIMER interrupt)
volatile bool controlTick = false;  // every CONTROL_PERIOD_MS: run the control loops
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;
volatile long encoderCount = 0;     // updated in the encoder interrupts
const int SW_PIN[2] = {PIN_HOME_SWITCH, PIN_FAR_SWITCH};
const char* SW_NAME[2] = {"home switch", "far switch"};
volatile bool swEdge[2] = {false, false};  // set by the switch interrupts
volatile uint32_t swEdgeMs[2] = {0, 0};
volatile bool resetEdge = false;           // set by the reset button interrupt
bool swPressed[2] = {false, false};        // debounced: true = pressed

// TIMER interrupt: every 1 ms
void ARDUINO_ISR_ATTR onTickTimer() {
  tickMs = tickMs + 1;
  if (tickMs % CONTROL_PERIOD_MS == 0) controlTick = true;
}

// EXTERNAL interrupts: encoder. A or B changed: compare A and B to get the direction
void ARDUINO_ISR_ATTR onEncoderA() {
  portENTER_CRITICAL_ISR(&encoderMux);
  if (digitalRead(PIN_ENC_A) == digitalRead(PIN_ENC_B))
    encoderCount = encoderCount + 1;
  else
    encoderCount = encoderCount - 1;
  portEXIT_CRITICAL_ISR(&encoderMux);
}
void ARDUINO_ISR_ATTR onEncoderB() {
  portENTER_CRITICAL_ISR(&encoderMux);
  if (digitalRead(PIN_ENC_A) != digitalRead(PIN_ENC_B))
    encoderCount = encoderCount + 1;
  else
    encoderCount = encoderCount - 1;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

// EXTERNAL interrupts: switches and button only set a flag; the event checkers debounce in loop()
void ARDUINO_ISR_ATTR onHomeSwitch() {
  swEdge[0] = true;
  swEdgeMs[0] = tickMs;
}
void ARDUINO_ISR_ATTR onFarSwitch() {
  swEdge[1] = true;
  swEdgeMs[1] = tickMs;
}
void ARDUINO_ISR_ATTR onResetButton() { resetEdge = true; }

uint32_t nowMs() { return tickMs; }
long readEncoder() {
  portENTER_CRITICAL(&encoderMux);
  long c = encoderCount;
  portEXIT_CRITICAL(&encoderMux);
  return c;
}
void setEncoder(long c) {
  portENTER_CRITICAL(&encoderMux);
  encoderCount = c;
  portEXIT_CRITICAL(&encoderMux);
}

// =====================================================================
//                          MOTOR CONTROL
// =====================================================================
// d > 0 forward (away from home), d < 0 back, 0 = COAST (both LOW): a loose IN wire then means "off"
void driveCart(int d) {
  if (d > 255) d = 255;
  if (d < -255) d = -255;
  if (d > 0) {
    ledcWrite(PIN_CART_IN1, d);
    ledcWrite(PIN_CART_IN2, 0);
  } else if (d < 0) {
    ledcWrite(PIN_CART_IN1, 0);
    ledcWrite(PIN_CART_IN2, -d);
  } else {
    ledcWrite(PIN_CART_IN1, 0);
    ledcWrite(PIN_CART_IN2, 0);
  }
}
// d > 0 = WINCH_OPEN_SIGN direction ..., 0 = COAST
void driveWinch(int d) {
  if (d > 0) {
    ledcWrite(PIN_WINCH_IN1, d);
    ledcWrite(PIN_WINCH_IN2, 0);
  } else if (d < 0) {
    ledcWrite(PIN_WINCH_IN1, 0);
    ledcWrite(PIN_WINCH_IN2, -d);
  } else {
    ledcWrite(PIN_WINCH_IN1, 0);
    ledcWrite(PIN_WINCH_IN2, 0);
  }
}

// ---------------- Cart: position profile + velocity PI ----------------
long targetCount = 0;       // where the move ends (or aims, for a switch move)
int moveSwitch = 0;         // 0 = position move, PIN_HOME_SWITCH / PIN_FAR_SWITCH = stop on that switch
bool velocityOnly = false;  // homing: constant speed toward the switch, no position target
float vRef = 0, vMeas = 0, iTerm = 0;
long lastCount = 0;
int lastDuty = 0;
uint32_t moveStartMs = 0, slowSinceMs = 0;
bool rolling = false;
int wrongDirTicks = 0;

bool atHome() { return swPressed[0]; }
bool atFar() { return swPressed[1]; }

// One 10 ms step of the cart control loop (called on the timer tick). Returns what happened.
CartResult cartControlStep() {
  long c = readEncoder();
  float v = (c - lastCount) / DT;
  lastCount = c;
  vMeas += 0.5f * (v - vMeas);  // light filter on the measured speed

  // switch reached?
  if (moveSwitch == PIN_HOME_SWITCH && atHome()) return CART_AT_SWITCH;
  if (moveSwitch == PIN_FAR_SWITCH && atFar()) return CART_AT_SWITCH;

  // ---- POSITION LOOP -> speed set-point
  float vTarget;
  long err = targetCount - c;
  if (velocityOnly) {
    vTarget = (moveSwitch == PIN_FAR_SWITCH) ? V_HOME : -V_HOME;
  } else if (moveSwitch != 0) {
    // switch move: slow down toward the expected switch, creep the last SWITCH_SLOW_COUNTS, creep on until the switch
    int dir = (moveSwitch == PIN_FAR_SWITCH) ? +1 : -1;
    float dist = dir * (float)err - SWITCH_SLOW_COUNTS;
    if (dist < 0) dist = 0;
    float mag = sqrtf(2.0f * DECEL * dist);
    if (mag > V_MAX) mag = V_MAX;
    if (mag < V_SWITCH) mag = V_SWITCH;
    vTarget = dir * mag;
  } else {
    // position move: trapezoid, v = fastest speed from which the cart can still stop at the target
    if (labs(err) <= POS_TOL) return CART_AT_TARGET;
    float vBrake = sqrtf(2.0f * DECEL * fabsf((float)err));
    float mag = vBrake < V_MAX ? vBrake : V_MAX;
    if (mag < V_MIN) mag = V_MIN;
    vTarget = (err > 0) ? mag : -mag;
  }
  // acceleration limit
  float dv = vTarget - vRef;
  float step = ACCEL * DT;
  if (dv > step) dv = step;
  if (dv < -step) dv = -step;
  vRef += dv;
  if (fabsf(vRef) < V_MIN && fabsf(vTarget) >= V_MIN) vRef = (vTarget > 0) ? V_MIN : -V_MIN;

  // ---- VELOCITY LOOP: feed-forward + PI + start kick
  float e = vRef - vMeas;
  iTerm += KI_V * e * DT;
  if (iTerm > I_LIMIT) iTerm = I_LIMIT;  // anti-windup
  if (iTerm < -I_LIMIT) iTerm = -I_LIMIT;
  float sgn = (vRef >= 0) ? 1.0f : -1.0f;
  float duty = sgn * (DUTY_ZERO + fabsf(vRef) / COUNTS_PER_DUTY) + KP_V * e + iTerm;
  if (fabsf(vMeas) > ROLLING_SPEED) rolling = true;
  if (!rolling && fabsf(duty) < DUTY_KICK) duty = sgn * DUTY_KICK;  // break static friction
  if (duty > DUTY_MAX) duty = DUTY_MAX;
  if (duty < -DUTY_MAX) duty = -DUTY_MAX;
  lastDuty = (int)duty;
  driveCart(lastDuty);

  if (debugCart && (nowMs() / 10) % 10 == 0) {
    Serial.print("   c ");
    Serial.print(c);
    Serial.print(" vRef ");
    Serial.print(vRef, 0);
    Serial.print(" v ");
    Serial.print(vMeas, 0);
    Serial.print(" duty ");
    Serial.println(lastDuty);
  }

  // ---- safety checks
  // wrong direction: the encoder runs against the command for 200 ms
  if (fabsf(vMeas) > ROLLING_SPEED * 2 && (vMeas > 0) != (vRef > 0)) {
    wrongDirTicks++;
    if (wrongDirTicks > 20) return CART_WRONG_DIR;
  } else {
    wrongDirTicks = 0;
  }
  // stall: high duty but the cart hardly moves
  if (abs(lastDuty) >= DUTY_KICK && fabsf(vMeas) < ROLLING_SPEED) {
    if (nowMs() - slowSinceMs > STALL_TIME_MS) return CART_STALL;
  } else {
    slowSinceMs = nowMs();
  }
  // switch not found far past where it should be
  if (moveSwitch == PIN_FAR_SWITCH && farCounts > 0 && c > farCounts + OVERRUN_COUNTS) return CART_OVERRUN;
  if (moveSwitch == PIN_HOME_SWITCH && positionKnown && c < -OVERRUN_COUNTS) return CART_OVERRUN;
  if (nowMs() - moveStartMs > MOVE_TIMEOUT_MS) return CART_TIMEOUT;
  return CART_MOVING;
}

// ---------------- Flap: pot (analog sensor) + P controller ----------------
int readPot() {  // average of POT_SAMPLES readings, 0..4095
  long sum = 0;
  for (int i = 0; i < POT_SAMPLES; i++) sum += analogRead(PIN_POT);
  return sum / POT_SAMPLES;
}

int potClosed = POT_CLOSED;  // used values: shifted when the flap is found on its stop
int potOpen = POT_OPEN;

float flapPos(int pot) {  // 0 = closed, 1 = open
  return (float)(pot - potClosed) / (float)(potOpen - potClosed);
}
bool potInRange(int pot) {
  int lo = min(potClosed, potOpen) - POT_RANGE_MARGIN;
  int hi = max(potClosed, potOpen) + POT_RANGE_MARGIN;
  return pot >= lo && pot <= hi;
}

int stallRefPot = 0;
uint32_t stallRefMs = 0, flapStartMs = 0;
float flapTarget = 0, lastFlapPos = 0, potFilt = 0, flapStartErr = 1;
bool potFiltStart = true;
float potSlow = 0, stopRefPot = 0;
uint32_t stopRefMs = 0;
bool inStopZone = false;
float flapMsPerUnit[2] = {0, 0};  // learned ms per 100 % travel: [0] closing, [1] opening (0 = not yet)

// time limit for the running flap move (0 = no time check yet)
uint32_t flapLimitMs() {
  int d = (flapTarget > 0.5f) ? 1 : 0;
  if (flapMsPerUnit[d] <= 0 || flapStartErr < FLAP_TIME_LIMIT_POS) return 0;
  return (uint32_t)(flapMsPerUnit[d] * flapStartErr * FLAP_TIME_FACTOR) + FLAP_TIME_EXTRA_MS;
}

// One 10 ms step of the flap control loop (called on the timer tick). Returns what happened.
FlapResult flapControlStep() {
  int raw = readPot();
  if (!potInRange(raw)) {
    driveWinch(0);
    return FLAP_BADPOT;
  }
  if (potFiltStart) {
    potFilt = raw;
    potSlow = raw;
    inStopZone = false;
    potFiltStart = false;
  } else {
    potFilt += POT_ALPHA * (raw - potFilt);
    potSlow += POT_SLOW_ALPHA * (raw - potSlow);
  }
  int pot = (int)(potFilt + 0.5f);
  float p = flapPos(pot);
  lastFlapPos = p;

  // ---- P controller with minimum duty and dead band
  float e = flapTarget - p;
  if (fabs(e) < FLAP_TOL) {
    driveWinch(0);
    return FLAP_DONE;
  }
  float k = fabs(e) / FLAP_SLOW_ZONE;
  if (k > 1) k = 1;
  int duty = WINCH_MIN_DUTY + (int)((WINCH_MAX_DUTY - WINCH_MIN_DUTY) * k);
  driveWinch((e > 0 ? WINCH_OPEN_SIGN : -WINCH_OPEN_SIGN) * duty);

  if (debugCart && (nowMs() / 10) % 10 == 0) {
    Serial.print("   flap raw ");
    Serial.print(raw);
    Serial.print(" filt ");
    Serial.print(pot);
    Serial.print(" err ");
    Serial.print(e, 3);
    Serial.print(" duty ");
    Serial.print((e > 0 ? WINCH_OPEN_SIGN : -WINCH_OPEN_SIGN) * duty);
    Serial.print(" | cart count ");
    Serial.println(readEncoder());
  }

  // ---- closing near closed: the flap lies on its stop when the slow-filtered pot stops moving
  if (flapTarget < 0.5f && p < STOP_ZONE) {
    if (!inStopZone || fabsf(potSlow - stopRefPot) > STOP_COUNTS) {
      inStopZone = true;
      stopRefPot = potSlow;
      stopRefMs = nowMs();
    } else if (nowMs() - stopRefMs > STOP_MS) {
      driveWinch(0);
      return FLAP_AT_STOP;
    }
  } else {
    inStopZone = false;
  }

  // ---- stall: winch on but the pot does not move (after the grace time)
  if (abs(pot - stallRefPot) > STALL_COUNTS) {
    stallRefPot = pot;
    stallRefMs = nowMs();
  }
  unsigned long ignoreMs = (flapTarget > 0.5f) ? OPEN_STALL_IGNORE_MS : STALL_IGNORE_MS;
  if (nowMs() - flapStartMs > ignoreMs && nowMs() - stallRefMs > STALL_MS) {
    driveWinch(0);
    return FLAP_STALL;
  }

  // ---- 2nd measurement: the move takes much longer than the learned time
  uint32_t lim = flapLimitMs();
  if (lim > 0 && nowMs() - flapStartMs > lim) {
    driveWinch(0);
    return FLAP_TIME_UP;
  }

  // ---- wrong way: the flap moved more than 10 % AWAY from its target since the start
  if (fabs(e) > flapStartErr + 0.10f) {
    driveWinch(0);
    return FLAP_WRONG_WAY;
  }
  return FLAP_MOVING;
}

// =====================================================================
//                         EVENT CHECKERS
// Each returns true when its event has just happened.
// =====================================================================

// EVENT CHECKER: a limit switch interrupt came in; 5 ms later read the pin once (debounce)
void checkSwitchEvents() {
  for (int i = 0; i < 2; i++) {
    if (swEdge[i] && nowMs() - swEdgeMs[i] >= SWITCH_DEBOUNCE_MS) {
      swEdge[i] = false;
      bool p = digitalRead(SW_PIN[i]) == HIGH;
      if (p != swPressed[i]) {
        swPressed[i] = p;
        Serial.print("[EVENT] ");
        Serial.print(SW_NAME[i]);
        Serial.print(p ? " PRESSED" : " released");
        Serial.print(" at count ");
        Serial.println(readEncoder());
      }
    }
  }
}

// EVENT CHECKER: reset button pressed (interrupt, 300 ms lock-out against bounce)
bool checkResetButton() {
  static uint32_t lastMs = 0;
  if (!resetEdge) return false;
  resetEdge = false;
  if (nowMs() - lastMs < 300 || digitalRead(PIN_RESET_BUTTON) != LOW) return false;
  lastMs = nowMs();
  return true;
}

// EVENT CHECKER: a command was typed (or sent by the camera PC); returns its first character, 0 = none
char checkSerial() {
  if (!Serial.available()) return 0;
  char c = Serial.read();
  unsigned long t = millis();
  while (millis() - t < 30) {  // throw away the rest of the line
    if (Serial.available()) {
      if (Serial.read() == '\n') break;
      t = millis();
    }
  }
  if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
  return (c == '\n' || c == '\r' || c == ' ') ? 0 : c;
}

// EVENT CHECKER: valid bin command (1, 2 or 3)
bool checkBinCommand() {
  if (cmd >= '1' && cmd <= '3') {
    requestedBin = cmd - '0';
    return true;
  }
  return false;
}

// EVENT CHECKER: the 10 ms control tick from the timer interrupt
bool checkControlTick() {
  if (!controlTick) return false;
  controlTick = false;
  return true;
}

// EVENT CHECKER: the cart reached the switch it was driving to
bool checkCartAtSwitch() { return cartResult == CART_AT_SWITCH; }

// EVENT CHECKER: the cart reached its target position (or its target switch)
bool checkCartAtTarget() { return cartResult == CART_AT_TARGET || cartResult == CART_AT_SWITCH; }

// EVENT CHECKER: cart fault (stall / switch not found / wrong direction / timeout)
bool checkCartFault() {
  return cartResult == CART_STALL || cartResult == CART_OVERRUN || cartResult == CART_WRONG_DIR ||
         cartResult == CART_TIMEOUT;
}

// EVENT CHECKER: the flap is closed (pot at the target, flap on its stop, or nearly closed and stalled / time up)
bool checkFlapClosed() {
  if (flapResult == FLAP_DONE || flapResult == FLAP_AT_STOP) return true;
  if (flapResult == FLAP_STALL && lastFlapPos < FLAP_CLOSED_OK) return true;
  if (flapResult == FLAP_TIME_UP && lastFlapPos < FLAP_TIME_LIMIT_POS) return true;
  return false;
}

// EVENT CHECKER: the flap is open (pot at the target, stalled nearly open, or the learned time is up)
bool checkFlapOpen() {
  if (flapResult == FLAP_DONE || flapResult == FLAP_TIME_UP) return true;
  if (flapResult == FLAP_STALL && lastFlapPos > 0.8f) return true;
  return false;
}

// EVENT CHECKER: flap fault (stall, pot out of range, wrong way, closing far too slow)
bool checkFlapFault() {
  return flapResult == FLAP_STALL || flapResult == FLAP_BADPOT || flapResult == FLAP_WRONG_WAY ||
         flapResult == FLAP_TIME_UP;
}

// EVENT CHECKER: dump time is over
bool checkDumpTimeOver() { return nowMs() - stateStartMs >= DUMP_TIME_MS; }

// EVENT CHECKER: a flap move took too long
bool checkFlapTimeout() { return nowMs() - stateStartMs > FLAP_TIMEOUT_MS; }

// =====================================================================
//                            SERVICES
// =====================================================================

void changeState(State s) {
  Serial.print("--> State: ");
  Serial.println(stateName(s));
  state = s;
  stateStartMs = nowMs();
}

// SERVICE: both motors off (coast)
void serviceStopAll() {
  driveCart(0);
  driveWinch(0);
}

// SERVICE: stop the cart on a switch / target: brake 250 ms (both inputs HIGH), then loop() lets it coast
const uint32_t BRAKE_MS = 250;
bool braking = false;
uint32_t brakeStartMs = 0;
void serviceStopCart() {
  ledcWrite(PIN_CART_IN1, 255);
  ledcWrite(PIN_CART_IN2, 255);
  braking = true;
  brakeStartMs = tickMs;
}

// SERVICE: go to FAULT, motors off ("!!" lines are also read by the camera PC)
void serviceEnterFault(const char* reason) {
  serviceStopAll();
  Serial.print("!! FAULT - ");
  Serial.println(reason);
  Serial.println("   press the RESET button (or type r) to close the flap and home again");
  jobBin = 0;
  changeState(FAULT);
}

// SERVICE: start a cart move to a count, or to a switch (sw = switch pin), then go to state s
void serviceStartMove(long target, int sw, bool velOnly, State s) {
  targetCount = target;
  moveSwitch = sw;
  velocityOnly = velOnly;
  vRef = 0;
  iTerm = 0;
  lastCount = readEncoder();
  vMeas = 0;
  lastDuty = 0;
  moveStartMs = nowMs();
  slowSinceMs = nowMs();
  rolling = false;
  wrongDirTicks = 0;
  Serial.print("SERVICE: cart move from ");
  Serial.print(lastCount);
  Serial.print(" to ");
  if (velOnly) {
    Serial.println(sw == PIN_HOME_SWITCH ? "the home switch (slow)" : "the far switch (slow)");
  } else {
    Serial.print(target);
    Serial.println(sw ? " (stops on the switch)" : "");
  }
  changeState(s);
}

// SERVICE: drive slowly toward home (position unknown)
void serviceStartHoming() { serviceStartMove(0, PIN_HOME_SWITCH, true, HOMING); }

// SERVICE: calibration run home -> far (fast profile, creeps the last part; slow if FAR_COUNTS is unknown)
void serviceStartCalibration() {
  if (farCounts > 0)
    serviceStartMove(farCounts, PIN_FAR_SWITCH, false, CALIBRATING_TO_FAR);
  else
    serviceStartMove(0, PIN_FAR_SWITCH, true, CALIBRATING_TO_FAR);
}

// SERVICE: drive back onto the home switch after a dump
void serviceStartReturnHome() {
  Serial.print("SERVICE: bin ");
  Serial.print(jobBin);
  Serial.println(" emptied - driving back home");
  serviceStartMove(0, PIN_HOME_SWITCH, false, RETURNING_HOME);
}

// SERVICE: the cart is on the home switch: encoder = 0
void serviceZeroEncoder() {
  long c = readEncoder();
  if (positionKnown) {
    Serial.print("SERVICE: home: count was ");
    Serial.print(c);
    Serial.println(", encoder zeroed");
  }
  setEncoder(0);
  positionKnown = true;
}

// SERVICE: the cart is on the far switch: overwrite FAR_COUNTS (if plausible)
void serviceUpdateFarCounts() {
  long c = readEncoder();
  Serial.print("SERVICE: far: count ");
  Serial.print(c);
  Serial.print(" (expected ");
  Serial.print(farCounts);
  Serial.print(")");
  bool plausible = FAR_COUNTS_HARD <= 0 || fabsf((float)(c - FAR_COUNTS_HARD)) <= FAR_PLAUSIBLE * FAR_COUNTS_HARD;
  if (positionKnown && plausible) {
    farCounts = c;
    Serial.println(" -> FAR_COUNTS updated");
  } else {
    Serial.println(" -> implausible, FAR_COUNTS kept");
    if (farCounts > 0) setEncoder(farCounts);
  }
}

// SERVICE: switch reached at the end of a move: zero (home) or update FAR_COUNTS (far)
void serviceSyncAtSwitch() {
  if (moveSwitch == PIN_HOME_SWITCH)
    serviceZeroEncoder();
  else if (moveSwitch == PIN_FAR_SWITCH)
    serviceUpdateFarCounts();
}

long binTarget(int n) { return (long)(BIN_FRACTION[n] * farCounts) + BIN_OFFSET[n]; }

// The winch current disturbs the encoder (about -2800 counts in 2 s with the cart standing still).
// The cart never moves while the flap works, so its position is saved here and put back when the flap is closed.
long flapSavedCount = 0;

// SERVICE: start a flap move (target 0 = closed, 1 = open), then go to state s
void serviceStartFlap(float target, State s) {
  if (state != OPENING_FLAP && state != DUMPING && state != CLOSING_FLAP) flapSavedCount = readEncoder();
  flapTarget = target;
  flapStartMs = nowMs();
  stallRefPot = readPot();
  stallRefMs = nowMs();
  potFiltStart = true;
  flapStartErr = fabs(target - flapPos(stallRefPot));
  Serial.println(target > 0.5f ? "SERVICE: winch pays the cord out (flap opens)"
                               : "SERVICE: winch winds the cord in (flap closes)");
  changeState(s);
}

// SERVICE: open the flap at the bin
void serviceStartOpeningFlap() { serviceStartFlap(1, OPENING_FLAP); }

// SERVICE: close the flap
void serviceStartClosingFlap(State next) { serviceStartFlap(0, next); }

// SERVICE: a flap move ended normally: print its time, compare with the learned time, learn (only full moves)
void serviceLearnFlapTime() {
  int d = (flapTarget > 0.5f) ? 1 : 0;
  uint32_t ms = nowMs() - flapStartMs;
  Serial.print(d ? "SERVICE: flap OPENED in " : "SERVICE: flap CLOSED in ");
  Serial.print(ms / 1000.0f, 1);
  Serial.print(" s");
  uint32_t lim = flapLimitMs();
  if (lim > 0) {
    Serial.print(" (expected ");
    Serial.print(flapMsPerUnit[d] * flapStartErr / 1000.0f, 1);
    Serial.print(" s)");
  }
  if (flapMsPerUnit[0] > 0 && flapMsPerUnit[1] > 0) {
    Serial.print(" | full open ");
    Serial.print(flapMsPerUnit[1] / 1000.0f, 1);
    Serial.print(" s, full close ");
    Serial.print(flapMsPerUnit[0] / 1000.0f, 1);
    Serial.print(" s");
  }
  Serial.println();
  if (flapStartErr < 0.5f) return;
  float per = ms / flapStartErr;
  flapMsPerUnit[d] = (flapMsPerUnit[d] <= 0) ? per : 0.5f * (flapMsPerUnit[d] + per);
}

// SERVICE: the flap lies on its stop: shift POT_CLOSED / POT_OPEN with the pot (slip / play)
void serviceLearnClosedStop() {
  int stopPot = (int)(potSlow + 0.5f);
  int dirOpen = (POT_OPEN > POT_CLOSED) ? 1 : -1;
  int newClosed = stopPot + dirOpen * CLOSED_MARGIN;
  Serial.print("SERVICE: flap on its stop at pot ");
  Serial.print(stopPot);
  if (abs(newClosed - POT_CLOSED) > LEARN_LIMIT) {
    Serial.println(" - too far from POT_CLOSED, NOT learned (pot loose? check the pot coupling)");
    return;
  }
  int shift = newClosed - potClosed;
  potClosed = newClosed;
  potOpen += shift;
  Serial.print(" -> closed target now ");
  Serial.print(potClosed);
  Serial.print(", open ");
  Serial.print(potOpen);
  Serial.print(" (shift ");
  Serial.print(shift);
  Serial.println(")");
}

// SERVICE: the flap is closed: winch off, learn (stop / time)
void serviceFlapClosed() {
  driveWinch(0);
  if (flapResult == FLAP_AT_STOP) {
    serviceLearnClosedStop();
    serviceLearnFlapTime();
  } else if (flapResult == FLAP_TIME_UP) {
    Serial.print("SERVICE: closing stopped by TIME (pot says ");
    Serial.print(lastFlapPos * 100, 0);
    Serial.println(" % open - pot slipping?)");
  } else if (flapResult == FLAP_DONE) {
    serviceLearnFlapTime();
  }
}

// SERVICE: the flap is open: winch off, learn the time
void serviceFlapOpened() {
  driveWinch(0);
  if (flapResult == FLAP_TIME_UP) {
    Serial.print("SERVICE: opening stopped by TIME (pot says ");
    Serial.print(lastFlapPos * 100, 0);
    Serial.println(" % open)");
  } else {
    serviceLearnFlapTime();
  }
}

// SERVICE: hold the flap open while the trash falls
void serviceStartDump() {
  Serial.println("SERVICE: flap open - trash falls into the bin");
  changeState(DUMPING);
}

// SERVICE: put back the cart position saved before the flap moved (winch noise on the encoder)
void serviceRestoreEncoder() {
  long c = readEncoder();
  if (c != flapSavedCount) {
    Serial.print("SERVICE: encoder noise during the flap: ");
    Serial.print(c - flapSavedCount);
    Serial.println(" counts, position restored");
  }
  setEncoder(flapSavedCount);
}

// SERVICE: report the finished job (the camera PC waits for "Bin n done")
void serviceReportBinDone() {
  if (jobBin > 0) {
    Serial.print("Bin ");
    Serial.print(jobBin);
    Serial.println(" done.");
  }
  jobBin = 0;
}

// SERVICE: flap fault, with the matching reason
void serviceFlapFault(bool closing) {
  if (flapResult == FLAP_STALL && closing)
    serviceEnterFault("winch stalled while closing (cord stuck / flap blocked / pot slipping)");
  if (flapResult == FLAP_STALL && !closing)
    serviceEnterFault("winch stalled while opening (flap stuck? WINCH_OPEN_SIGN wrong?)");
  if (flapResult == FLAP_BADPOT) serviceEnterFault("pot reading out of range (pot wire?)");
  if (flapResult == FLAP_WRONG_WAY)
    serviceEnterFault("winch runs the wrong way (flap moves away from its target): flip WINCH_OPEN_SIGN");
  if (flapResult == FLAP_TIME_UP) {
    Serial.print("SERVICE: closing stopped by TIME (pot says ");
    Serial.print(lastFlapPos * 100, 0);
    Serial.println(" % open - pot slipping?)");
    serviceEnterFault("flap closing took far too long and the pot does not say closed - check the pot / cord");
  }
}

// SERVICE: cart fault, with the matching reason
void serviceCartFault() {
  if (cartResult == CART_STALL)
    serviceEnterFault("cart STALLED: high duty but the encoder hardly moves (cart blocked? encoder wire?)");
  if (cartResult == CART_OVERRUN)
    serviceEnterFault("switch not reached where expected (switch broken? FAR_COUNTS wrong?)");
  if (cartResult == CART_WRONG_DIR) serviceEnterFault("encoder runs the wrong way (motor or encoder wires swapped?)");
  if (cartResult == CART_TIMEOUT) serviceEnterFault("cart move took too long");
}

// SERVICE: start a bin job (flap must be closed)
void serviceStartJob(int n) {
  if (flapPos(readPot()) >= FLAP_CLOSED_OK) {
    Serial.println("SERVICE: flap is not closed - closing it first, then send the bin again");
    serviceStartClosingFlap(CLOSING_FLAP);
    return;
  }
  if (atHome() && atFar()) {
    serviceEnterFault("home AND far switch read pressed: wiring (NC) or a broken wire");
    return;
  }
  jobBin = n;
  Serial.print("SERVICE: job bin ");
  Serial.println(n);
  if (BIN_FRACTION[n] <= 0.001f) {  // bin at the home switch
    if (atHome())
      serviceStartOpeningFlap();
    else
      serviceStartMove(0, PIN_HOME_SWITCH, false, MOVING_TO_BIN);
  } else if (BIN_FRACTION[n] >= 0.999f) {  // bin at the far switch
    if (atFar())
      serviceStartOpeningFlap();
    else
      serviceStartMove(farCounts, PIN_FAR_SWITCH, false, MOVING_TO_BIN);
  } else {  // bin in between
    long t = binTarget(n);
    if (labs(readEncoder() - t) <= POS_TOL)
      serviceStartOpeningFlap();
    else
      serviceStartMove(t, 0, false, MOVING_TO_BIN);
  }
}

// SERVICE: restart: motors off, position unknown, close the flap, then home
void serviceRestart() {
  serviceStopAll();
  jobBin = 0;
  positionKnown = false;
  setEncoder(0);
  if (abs(POT_OPEN - POT_CLOSED) < 300) {
    serviceEnterFault("POT_CLOSED / POT_OPEN not set (measure with the bring-up)");
    return;
  }
  serviceStartClosingFlap(CLOSING_AT_START);
}

void printStatus() {
  int pot = readPot();
  Serial.print("state: ");
  Serial.println(stateName(state));
  Serial.print("cart count ");
  Serial.print(readEncoder());
  Serial.print(positionKnown ? " (homed)" : " (not homed)");
  Serial.print(" | FAR_COUNTS ");
  Serial.print(farCounts);
  Serial.print(" | home ");
  Serial.print(atHome() ? "PRESSED" : "open");
  Serial.print(", far ");
  Serial.print(atFar() ? "PRESSED" : "open");
  Serial.print(" | pot ");
  Serial.print(pot);
  Serial.print(" = flap ");
  Serial.print(flapPos(pot) * 100, 0);
  Serial.print(" % open");
  Serial.print(" (closed ");
  Serial.print(potClosed);
  Serial.print(", open ");
  Serial.print(potOpen);
  Serial.println(")");
  Serial.print("bin targets: 1 = 0, 2 = ");
  Serial.print(binTarget(2));
  Serial.print(", 3 = ");
  Serial.println(farCounts);
}

void printHelp() {
  Serial.println();
  Serial.println("==================== 102b TRASH CART ====================");
  Serial.println("   1 / 2 / 3  go to bin, dump, close, back home");
  Serial.println("   s  STOP          r  reset (or button)    k  calibrate again");
  Serial.println("   p  status        d  debug on/off         h  help");
  Serial.println("   j  test: 1500 counts away from home");
  Serial.println("   g  test: back onto the home switch (no flap)");
  Serial.println("   z  the flap position NOW = closed (until power-off)");
  Serial.println("=========================================================");
}

// =====================================================================
//                              SETUP
// =====================================================================
void setup() {
  // motors off before anything else (DRV8871 coasts)
  pinMode(PIN_CART_IN1, OUTPUT);
  digitalWrite(PIN_CART_IN1, LOW);
  pinMode(PIN_CART_IN2, OUTPUT);
  digitalWrite(PIN_CART_IN2, LOW);
  pinMode(PIN_WINCH_IN1, OUTPUT);
  digitalWrite(PIN_WINCH_IN1, LOW);
  pinMode(PIN_WINCH_IN2, OUTPUT);
  digitalWrite(PIN_WINCH_IN2, LOW);
  ledcAttach(PIN_CART_IN1, PWM_FREQ, PWM_BITS);
  ledcAttach(PIN_CART_IN2, PWM_FREQ, PWM_BITS);
  ledcAttach(PIN_WINCH_IN1, PWM_FREQ, PWM_BITS);
  ledcAttach(PIN_WINCH_IN2, PWM_FREQ, PWM_BITS);
  serviceStopAll();

  Serial.begin(115200);
  pinMode(PIN_HOME_SWITCH, INPUT_PULLUP);
  pinMode(PIN_FAR_SWITCH, INPUT_PULLUP);
  pinMode(PIN_RESET_BUTTON, INPUT_PULLUP);
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  analogReadResolution(12);

  // HARDWARE TIMER interrupt: 1 MHz timer clock, alarm every 1000 us (= 1 ms), auto-reload
  tickTimer = timerBegin(1000000);
  timerAttachInterrupt(tickTimer, &onTickTimer);
  timerAlarm(tickTimer, 1000, true, 0);

  // EXTERNAL HARDWARE interrupts: encoder, limit switches, reset button
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), onEncoderA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), onEncoderB, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_HOME_SWITCH), onHomeSwitch, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_FAR_SWITCH), onFarSwitch, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_RESET_BUTTON), onResetButton, FALLING);

  delay(1000);
  for (int i = 0; i < 2; i++) swPressed[i] = digitalRead(SW_PIN[i]) == HIGH;
  farCounts = FAR_COUNTS_HARD;
  calibrateRequested = CALIBRATE_AT_START || (farCounts <= 0);
  Serial.println("\n102b Trash Cart - main program (cart + trapdoor)");
  printHelp();
  serviceRestart();  // close the flap, then home (and calibrate)
}

// =====================================================================
//                 MAIN LOOP: switch-case state machine
// =====================================================================
bool cartIsDriving() {
  return state == HOMING || state == CALIBRATING_TO_FAR || state == CALIBRATING_TO_HOME || state == MOVING_TO_BIN ||
         state == RETURNING_HOME;
}
bool flapIsMoving() { return state == CLOSING_AT_START || state == OPENING_FLAP || state == CLOSING_FLAP; }

void loop() {
  // ---- events that are checked in every state
  checkSwitchEvents();
  if (braking && tickMs - brakeStartMs >= BRAKE_MS) {  // end of the short brake: coast
    braking = false;
    if (!cartIsDriving()) driveCart(0);
  }

  cmd = checkSerial();
  if (checkResetButton()) cmd = 'r';
  if (cmd == 's') {
    serviceEnterFault("STOP by user");
    return;
  }
  if (cmd == 'r') {
    Serial.println("SERVICE: reset");
    serviceRestart();
    return;
  }
  if (cmd == 'p') printStatus();
  if (cmd == 'h') printHelp();
  if (cmd == 'd') {
    debugCart = !debugCart;
    Serial.println(debugCart ? "debug ON" : "debug OFF");
  }
  if (cmd == 'k' && state == IDLE) {
    calibrateRequested = true;
    serviceRestart();
    return;
  }
  if (cmd == 'z' && (state == IDLE || state == FAULT)) {  // the flap as it is now = closed
    int pz = readPot();
    if (!potInRange(pz)) {
      Serial.println("   pot out of range - not set");
    } else {
      int shift = pz - potClosed;
      potClosed = pz;
      potOpen += shift;
      Serial.print("   flap position now = CLOSED: closed ");
      Serial.print(potClosed);
      Serial.print(", open ");
      Serial.print(potOpen);
      Serial.print(" (shift ");
      Serial.print(shift);
      Serial.println(") - hard-code POT_CLOSED / POT_OPEN to keep it after a power cycle");
    }
  }
  bool info = (cmd == 'p' || cmd == 'h' || cmd == 'd' || cmd == 'z');
  if (cmd != 0 && !info && state == FAULT)
    Serial.println("   stopped - type r (or press reset) first");  // the camera PC reads this line
  else if (cmd != 0 && !info && state != IDLE)
    Serial.println("   busy - type s to stop");

  // ---- control loops: one step every 10 ms (timer tick); the event checkers below read the results
  cartResult = CART_MOVING;
  flapResult = FLAP_MOVING;
  if (checkControlTick()) {
    if (cartIsDriving()) cartResult = cartControlStep();
    if (flapIsMoving()) flapResult = flapControlStep();
  }

  // ---- STATE MACHINE
  switch (state) {
    case CLOSING_AT_START:
      if (checkFlapClosed()) {
        serviceFlapClosed();
        if (!atHome()) {
          serviceStartHoming();
        } else {
          serviceZeroEncoder();
          if (calibrateRequested)
            serviceStartCalibration();
          else
            changeState(IDLE);
        }
      } else if (checkFlapFault()) {
        serviceFlapFault(true);
      } else if (checkFlapTimeout()) {
        serviceEnterFault("flap did not close in time");
      }
      break;

    case HOMING:
      if (checkCartAtSwitch()) {
        serviceStopCart();
        serviceZeroEncoder();
        if (calibrateRequested)
          serviceStartCalibration();
        else
          changeState(IDLE);
      } else if (checkCartFault()) {
        serviceCartFault();
      }
      break;

    case CALIBRATING_TO_FAR:
      if (checkCartAtSwitch()) {
        serviceStopCart();
        serviceUpdateFarCounts();
        delay(300);
        serviceStartMove(0, PIN_HOME_SWITCH, false, CALIBRATING_TO_HOME);
      } else if (checkCartFault()) {
        serviceCartFault();
      }
      break;

    case CALIBRATING_TO_HOME:
      if (checkCartAtSwitch()) {
        serviceStopCart();
        serviceZeroEncoder();
        calibrateRequested = false;
        printStatus();
        changeState(IDLE);
      } else if (checkCartFault()) {
        serviceCartFault();
      }
      break;

    case IDLE:
      if (checkBinCommand()) {
        serviceStartJob(requestedBin);
      } else if ((cmd == 'j' || cmd == 'g') && flapPos(readPot()) >= FLAP_CLOSED_OK) {
        Serial.println("   flap is not closed - no cart move");
      } else if (cmd == 'j') {  // test: 1500 counts away from home, no flap
        if (positionKnown)
          serviceStartMove(readEncoder() + 1500, 0, false, MOVING_TO_BIN);
        else
          Serial.println("   not homed - type g first");
      } else if (cmd == 'g') {  // test: back onto the home switch, no flap
        if (atHome())
          Serial.println("   already on the home switch");
        else
          serviceStartMove(0, PIN_HOME_SWITCH, !positionKnown, RETURNING_HOME);
      }
      break;

    case MOVING_TO_BIN:
      if (checkCartAtTarget()) {
        serviceStopCart();
        if (checkCartAtSwitch()) serviceSyncAtSwitch();
        if (jobBin > 0)
          serviceStartOpeningFlap();
        else
          changeState(IDLE);  // test move done
      } else if (checkCartFault()) {
        serviceCartFault();
      }
      break;

    case OPENING_FLAP:
      if (checkFlapOpen()) {
        serviceFlapOpened();
        serviceStartDump();
      } else if (checkFlapFault()) {
        serviceFlapFault(false);
      } else if (checkFlapTimeout()) {
        Serial.println("SERVICE: flap did not open in time - closing");
        serviceStartClosingFlap(CLOSING_FLAP);
      }
      break;

    case DUMPING:
      if (checkDumpTimeOver()) { serviceStartClosingFlap(CLOSING_FLAP); }
      break;

    case CLOSING_FLAP:
      if (checkFlapClosed()) {
        serviceFlapClosed();
        serviceRestoreEncoder();
        if (jobBin > 0 && !atHome()) {
          serviceStartReturnHome();
        } else {
          serviceReportBinDone();
          changeState(IDLE);
        }
      } else if (checkFlapFault()) {
        serviceFlapFault(true);
      } else if (checkFlapTimeout()) {
        serviceEnterFault("flap did not close in time");
      }
      break;

    case RETURNING_HOME:
      if (checkCartAtSwitch()) {
        serviceStopCart();
        serviceZeroEncoder();
        serviceReportBinDone();
        changeState(IDLE);
      } else if (checkCartFault()) {
        serviceCartFault();
      }
      break;

    case FAULT:
      // motors stay off; the reset button or r (checked above in every state) restarts
      break;
  }
}
