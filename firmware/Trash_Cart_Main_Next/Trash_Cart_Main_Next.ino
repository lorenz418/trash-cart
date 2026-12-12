/*
  102b Trash Cart - MAIN PROGRAM, ENCODER VERSION (position + velocity control)
  MEC ENG 102B, Group 24
  Board: ESP32 DevKitC V4, Arduino IDE, ESP32 board package 3.x
  Fallback if the encoder fails: upload Trash_Cart_Timed.ino (same pins, position by travel time).

  CART: cascaded control on the Hall encoder of the JGB37-520, 100 Hz from the hardware timer.
    POSITION LOOP -> velocity set-point: trapezoid profile (accelerate, cruise V_MAX, brake with DECEL so the
      cart arrives slowly; the last part runs at V_MIN). This is also the slow-down before the switches.
    VELOCITY LOOP (PI + feed-forward): duty = DUTY_ZERO + |v| / COUNTS_PER_DUTY  (measured 2026-11-29:
      about 33 counts/s per duty point above about 139) + KP_V x error + KI_V x integral, with a start kick
      (static friction: the cart needs about 170..190 to break away).
    Home switch = position 0 (zeroed at every arrival). Far switch = FAR_COUNTS (hard-coded after the first run;
      0 = measure it at power-up). Bin 1 = home switch, bin 3 = far switch, bin 2 = BIN_FRACTION x FAR_COUNTS.
  FLAP: position control with the pot (P controller), no flap-closed switch (same as the timed version).

  SAFETY (both motors brake, reason printed, r / reset button restarts):
    Cart:  STALL / ENCODER LOST: duty high but the encoder hardly moves for STALL_TIME_MS (cart blocked, wire off)
           SWITCH SEARCH: the encoder drifts (motor PWM noise), so every switch move creeps the last
             SWITCH_SLOW_COUNTS at V_SWITCH and keeps creeping past the expected position until the switch is
             hit; STOP only after OVERRUN_COUNTS more (switch broken) or a stall (cart at the end of the rail).
  SELF-CALIBRATION: at power-up / reset the cart runs home -> far -> home and measures FAR_COUNTS; every
    home arrival sets 0, every far arrival (coming from home) overwrites FAR_COUNTS (plausibility check).
    The flap learns its stop: when the door lies on the stop while closing (pot stops moving), POT_CLOSED /
    POT_OPEN are shifted to follow the pot (slip / backlash of the pot in its holder).
    FLAP TIME CHECK (2nd measurement): every full open and close is timed (ms per 100 % of travel, averaged).
    A later move that takes more than FLAP_TIME_FACTOR x the learned time (+ FLAP_TIME_EXTRA_MS) is stopped,
    even if the pot does not say "there" yet.
           WRONG DIRECTION: the encoder runs the opposite way to the command
           move timeout; home AND far pressed; the cart only moves with the flap closed.
    Winch: stops at the pot end points, stall (pot not moving 0.7 s), pot out of range, flap timeout.

  Serial Monitor: 115200 baud, line ending "Newline".
    1 / 2 / 3  drive to that bin, open the flap, wait, close the flap
    s  STOP      r  reset (close flap, home)      k  measure FAR_COUNTS again
    p  status    h  help      d  debug print of the cart loop on/off      Reset button on pin 27 = r.
    o / i  door down / up 0.5 s (IDLE / STOPPED)    z  the door position now = closed
  POWER-UP: nothing moves (STOPPED). Adjust the door with o / i / z, then r or the reset button starts.

  STATE MACHINE: switch-case in loop(), every state prints its name when entered.
  INTERRUPTS (initialised in setup()):
    - Hardware TIMER interrupt, 1 kHz: onTickTimer() counts tickMs and sets controlTick every 10 ms.
    - EXTERNAL HARDWARE interrupts: encoder A / B (CHANGE), home / far switch (CHANGE), reset button (FALLING).
  EVENT CHECKERS: checkSerial(), checkResetButton(), checkSwitchEvents(), cartControlStep(), flapControlStep(),
                  the timers in each state.
  SERVICE FUNCTIONS: driveCart(), driveWinch(), stopAll(), startMove(), startFlap(), arrive(), fail(), restart().
*/

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% PINS %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
#define HOME_SWITCH  18  // Omron D2F wired NC: COM to GND, NC to pin -> HIGH = pressed (or wire broken)
#define FAR_SWITCH   19
#define RESET_BUTTON 27  // push button to GND -> LOW = pressed (optional)
#define POT          35  // flap pot wiper (ADC1, input-only pin)
#define ENC_A        25  // cart encoder A
#define ENC_B        26  // cart encoder B
#define CART_IN1     16  // DRV8871 cart: PWM on IN1 = forward (away from home), checked 2026-11-29
#define CART_IN2     17
#define WINCH_IN1    32  // DRV8871 winch
#define WINCH_IN2    33

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% CONSTANTS %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
// ---- cart position: encoder counts, 0 = home switch, + = away from home
long FAR_COUNTS_HARD = 30845;  // home -> far with the NEW home switch, from a fast run (slow runs pick up motor PWM noise, 2026-11-29)
const float BIN_FRACTION[4] = {0, 0.0, 0.5, 1.0};  // bin 2 = middle; tune bin 2 here (0.48, 0.52 ...)
const long BIN_OFFSET[4] = {0, 0, 0, 0};           // or a fixed offset in counts (+ = further from home)

// ---- cart profile (counts/s, counts/s^2), measured 2026-11-29: duty 230 = about 3000 counts/s
const float V_MAX = 2400;              // cruise speed
const float V_MIN = 500;               // approach speed for the last part
const float V_HOME = 600;              // homing / calibration speed (1200 coasted over the home switch, 2026-11-29)
const float V_SWITCH = 600;            // approach speed onto a switch
const float ACCEL = 3000;              // speed-up (gentle: the belt slips in its clamps under hard pulls, 2026-11-29)
const float DECEL = 3000;              // slow-down toward the target (smaller = earlier, gentler)
const long POS_TOL = 25;               // target reached within this many counts
const long SWITCH_SLOW_COUNTS = 3000;  // creep at V_SWITCH over the last 3000 counts before an expected switch
                                       // (encoder drift seen up to about 2600 counts per run, 2026-11-29)
const long OVERRUN_COUNTS = 12000;     // creep on past the expected switch at most this far, then STOP (switch broken)
const bool CALIBRATE_AT_START = true;  // power-up / reset: home -> far -> home, measure FAR_COUNTS
const float FAR_PLAUSIBLE = 0.15;      // a far measurement more than 15 % off FAR_COUNTS_HARD is ignored

// ---- cart velocity loop (duty 0..255)
const float DUTY_ZERO = 139;                  // duty where the cart speed reaches zero (feed-forward, measured)
const float COUNTS_PER_DUTY = 33.0;           // counts/s per duty point above DUTY_ZERO (measured)
const float KP_V = 0.02;                      // duty per (count/s) of speed error
const float KI_V = 0.06;                      // duty per (count/s * s)
const float I_LIMIT = 40;                     // anti-windup: integral share at most +-40 duty
const int DUTY_KICK = 190;                    // at least this duty while the cart is not rolling yet (static friction)
const float ROLLING_SPEED = 250;              // counts/s: above this the cart counts as rolling
const int DUTY_MAX = 250;
const unsigned long STALL_TIME_MS = 600;      // duty >= DUTY_KICK but speed < ROLLING_SPEED this long = STOP
const unsigned long MOVE_TIMEOUT_MS = 60000;  // homing at V_HOME over the full track takes about 27 s
const unsigned long SWITCH_DEBOUNCE_MS = 5;

// ---- flap / winch (pot position control)
const int WINCH_OPEN_SIGN = -1;  // 32 = winch UP (closes), 33 = DOWN (opens); check with bring-up o
const int POT_CLOSED = 1220;  // closing TARGET: door position set as "closed" by the team (2026-11-29); 'z' sets it live
const int POT_OPEN = 2321;    // flap open: shifted with POT_CLOSED (+24)
const int WINCH_MAX_DUTY = 255;     // the winch is slow: closing took about 38 s at duty 200
const int WINCH_MIN_DUTY = 200;     // near closed the winch carries the whole flap: 90 stalled about 15 deg open
const float FLAP_SLOW_ZONE = 0.10;
const float FLAP_TOL = 0.015;       // stop within 1.5 % (about 17 counts): closing stops at 1088..1122
const float FLAP_CLOSED_OK = 0.10;  // the cart may drive when the flap is within 10 % of closed
const unsigned long FLAP_TIMEOUT_MS = 60000;  // closing took about 38 s
const unsigned long STALL_MS = 1500;         // winch on, filtered pot moved less than STALL_COUNTS in this time = stall
const int STALL_COUNTS = 12;
const unsigned long STALL_IGNORE_MS = 4000;  // closing: first the slack cord is wound up before the flap moves
const unsigned long OPEN_STALL_IGNORE_MS = 5000;  // opening: the winch first unwinds the tension left from closing (2026-11-29)
const int POT_RANGE_MARGIN = 400;
// door-on-the-stop detection while closing (the pot slips / has backlash in its holder, 2026-11-29)
const float STOP_ZONE = 0.15;        // only within 15 % of closed
const unsigned long STOP_MS = 1000;  // slow-filtered pot moved less than STOP_COUNTS in this time = door on the stop
const int STOP_COUNTS = 8;           // (closing near closed moves about 30 counts/s)
const float POT_SLOW_ALPHA = 0.05;   // extra low-pass for this check (time constant 0.2 s)
const int CLOSED_MARGIN = 23;        // closing target = stop + 23 counts (toward open)
const int LEARN_LIMIT = 250;         // learned closed value may move at most this far from POT_CLOSED
// flap time check: learned from full moves (start error > 50 %), used for moves with start error > 30 %
const float FLAP_TIME_FACTOR = 1.25;            // stop when the move takes 25 % longer than learned ...
const unsigned long FLAP_TIME_EXTRA_MS = 2000;  // ... plus 2 s
const float FLAP_TIME_LIMIT_POS = 0.30;         // closing stopped by time counts as closed only below 30 % open
const unsigned long DUMP_WAIT_MS = 3000;
const unsigned long WINCH_JOG_MS = 500;         // one 'o' (lower the door) or 'i' (raise it), in IDLE / STOPPED
const bool WAIT_FOR_R_AT_POWERUP = true;  // power-up: nothing moves until r / reset button (adjust the door first)

const int PWM_FREQ = 20000, PWM_BITS = 8;
const int POT_SAMPLES = 64;             // no capacitor on pin 35: average + low-pass
const float POT_ALPHA = 0.3;
const uint32_t CONTROL_PERIOD_MS = 10;  // cart and flap loops at 100 Hz
const float DT = CONTROL_PERIOD_MS / 1000.0f;

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% STATES %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
enum State {
  S_START_CLOSE,
  S_HOMING,
  S_CAL_FWD,
  S_CAL_BACK,
  S_IDLE,
  S_MOVE,
  S_FLAP_OPEN,
  S_FLAP_WAIT,
  S_FLAP_CLOSE,
  S_STOPPED
};
const char* STATE_NAME[] = {"START: closing flap (pot control)", "HOMING: cart to home switch (speed control)",
                            "CALIBRATE: home -> far (counting)", "CALIBRATE: far -> home",
                            "IDLE: waiting for 1 / 2 / 3",       "MOVE: position + velocity control",
                            "FLAP: opening (pot control)",       "FLAP: open, waiting",
                            "FLAP: closing (pot control)",       "STOPPED: motors off, type r or press reset"};
enum FlapResult { FLAP_MOVING, FLAP_DONE, FLAP_AT_STOP, FLAP_TIME_UP, FLAP_STALL, FLAP_BADPOT, FLAP_WRONG_WAY };
enum CartResult { CART_MOVING, CART_AT_TARGET, CART_AT_SWITCH, CART_STALL, CART_OVERRUN, CART_WRONG_DIR, CART_TIMEOUT };
State state = S_START_CLOSE;
uint32_t stateStartMs = 0;

long farCounts = 0;          // home -> far in counts (hard-coded or measured)
bool positionKnown = false;  // true once the cart has touched the home switch
int jobBin = 0;
int returnBin = 0;           // bin just emptied, cart on its way back home ("Bin n done" on arrival)
bool calibrateRequested = false;
bool debugCart = false;

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% INTERRUPTS: hardware timer + external pin interrupts %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
hw_timer_t* tickTimer = NULL;
volatile uint32_t tickMs = 0;       // +1 every ms (TIMER interrupt)
volatile bool controlTick = false;  // every CONTROL_PERIOD_MS: run the control loops
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;
volatile long encCount = 0;         // encoder (EXTERNAL interrupts on A and B)
const int SW_PIN[2] = {HOME_SWITCH, FAR_SWITCH};
const char* SW_NAME[2] = {"home switch", "far switch"};
volatile bool swEdge[2] = {false, false};
volatile uint32_t swEdgeMs[2] = {0, 0};
volatile bool resetEdge = false;
bool swState[2] = {false, false};      // debounced: true = pressed

void ARDUINO_ISR_ATTR onTickTimer() {  // TIMER ISR
  tickMs = tickMs + 1;
  if (tickMs % CONTROL_PERIOD_MS == 0) controlTick = true;
}
void ARDUINO_ISR_ATTR encAISR() {  // EXTERNAL ISRs
  portENTER_CRITICAL_ISR(&encoderMux);
  if (digitalRead(ENC_A) == digitalRead(ENC_B))
    encCount = encCount + 1;
  else
    encCount = encCount - 1;
  portEXIT_CRITICAL_ISR(&encoderMux);
}
void ARDUINO_ISR_ATTR encBISR() {
  portENTER_CRITICAL_ISR(&encoderMux);
  if (digitalRead(ENC_A) != digitalRead(ENC_B))
    encCount = encCount + 1;
  else
    encCount = encCount - 1;
  portEXIT_CRITICAL_ISR(&encoderMux);
}
void ARDUINO_ISR_ATTR homeISR() {
  swEdge[0] = true;
  swEdgeMs[0] = tickMs;
}
void ARDUINO_ISR_ATTR farISR() {
  swEdge[1] = true;
  swEdgeMs[1] = tickMs;
}
void ARDUINO_ISR_ATTR resetISR() { resetEdge = true; }
uint32_t nowMs() { return tickMs; }
long readCount() {
  portENTER_CRITICAL(&encoderMux);
  long c = encCount;
  portEXIT_CRITICAL(&encoderMux);
  return c;
}
void setCount(long c) {
  portENTER_CRITICAL(&encoderMux);
  encCount = c;
  portEXIT_CRITICAL(&encoderMux);
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% SERVICE FUNCTIONS: motors %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
void driveCart(int d) {  // d > 0 forward (away from home), d < 0 back, 0 = brake
  if (d > 255) d = 255;
  if (d < -255) d = -255;
  if (d > 0) {
    ledcWrite(CART_IN1, d);
    ledcWrite(CART_IN2, 0);
  } else if (d < 0) {
    ledcWrite(CART_IN1, 0);
    ledcWrite(CART_IN2, -d);
  } else {
    ledcWrite(CART_IN1, 0);
    ledcWrite(CART_IN2, 0);
  }  // 0 = COAST (both LOW): a loose IN wire then means "off", never "full speed" (2026-11-29)
}
void driveWinch(int d) {
  if (d > 0) {
    ledcWrite(WINCH_IN1, d);
    ledcWrite(WINCH_IN2, 0);
  } else if (d < 0) {
    ledcWrite(WINCH_IN1, 0);
    ledcWrite(WINCH_IN2, -d);
  } else {
    ledcWrite(WINCH_IN1, 0);
    ledcWrite(WINCH_IN2, 0);
  }  // 0 = COAST (both LOW): a loose IN wire then means "off", never "full speed" (2026-11-29)
}
void stopAll() {
  driveCart(0);
  driveWinch(0);
}
// Stop on a switch: actively brake (both inputs HIGH) for BRAKE_MS, then coast (both LOW, safe with a loose wire)
const uint32_t BRAKE_MS = 250;
bool braking = false;
uint32_t brakeStartMs = 0;
void brakeCart() {
  ledcWrite(CART_IN1, 255);
  ledcWrite(CART_IN2, 255);
  braking = true;
  brakeStartMs = tickMs;
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% EVENT CHECKERS: switches, button, serial %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
void checkSwitchEvents() {
  for (int i = 0; i < 2; i++) {
    if (swEdge[i] && nowMs() - swEdgeMs[i] >= SWITCH_DEBOUNCE_MS) {
      swEdge[i] = false;
      bool p = digitalRead(SW_PIN[i]) == HIGH;
      if (p != swState[i]) {
        swState[i] = p;
        Serial.print("[EVENT] ");
        Serial.print(SW_NAME[i]);
        Serial.print(p ? " PRESSED" : " released");
        Serial.print(" at count ");
        Serial.println(readCount());
      }
    }
  }
}
bool atHome() { return swState[0]; }
bool atFar() { return swState[1]; }

bool checkResetButton() {
  static uint32_t lastMs = 0;
  if (!resetEdge) return false;
  resetEdge = false;
  if (nowMs() - lastMs < 300 || digitalRead(RESET_BUTTON) != LOW) return false;
  lastMs = nowMs();
  return true;
}

char checkSerial() {
  if (!Serial.available()) return 0;
  char c = Serial.read();
  unsigned long t = millis();
  while (millis() - t < 30) {
    if (Serial.available()) {
      if (Serial.read() == '\n') break;
      t = millis();
    }
  }
  if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
  return (c == '\n' || c == '\r' || c == ' ') ? 0 : c;
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% CART CONTROL (position profile + velocity PI) %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
long targetCount = 0;       // where the move ends (or aims, for a switch move)
int moveSwitch = 0;         // 0 = position move, HOME_SWITCH / FAR_SWITCH = stop on that switch
bool velocityOnly = false;  // homing / calibration: constant speed toward the switch, no position target
float vRef = 0, vMeas = 0, iTerm = 0;
long lastCount = 0;
int lastDuty = 0;
uint32_t moveStartMs = 0, slowSinceMs = 0;
bool rolling = false;
int wrongDirTicks = 0;

void startMove(long target, int sw, bool velOnly, State s) {
  targetCount = target;
  moveSwitch = sw;
  velocityOnly = velOnly;
  vRef = 0;
  iTerm = 0;
  lastCount = readCount();
  vMeas = 0;
  lastDuty = 0;
  moveStartMs = nowMs();
  slowSinceMs = nowMs();
  rolling = false;
  wrongDirTicks = 0;
  Serial.print("   move from ");
  Serial.print(lastCount);
  Serial.print(" to ");
  if (velOnly)
    Serial.println(sw == HOME_SWITCH ? "the home switch" : "the far switch");
  else {
    Serial.print(target);
    Serial.println(sw ? " (stops on the switch)" : "");
  }
  enterState(s);
}

// one 10 ms step: returns what happened (EVENT CHECKER + SERVICE in one, called from the timer tick)
CartResult cartControlStep() {
  long c = readCount();
  float v = (c - lastCount) / DT;
  lastCount = c;
  vMeas += 0.5f * (v - vMeas);  // light filter on the measured speed

  // switch reached?
  if (moveSwitch == HOME_SWITCH && atHome()) return CART_AT_SWITCH;
  if (moveSwitch == FAR_SWITCH && atFar()) return CART_AT_SWITCH;

  // ---- position loop -> speed set-point
  float vTarget;
  long err = targetCount - c;
  if (velocityOnly) {
    vTarget = (moveSwitch == FAR_SWITCH) ? V_HOME : -V_HOME;
  } else if (moveSwitch != 0) {
    // switch move: slow down toward the expected switch position, then creep on at V_MIN until the switch
    int dir = (moveSwitch == FAR_SWITCH) ? +1 : -1;
    float dist = dir * (float)err - SWITCH_SLOW_COUNTS;
    if (dist < 0) dist = 0;  // creep window
    float mag = sqrtf(2.0f * DECEL * dist);
    if (mag > V_MAX) mag = V_MAX;
    if (mag < V_SWITCH) mag = V_SWITCH;  // switches are hit at least this fast (500 slid over the home lever)
    vTarget = dir * mag;
  } else {
    if (labs(err) <= POS_TOL) return CART_AT_TARGET;
    float vBrake = sqrtf(2.0f * DECEL * fabsf((float)err));  // can still stop in the distance left
    float mag = vBrake < V_MAX ? vBrake : V_MAX;
    if (mag < V_MIN) mag = V_MIN;
    vTarget = (err > 0) ? mag : -mag;
  }
  float dv = vTarget - vRef, step = ACCEL * DT;  // acceleration limit
  if (dv > step) dv = step;
  if (dv < -step) dv = -step;
  vRef += dv;
  if (fabsf(vRef) < V_MIN && fabsf(vTarget) >= V_MIN) vRef = (vTarget > 0) ? V_MIN : -V_MIN;

  // ---- velocity loop: feed-forward + PI + start kick
  float e = vRef - vMeas;
  iTerm += KI_V * e * DT;
  if (iTerm > I_LIMIT) iTerm = I_LIMIT;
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
  if (fabsf(vMeas) > ROLLING_SPEED * 2 && (vMeas > 0) != (vRef > 0)) {  // must last 200 ms
    if (++wrongDirTicks > 20) return CART_WRONG_DIR;
  } else
    wrongDirTicks = 0;
  if (abs(lastDuty) >= DUTY_KICK && fabsf(vMeas) < ROLLING_SPEED) {
    if (nowMs() - slowSinceMs > STALL_TIME_MS) return CART_STALL;
  } else
    slowSinceMs = nowMs();
  if (moveSwitch == FAR_SWITCH && farCounts > 0 && c > farCounts + OVERRUN_COUNTS) return CART_OVERRUN;
  if (moveSwitch == HOME_SWITCH && positionKnown && c < -OVERRUN_COUNTS) return CART_OVERRUN;
  if (nowMs() - moveStartMs > MOVE_TIMEOUT_MS) return CART_TIMEOUT;
  return CART_MOVING;
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% FLAP (pot, analog sensor) %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
int readPot() {
  long sum = 0;
  for (int i = 0; i < POT_SAMPLES; i++) sum += analogRead(POT);
  return sum / POT_SAMPLES;
}
int potClosed = POT_CLOSED, potOpen = POT_OPEN;  // used values: shifted when the door is found on its stop
float flapPos(int pot) { return (float)(pot - potClosed) / (float)(potOpen - potClosed); }  // 0 closed, 1 open
bool flapClosed() { return flapPos(readPot()) < FLAP_CLOSED_OK; }
bool potInRange(int pot) {
  int lo = min(potClosed, potOpen) - POT_RANGE_MARGIN, hi = max(potClosed, potOpen) + POT_RANGE_MARGIN;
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
uint32_t flapLimitMs() {          // time limit for the running flap move (0 = no time check)
  int d = (flapTarget > 0.5f) ? 1 : 0;
  if (flapMsPerUnit[d] <= 0 || flapStartErr < FLAP_TIME_LIMIT_POS) return 0;
  return (uint32_t)(flapMsPerUnit[d] * flapStartErr * FLAP_TIME_FACTOR) + FLAP_TIME_EXTRA_MS;
}
// FLAP POSITION CONTROL: P controller with minimum duty and dead band, 100 Hz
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
    Serial.println(readCount());
  }
  // closing near closed: the door lies on its stop when the slow-filtered pot stops moving
  if (flapTarget < 0.5f && p < STOP_ZONE) {
    if (!inStopZone || fabsf(potSlow - stopRefPot) > STOP_COUNTS) {
      inStopZone = true;
      stopRefPot = potSlow;
      stopRefMs = nowMs();
    } else if (nowMs() - stopRefMs > STOP_MS) {
      driveWinch(0);
      return FLAP_AT_STOP;
    }
  } else
    inStopZone = false;
  if (abs(pot - stallRefPot) > STALL_COUNTS) {
    stallRefPot = pot;
    stallRefMs = nowMs();
  }
  unsigned long ignoreMs = (flapTarget > 0.5f) ? OPEN_STALL_IGNORE_MS : STALL_IGNORE_MS;
  if (nowMs() - flapStartMs > ignoreMs && nowMs() - stallRefMs > STALL_MS) {
    driveWinch(0);
    return FLAP_STALL;
  }
  // 2nd measurement: the move takes much longer than the learned time
  uint32_t lim = flapLimitMs();
  if (lim > 0 && nowMs() - flapStartMs > lim) {
    driveWinch(0);
    return FLAP_TIME_UP;
  }
  // wrong way: the flap moved more than 10 % AWAY from its target since the start
  if (fabs(e) > flapStartErr + 0.10f) {
    driveWinch(0);
    return FLAP_WRONG_WAY;
  }
  return FLAP_MOVING;
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% SERVICE FUNCTIONS: states %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
void enterState(State s) {
  state = s;
  stateStartMs = nowMs();
  Serial.print("[STATE] ");
  Serial.println(STATE_NAME[s]);
}
uint32_t stateMs() { return nowMs() - stateStartMs; }

void fail(const char* why) {
  stopAll();
  Serial.print("!! ");
  Serial.println(why);
  jobBin = 0;
  returnBin = 0;
  enterState(S_STOPPED);
}

// The winch current disturbs the encoder (2026-11-29: about -2800 counts in 2 s with the cart standing).
// The cart never moves while the flap works, so its position is saved here and put back when the flap is done.
long flapSavedCount = 0;
void startFlap(float target, State s) {
  if (state != S_FLAP_OPEN && state != S_FLAP_WAIT && state != S_FLAP_CLOSE) flapSavedCount = readCount();
  flapTarget = target;
  flapStartMs = nowMs();
  stallRefPot = readPot();
  stallRefMs = nowMs();
  potFiltStart = true;
  flapStartErr = fabs(target - flapPos(stallRefPot));
  enterState(s);
}

// a flap move ended normally: print its time, compare, learn (only full moves)
void learnFlapTime() {
  int d = (flapTarget > 0.5f) ? 1 : 0;
  uint32_t ms = nowMs() - flapStartMs;
  Serial.print(d ? "   flap OPENED in " : "   flap CLOSED in ");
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

// the door was found on its stop: shift POT_CLOSED / POT_OPEN with the pot (slip / backlash)
void learnClosedStop() {
  int stopPot = (int)(potSlow + 0.5f);
  int dirOpen = (POT_OPEN > POT_CLOSED) ? 1 : -1;
  int newClosed = stopPot + dirOpen * CLOSED_MARGIN;
  Serial.print("   flap on its stop at pot ");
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

long binTarget(int n) { return (long)(BIN_FRACTION[n] * farCounts) + BIN_OFFSET[n]; }

void startJob(int n) {
  if (!flapClosed()) {
    Serial.println("   flap is not closed - closing it first, then type the bin again");
    startFlap(0, S_FLAP_CLOSE);
    return;
  }
  if (atHome() && atFar()) {
    fail("home AND far switch read pressed: wiring (NC) or a broken wire");
    return;
  }
  jobBin = n;
  Serial.print("Job: bin ");
  Serial.println(n);
  if (BIN_FRACTION[n] <= 0.001f) {  // bin at the home switch
    if (atHome())
      startFlap(1, S_FLAP_OPEN);
    else
      startMove(0, HOME_SWITCH, false, S_MOVE);
  } else if (BIN_FRACTION[n] >= 0.999f) {  // bin at the far switch
    if (atFar())
      startFlap(1, S_FLAP_OPEN);
    else
      startMove(farCounts, FAR_SWITCH, false, S_MOVE);
  } else {
    long t = binTarget(n);
    if (labs(readCount() - t) <= POS_TOL)
      startFlap(1, S_FLAP_OPEN);
    else
      startMove(t, 0, false, S_MOVE);
  }
}

// a switch reached: zero / correct the position
void syncAtSwitch(int sw) {
  long c = readCount();
  if (sw == HOME_SWITCH) {
    if (positionKnown) {
      Serial.print("   home: count was ");
      Serial.print(c);
      Serial.println(", set to 0");
    }
    setCount(0);
    positionKnown = true;
  } else {
    Serial.print("   far: count ");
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
      if (farCounts > 0) setCount(farCounts);
    }
  }
}

// home -> far with the position profile (fast, creeps the last part), or at V_HOME if FAR_COUNTS is unknown
void startCalibration() {
  if (farCounts > 0)
    startMove(farCounts, FAR_SWITCH, false, S_CAL_FWD);
  else
    startMove(0, FAR_SWITCH, true, S_CAL_FWD);
}

void arrive(CartResult r) {
  brakeCart();
  if (r == CART_AT_SWITCH) syncAtSwitch(moveSwitch);
  if (jobBin > 0)
    startFlap(1, S_FLAP_OPEN);
  else if (returnBin > 0) {  // back home after a job: only now the job counts as done
    Serial.print("Bin ");
    Serial.print(returnBin);
    Serial.println(" done.");
    returnBin = 0;
    enterState(S_IDLE);
  } else
    enterState(S_IDLE);
}

void cartFail(CartResult r) {
  if (r == CART_STALL) fail("cart STALLED: high duty but the encoder hardly moves (cart blocked? encoder wire?)");
  if (r == CART_OVERRUN) fail("switch not reached where expected (switch broken? FAR_COUNTS wrong?)");
  if (r == CART_WRONG_DIR) fail("encoder runs the wrong way (motor or encoder wires swapped?)");
  if (r == CART_TIMEOUT) fail("cart move took too long");
}

void printStatus() {
  int pot = readPot();
  Serial.print("state: ");
  Serial.println(STATE_NAME[state]);
  Serial.print("cart count ");
  Serial.print(readCount());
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
  Serial.println("=== 102b Trash Cart (encoder position + velocity control, pot-controlled flap) ===");
  Serial.println(" 1 / 2 / 3  go to bin, dump, close     s  STOP      r  reset (or button)");
  Serial.println(" k  measure FAR_COUNTS again   p  status   d  debug cart loop on/off   h  help");
  Serial.println(" j  test: 1500 counts away from home     g  test: back onto the home switch (no flap)");
  Serial.println(" z  the door position NOW = closed (shifts POT_CLOSED / POT_OPEN, until power-off)");
  Serial.println(" o / i  door down / up 0.5 s (only in IDLE or STOPPED), then z to set it as closed");
}

void restart() {
  stopAll();
  jobBin = 0;
  returnBin = 0;
  positionKnown = false;  // after a reset the cart position is unknown: home again
  setCount(0);
  if (abs(POT_OPEN - POT_CLOSED) < 300) {
    fail("POT_CLOSED / POT_OPEN not set (measure with the bring-up x / y)");
    return;
  }
  startFlap(0, S_START_CLOSE);
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% SETUP %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
void setup() {
  pinMode(CART_IN1, OUTPUT);
  digitalWrite(CART_IN1, LOW);  // motors off before anything else
  pinMode(CART_IN2, OUTPUT);
  digitalWrite(CART_IN2, LOW);
  pinMode(WINCH_IN1, OUTPUT);
  digitalWrite(WINCH_IN1, LOW);
  pinMode(WINCH_IN2, OUTPUT);
  digitalWrite(WINCH_IN2, LOW);
  ledcAttach(CART_IN1, PWM_FREQ, PWM_BITS);
  ledcAttach(CART_IN2, PWM_FREQ, PWM_BITS);
  ledcAttach(WINCH_IN1, PWM_FREQ, PWM_BITS);
  ledcAttach(WINCH_IN2, PWM_FREQ, PWM_BITS);
  stopAll();

  Serial.begin(115200);
  pinMode(HOME_SWITCH, INPUT_PULLUP);
  pinMode(FAR_SWITCH, INPUT_PULLUP);
  pinMode(RESET_BUTTON, INPUT_PULLUP);
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  analogReadResolution(12);

  // ---- HARDWARE TIMER interrupt: 1 MHz timer clock, alarm every 1000 us (= 1 ms), auto-reload
  tickTimer = timerBegin(1000000);
  timerAttachInterrupt(tickTimer, &onTickTimer);
  timerAlarm(tickTimer, 1000, true, 0);

  // ---- EXTERNAL HARDWARE interrupts: encoder, limit switches, reset button
  attachInterrupt(digitalPinToInterrupt(ENC_A), encAISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), encBISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(HOME_SWITCH), homeISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(FAR_SWITCH), farISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RESET_BUTTON), resetISR, FALLING);

  delay(1000);
  for (int i = 0; i < 2; i++) swState[i] = digitalRead(SW_PIN[i]) == HIGH;
  farCounts = FAR_COUNTS_HARD;
  calibrateRequested = CALIBRATE_AT_START || (farCounts <= 0);
  printHelp();
  if (WAIT_FOR_R_AT_POWERUP) {
    Serial.println("Power-up: motors stay OFF. Adjust the door with o / i, set it as closed with z,");
    Serial.println("then press the reset button or type r to start (close flap, home, calibrate).");
    enterState(S_STOPPED);
  } else {
    restart();
  }
}

// Winch jog (o / i) in IDLE / STOPPED: the cart stands still; its count is saved and put back
// afterwards because the winch current disturbs the encoder.
bool jogging = false;
uint32_t jogEndMs = 0;
long jogSavedCount = 0;
void stopJog() {
  driveWinch(0);
  jogging = false;
  setCount(jogSavedCount);
  int pot = readPot();
  Serial.print("   winch stopped | pot ");
  Serial.print(pot);
  Serial.print(" = flap ");
  Serial.print(flapPos(pot) * 100, 0);
  Serial.print(" % open (closed target ");
  Serial.print(potClosed);
  Serial.println(")  -> z = this is closed");
}
void startJog(bool lower) {
  if (!jogging) jogSavedCount = readCount();
  int pot = readPot();
  Serial.print(lower ? "   door DOWN (pay out) " : "   door UP (wind in) ");
  Serial.print(WINCH_JOG_MS);
  Serial.print(" ms, pot ");
  Serial.println(pot);
  driveWinch((lower ? WINCH_OPEN_SIGN : -WINCH_OPEN_SIGN) * WINCH_MIN_DUTY);
  jogging = true;
  jogEndMs = nowMs() + WINCH_JOG_MS;
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% LOOP: event checkers + state machine %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
void loop() {
  checkSwitchEvents();
  if (braking && tickMs - brakeStartMs >= BRAKE_MS) {  // end of the short brake: coast
    braking = false;
    if (state != S_MOVE && state != S_HOMING && state != S_CAL_FWD && state != S_CAL_BACK) driveCart(0);
  }
  bool tick = controlTick;
  if (tick) controlTick = false;

  char cmd = checkSerial();
  if (checkResetButton()) cmd = 'r';
  if (jogging && (cmd != 0 || nowMs() >= jogEndMs)) stopJog();  // jog time over, or any key
  if ((cmd == 'o' || cmd == 'i') && (state == S_IDLE || state == S_STOPPED))
    startJog(cmd == 'o');
  else if (cmd == 'o' || cmd == 'i')
    Serial.println("   o / i only in IDLE or STOPPED");
  if (cmd == 's') {
    fail("STOP by user");
    return;
  }
  if (cmd == 'r') {
    Serial.println("RESET");
    restart();
    return;
  }
  if (cmd == 'p') printStatus();
  if (cmd == 'h') printHelp();
  if (cmd == 'd') {
    debugCart = !debugCart;
    Serial.println(debugCart ? "cart debug ON" : "cart debug OFF");
  }
  if (cmd == 'k' && state == S_IDLE) {
    calibrateRequested = true;
    restart();
    return;
  }
  if (cmd == 'z' && (state == S_IDLE || state == S_STOPPED)) {  // the door as it is now = closed
    int pz = readPot();
    if (!potInRange(pz))
      Serial.println("   pot out of range - not set");
    else {
      int shift = pz - potClosed;
      potClosed = pz;
      potOpen += shift;
      Serial.print("   door position now = CLOSED: closed ");
      Serial.print(potClosed);
      Serial.print(", open ");
      Serial.print(potOpen);
      Serial.print(" (shift ");
      Serial.print(shift);
      Serial.println(") - hard-code POT_CLOSED / POT_OPEN to keep it after a power cycle");
    }
  }
  bool info = (cmd == 'p' || cmd == 'h' || cmd == 'd' || cmd == 'z' || cmd == 'o' || cmd == 'i');
  if (cmd != 0 && !info && state == S_STOPPED)
    Serial.println("   stopped - type r (or press reset) first");
  else if (cmd != 0 && !info && state != S_IDLE)
    Serial.println("   busy - type s to stop");

  switch (state) {
    case S_START_CLOSE: {  // close the flap before the cart moves
      if (!tick) break;
      FlapResult r = flapControlStep();
      if (r == FLAP_AT_STOP) {
        learnClosedStop();
        learnFlapTime();
        r = FLAP_DONE;
      } else if (r == FLAP_TIME_UP) {
        Serial.print("   closing stopped by TIME (pot says ");
        Serial.print(lastFlapPos * 100, 0);
        Serial.println(" % open - pot slipping?)");
        if (lastFlapPos < FLAP_TIME_LIMIT_POS)
          r = FLAP_DONE;
        else {
          fail("flap closing took far too long and the pot does not say closed - check the pot / cord");
          break;
        }
      } else if (r == FLAP_DONE)
        learnFlapTime();
      if (r == FLAP_STALL && lastFlapPos < FLAP_CLOSED_OK) r = FLAP_DONE;
      if (r == FLAP_DONE) {
        if (atHome()) {
          syncAtSwitch(HOME_SWITCH);
          if (calibrateRequested)
            startCalibration();
          else
            enterState(S_IDLE);
        } else
          startMove(0, HOME_SWITCH, true, S_HOMING);
      } else if (r == FLAP_STALL)
        fail("winch stalled while closing (cord stuck / flap blocked / pot slipping)");
      else if (r == FLAP_BADPOT)
        fail("pot reading out of range (pot wire?)");
      else if (r == FLAP_WRONG_WAY)
        fail("winch runs the wrong way (flap moves away from its target): flip WINCH_OPEN_SIGN");
      else if (stateMs() > FLAP_TIMEOUT_MS)
        fail("flap did not close in time");
      break;
    }

    case S_HOMING: {  // constant speed back until the home switch
      if (!tick) break;
      CartResult r = cartControlStep();
      if (r == CART_AT_SWITCH) {
        brakeCart();
        syncAtSwitch(HOME_SWITCH);
        if (calibrateRequested)
          startCalibration();
        else
          enterState(S_IDLE);
      } else if (r != CART_MOVING)
        cartFail(r);
      break;
    }

    case S_CAL_FWD: {  // count home -> far (only if FAR_COUNTS is not hard-coded)
      if (!tick) break;
      CartResult r = cartControlStep();
      if (r == CART_AT_SWITCH) {
        brakeCart();
        syncAtSwitch(FAR_SWITCH);
        Serial.print("   FAR_COUNTS now: ");
        Serial.println(farCounts);
        delay(300);
        startMove(0, HOME_SWITCH, false, S_CAL_BACK);
      } else if (r != CART_MOVING)
        cartFail(r);
      break;
    }

    case S_CAL_BACK: {
      if (!tick) break;
      CartResult r = cartControlStep();
      if (r == CART_AT_SWITCH) {
        brakeCart();
        syncAtSwitch(HOME_SWITCH);
        calibrateRequested = false;
        printStatus();
        enterState(S_IDLE);
      } else if (r != CART_MOVING)
        cartFail(r);
      break;
    }

    case S_IDLE:
      if (cmd >= '1' && cmd <= '3') startJob(cmd - '0');
      // test moves without the flap: j = 1500 counts away from home, g = back onto the home switch
      if ((cmd == 'j' || cmd == 'g') && !flapClosed())
        Serial.println("   flap is not closed - no cart move");
      else if (cmd == 'j') {
        if (positionKnown)
          startMove(readCount() + 1500, 0, false, S_MOVE);
        else
          Serial.println("   not homed - type g first");
      } else if (cmd == 'g') {
        if (atHome())
          Serial.println("   already on the home switch");
        else
          startMove(0, HOME_SWITCH, positionKnown ? false : true, S_MOVE);
      }
      break;

    case S_MOVE: {  // position + velocity control
      if (!tick) break;
      CartResult r = cartControlStep();
      if (r == CART_AT_TARGET || r == CART_AT_SWITCH)
        arrive(r);
      else if (r != CART_MOVING)
        cartFail(r);
      break;
    }

    case S_FLAP_OPEN: {
      if (!tick) break;
      FlapResult r = flapControlStep();
      if (r == FLAP_STALL && lastFlapPos > 0.8f) r = FLAP_DONE;
      if (r == FLAP_TIME_UP) {
        Serial.print("   opening stopped by TIME (pot says ");
        Serial.print(lastFlapPos * 100, 0);
        Serial.println(" % open)");
        driveWinch(0);
        enterState(S_FLAP_WAIT);
      } else if (r == FLAP_DONE) {
        learnFlapTime();
        driveWinch(0);
        enterState(S_FLAP_WAIT);
      } else if (r == FLAP_STALL)
        fail("winch stalled while opening (flap stuck? WINCH_OPEN_SIGN wrong?)");
      else if (r == FLAP_BADPOT)
        fail("pot reading out of range (pot wire?)");
      else if (r == FLAP_WRONG_WAY)
        fail("winch runs the wrong way (flap moves away from its target): flip WINCH_OPEN_SIGN");
      else if (stateMs() > FLAP_TIMEOUT_MS) {
        Serial.println("   flap did not open in time - closing");
        startFlap(0, S_FLAP_CLOSE);
      }
      break;
    }

    case S_FLAP_WAIT:
      if (stateMs() >= DUMP_WAIT_MS) startFlap(0, S_FLAP_CLOSE);
      break;

    case S_FLAP_CLOSE: {
      if (!tick) break;
      FlapResult r = flapControlStep();
      if (r == FLAP_AT_STOP) {
        learnClosedStop();
        learnFlapTime();
        r = FLAP_DONE;
      } else if (r == FLAP_TIME_UP) {
        Serial.print("   closing stopped by TIME (pot says ");
        Serial.print(lastFlapPos * 100, 0);
        Serial.println(" % open - pot slipping?)");
        if (lastFlapPos < FLAP_TIME_LIMIT_POS)
          r = FLAP_DONE;
        else {
          fail("flap closing took far too long and the pot does not say closed - check the pot / cord");
          break;
        }
      } else if (r == FLAP_DONE)
        learnFlapTime();
      if (r == FLAP_STALL && lastFlapPos < FLAP_CLOSED_OK) r = FLAP_DONE;
      if (r == FLAP_DONE) {
        long c = readCount();
        if (c != flapSavedCount) {
          Serial.print("   encoder noise during the flap: ");
          Serial.print(c - flapSavedCount);
          Serial.println(" counts, position restored");
        }
        setCount(flapSavedCount);
        int finished = jobBin;
        jobBin = 0;
        if (finished > 0 && !atHome()) {  // drive back to the home switch, then report "Bin n done"
          Serial.print("   bin ");
          Serial.print(finished);
          Serial.println(" emptied - back to home");
          returnBin = finished;
          startMove(0, HOME_SWITCH, false, S_MOVE);
        } else {
          if (finished > 0) {
            Serial.print("Bin ");
            Serial.print(finished);
            Serial.println(" done.");
          }
          enterState(S_IDLE);
        }
      } else if (r == FLAP_STALL)
        fail("winch stalled while closing (cord stuck / flap blocked / pot slipping)");
      else if (r == FLAP_BADPOT)
        fail("pot reading out of range (pot wire?)");
      else if (r == FLAP_WRONG_WAY)
        fail("winch runs the wrong way (flap moves away from its target): flip WINCH_OPEN_SIGN");
      else if (stateMs() > FLAP_TIMEOUT_MS)
        fail("flap did not close in time");
      break;
    }

    case S_STOPPED: break;
  }
}
