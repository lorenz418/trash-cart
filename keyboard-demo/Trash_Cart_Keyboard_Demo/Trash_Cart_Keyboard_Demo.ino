/*
  102b Trash Cart - KEYBOARD DEMO (manual control, no camera)
  MEC ENG 102B, Group 24
  Board: ESP32 DevKitC V4, Arduino IDE, ESP32 board package 3.x

  Same pins, same constants and the same cart / hinge control loops as Trash_Cart_Main.ino.
  What is different: nothing runs by itself. Every motion is started (and can be stopped) by one key.
  The keys come over USB serial, one character each, from keyboard_gui.html (or typed in the Serial Monitor).

  KEYS
    1 / 2 / 3   cart drives to slot 1 (home switch) / 2 (middle) / 3 (far switch). Cart only, hinge untouched.
    h           home: drive onto the home switch, encoder = 0
    a / d       jog the cart toward home / away from home WHILE the key is held (the GUI repeats the key;
                the cart ramps down when the key stops coming for JOG_DEADMAN_MS, or on q)
    w           open the hinge (pot control, stops by itself at "open")
    s           close the hinge (pot control, stops by itself at "closed" / on its stop)
    e           dump cycle: open, hold DUMP_HOLD_MS, close again
    x           STOP THE HINGE NOW: winch off, hinge stays where it is (checked first, in every state)
    SPACE or 0  STOP EVERYTHING: both motors off (the reset button on pin 27 does the same)
    o / i       nudge the hinge down / up for WINCH_NUDGE_MS without the pot (to adjust it by hand)
    z           the hinge position NOW = closed (shifts POT_CLOSED / POT_OPEN until power-off)
    l           cart lock on / off (lock on = the cart only drives with the hinge closed)
    p  status   ?  help   + / -  telemetry lines for the GUI on / off

  POWER-UP: nothing moves. The cart is "not homed" until it touched the home switch (press h).
    Slot 1 and slot 3 work without homing (they stop on the switches), slot 2 needs h first.

  SAFETY: same checks as the main program (cart stall, wrong direction, switch not found, timeout, pot out of
    range, winch stall, hinge time check, hinge timeout). A fault switches both motors off, prints "!! reason"
    and goes back to READY - there is no reset sequence, the next key simply starts the next motion.
    The cart never moves while the hinge moves, and the hinge never moves while the cart moves.

  STATE MACHINE: switch-case in loop().  INTERRUPTS: hardware timer 1 kHz, external interrupts on the encoder,
    the limit switches and the reset button (all as in the main program).
*/

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% PINS %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
#define HOME_SWITCH  18  // Omron D2F wired NC: COM to GND, NC to pin -> HIGH = pressed (or wire broken)
#define FAR_SWITCH   19
#define RESET_BUTTON 27  // push button to GND -> LOW = pressed (optional): here = STOP EVERYTHING
#define POT          35  // hinge pot wiper (ADC1, input-only pin)
#define ENC_A        25  // cart encoder A
#define ENC_B        26  // cart encoder B
#define CART_IN1     16  // DRV8871 cart: PWM on IN1 = forward (away from home)
#define CART_IN2     17
#define WINCH_IN1    32  // DRV8871 winch
#define WINCH_IN2    33

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% CONSTANTS (same values as Trash_Cart_Main) %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
// ---- cart position: encoder counts, 0 = home switch, + = away from home
long FAR_COUNTS_HARD = 30845;                      // home -> far (re-measured on every clean run home -> far)
const float BIN_FRACTION[4] = {0, 0.0, 0.5, 1.0};  // slot 1 = home, slot 2 = middle, slot 3 = far
const long BIN_OFFSET[4] = {0, 0, 0, 0};           // fine tuning in counts (+ = further from home)

// ---- cart profile (counts/s, counts/s^2)
const float V_MAX = 2880;              // cruise speed of a slot move (main program: 2400, +20 % for the demo)
const float V_JOG = 1800;              // cruise speed while a / d is held (was 1500, +20 %)
const float V_MIN = 500;               // approach speed for the last part
const float V_HOME = 600;              // speed toward a switch while the position is unknown
const float V_SWITCH = 600;            // approach speed onto a switch
const float ACCEL = 3000;              // speed-up (gentle: the belt slips in its clamps under hard pulls)
const float DECEL = 3000;              // slow-down toward the target
const long POS_TOL = 25;               // target reached within this many counts
const long SWITCH_SLOW_COUNTS = 3000;  // creep the last 3000 counts before an expected switch (encoder drift)
const long OVERRUN_COUNTS = 12000;     // switch still not found this far past where expected = fault
const float FAR_PLAUSIBLE = 0.15;      // a far count more than 15 % off FAR_COUNTS_HARD is ignored

// ---- cart velocity loop (duty 0..255)
const float DUTY_ZERO = 139;
const float COUNTS_PER_DUTY = 33.0;
const float KP_V = 0.02;
const float KI_V = 0.06;
const float I_LIMIT = 40;
const int DUTY_KICK = 190;
const float ROLLING_SPEED = 250;
const int DUTY_MAX = 250;
const unsigned long STALL_TIME_MS = 600;
const unsigned long MOVE_TIMEOUT_MS = 60000;
const unsigned long SWITCH_DEBOUNCE_MS = 5;
const unsigned long JOG_DEADMAN_MS = 350;  // a / d must be repeated at least this often, else the cart ramps down

// ---- hinge / winch (pot position control)
const int WINCH_OPEN_SIGN = -1;  // 32 = winch UP (closes), 33 = DOWN (opens)
const int POT_CLOSED = 1220;     // closing target ('z' sets it live)
const int POT_OPEN = 2321;       // hinge open
const int WINCH_MAX_DUTY = 255;
const int WINCH_MIN_DUTY = 200;
const float FLAP_SLOW_ZONE = 0.10;
const float FLAP_TOL = 0.015;
const float FLAP_CLOSED_OK = 0.10;  // cart lock: the cart may drive when the hinge is within 10 % of closed
const unsigned long FLAP_TIMEOUT_MS = 60000;
const unsigned long STALL_MS = 1500;
const int STALL_COUNTS = 12;
const unsigned long STALL_IGNORE_MS = 4000;
const unsigned long OPEN_STALL_IGNORE_MS = 5000;
const int POT_RANGE_MARGIN = 400;
const float STOP_ZONE = 0.15;  // hinge-on-its-stop detection while closing
const unsigned long STOP_MS = 1000;
const int STOP_COUNTS = 8;
const float POT_SLOW_ALPHA = 0.05;
const int CLOSED_MARGIN = 23;
const int LEARN_LIMIT = 250;
const float FLAP_TIME_FACTOR = 1.25;  // hinge time check (2nd measurement)
const unsigned long FLAP_TIME_EXTRA_MS = 2000;
const float FLAP_TIME_LIMIT_POS = 0.30;
const unsigned long DUMP_HOLD_MS = 3000;   // 'e': hinge stays open this long
const unsigned long WINCH_NUDGE_MS = 500;  // one 'o' / 'i'

const int PWM_FREQ = 20000, PWM_BITS = 8;
const int POT_SAMPLES = 64;             // no capacitor on pin 35: average + low-pass
const float POT_ALPHA = 0.3;
const uint32_t CONTROL_PERIOD_MS = 10;  // cart and hinge loops at 100 Hz
const float DT = CONTROL_PERIOD_MS / 1000.0f;
const uint32_t TELEMETRY_MS = 100;      // "@T,..." line for the GUI, 10 per second

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% STATES %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
enum State { S_READY, S_GOTO, S_HOMING, S_JOG, S_HINGE_OPEN, S_HINGE_HOLD, S_HINGE_CLOSE, S_HINGE_NUDGE };
const char* STATE_KEY[] = {"READY",         "GOTO_SLOT",  "HOMING",        "JOG",
                           "HINGE_OPENING", "HINGE_HOLD", "HINGE_CLOSING", "HINGE_NUDGE"};
const char* STATE_NAME[] = {
    "READY: waiting for a key",     "CART: driving to a slot", "CART: driving home",           "CART: jog (key held)",
    "HINGE: opening (pot control)", "HINGE: open, holding",    "HINGE: closing (pot control)", "HINGE: nudge"};
enum FlapResult { FLAP_MOVING, FLAP_DONE, FLAP_AT_STOP, FLAP_TIME_UP, FLAP_STALL, FLAP_BADPOT, FLAP_WRONG_WAY };
enum CartResult {
  CART_MOVING,
  CART_AT_TARGET,
  CART_AT_SWITCH,
  CART_HIT_END,
  CART_STALL,
  CART_OVERRUN,
  CART_WRONG_DIR,
  CART_TIMEOUT
};
State state = S_READY;
uint32_t stateStartMs = 0;

long farCounts = 0;          // home -> far in counts (hard-coded, then measured)
bool positionKnown = false;  // true once the cart has touched a limit switch
bool interlock = true;       // cart lock: cart only drives with the hinge closed ('l' toggles)
bool telemetryOn = false;    // '+' / '-'
bool dumpCycle = false;      // 'e': open -> hold -> close
int gotoSlotN = 0;           // slot of the running slot move
int jogDir = 0;              // -1 toward home, +1 away from home
uint32_t jogRefreshMs = 0;   // last time the jog key came in
uint32_t nudgeStartMs = 0;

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
int cartDutyNow = 0, winchDutyNow = 0;  // what the motors get right now (for the telemetry)
void driveCart(int d) {                 // d > 0 forward (away from home), d < 0 back, 0 = COAST (both LOW)
  if (d > 255) d = 255;
  if (d < -255) d = -255;
  cartDutyNow = d;
  if (d > 0) {
    ledcWrite(CART_IN1, d);
    ledcWrite(CART_IN2, 0);
  } else if (d < 0) {
    ledcWrite(CART_IN1, 0);
    ledcWrite(CART_IN2, -d);
  } else {
    ledcWrite(CART_IN1, 0);
    ledcWrite(CART_IN2, 0);
  }
}
void driveWinch(int d) {  // 0 = COAST (both LOW): the worm gear holds the hinge
  winchDutyNow = d;
  if (d > 0) {
    ledcWrite(WINCH_IN1, d);
    ledcWrite(WINCH_IN2, 0);
  } else if (d < 0) {
    ledcWrite(WINCH_IN1, 0);
    ledcWrite(WINCH_IN2, -d);
  } else {
    ledcWrite(WINCH_IN1, 0);
    ledcWrite(WINCH_IN2, 0);
  }
}
void stopAll() {
  driveCart(0);
  driveWinch(0);
}
// Stop the cart at a target / switch: actively brake (both inputs HIGH) for BRAKE_MS, then coast
const uint32_t BRAKE_MS = 250;
bool braking = false;
uint32_t brakeStartMs = 0;
void brakeCart() {
  ledcWrite(CART_IN1, 255);
  ledcWrite(CART_IN2, 255);
  cartDutyNow = 0;
  braking = true;
  brakeStartMs = tickMs;
}

bool cartDriving() { return state == S_GOTO || state == S_HOMING || state == S_JOG; }
bool hingeBusy() {
  return state == S_HINGE_OPEN || state == S_HINGE_HOLD || state == S_HINGE_CLOSE || state == S_HINGE_NUDGE;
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

// ONE character = ONE command (no waiting for the end of the line, so x and SPACE act at once).
// Line ends are ignored, so typing a letter + Enter in the Serial Monitor works too.
char checkSerial() {
  if (!Serial.available()) return 0;
  char c = Serial.read();
  if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
  return (c == '\n' || c == '\r' || c == '\t') ? 0 : c;
}

// a refused key: print the reason, but not over and over while the key is held
void note(const char* msg) {
  static const char* lastMsg = NULL;
  static uint32_t lastNoteMs = 0;
  if (msg == lastMsg && nowMs() - lastNoteMs < 1500) return;
  lastMsg = msg;
  lastNoteMs = nowMs();
  Serial.print("   ");
  Serial.println(msg);
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% CART CONTROL (position profile + velocity PI) %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
long targetCount = 0;        // where the move ends (or aims, for a switch move)
int moveSwitch = 0;          // 0 = position move, HOME_SWITCH / FAR_SWITCH = stop on that switch
bool velocityOnly = false;   // position unknown: constant speed toward the switch
float moveVmax = V_MAX;      // cruise speed of this move
bool rampStop = false;       // jog key released: ramp the speed down, then stop
bool cleanFromHome = false;  // this move started on the home switch (only then a far arrival measures FAR_COUNTS)
float vRef = 0, vMeas = 0, iTerm = 0;
long lastCount = 0;
int lastDuty = 0;
uint32_t moveStartMs = 0, slowSinceMs = 0;
bool rolling = false;
int wrongDirTicks = 0;

void enterState(State s) {
  state = s;
  stateStartMs = nowMs();
  Serial.print("[STATE] ");
  Serial.println(STATE_NAME[s]);
}
uint32_t stateMs() { return nowMs() - stateStartMs; }

// start a cart move, or re-aim a running one (then the speed carries over: no jerk)
void startMove(long target, int sw, bool velOnly, float vmax, State s) {
  bool wasDriving = cartDriving();
  cleanFromHome = !wasDriving && atHome();
  targetCount = target;
  moveSwitch = sw;
  velocityOnly = velOnly;
  moveVmax = vmax;
  rampStop = false;
  if (!wasDriving) {
    vRef = 0;
    iTerm = 0;
    lastCount = readCount();
    vMeas = 0;
    lastDuty = 0;
    rolling = false;
  }
  moveStartMs = nowMs();
  slowSinceMs = nowMs();
  wrongDirTicks = 0;
  Serial.print("   cart from ");
  Serial.print(readCount());
  Serial.print(" to ");
  if (velOnly)
    Serial.println(sw == HOME_SWITCH ? "the home switch (slow, position unknown)"
                                     : "the far switch (slow, position unknown)");
  else {
    Serial.print(target);
    Serial.println(sw ? " (stops on the switch)" : "");
  }
  if (state != s)
    enterState(s);
  else
    stateStartMs = nowMs();
}

// one 10 ms step: returns what happened
CartResult cartControlStep() {
  long c = readCount();
  float v = (c - lastCount) / DT;
  lastCount = c;
  vMeas += 0.5f * (v - vMeas);  // light filter on the measured speed

  // switch reached?
  if (moveSwitch == HOME_SWITCH && atHome()) return CART_AT_SWITCH;
  if (moveSwitch == FAR_SWITCH && atFar()) return CART_AT_SWITCH;
  // position move that runs onto an end switch (encoder drift): stop there instead of pushing against it
  if (moveSwitch == 0 && ((vRef > 0 && atFar()) || (vRef < 0 && atHome()))) return CART_HIT_END;

  // ---- position loop -> speed set-point
  float vTarget;
  long err = targetCount - c;
  if (rampStop) {
    if (fabsf(vRef) <= V_MIN) return CART_AT_TARGET;  // slow enough: stop
    vTarget = 0;
  } else if (velocityOnly) {
    vTarget = (moveSwitch == FAR_SWITCH) ? V_HOME : -V_HOME;
  } else if (moveSwitch != 0) {
    // switch move: slow down toward the expected switch position, then creep on until the switch
    int dir = (moveSwitch == FAR_SWITCH) ? +1 : -1;
    float dist = dir * (float)err - SWITCH_SLOW_COUNTS;
    if (dist < 0) dist = 0;
    float mag = sqrtf(2.0f * DECEL * dist);
    if (mag > moveVmax) mag = moveVmax;
    if (mag < V_SWITCH) mag = V_SWITCH;
    vTarget = dir * mag;
  } else {
    if (labs(err) <= POS_TOL) return CART_AT_TARGET;
    float vBrake = sqrtf(2.0f * DECEL * fabsf((float)err));  // can still stop in the distance left
    float mag = vBrake < moveVmax ? vBrake : moveVmax;
    if (mag < V_MIN) mag = V_MIN;
    vTarget = (err > 0) ? mag : -mag;
  }
  float dv = vTarget - vRef, step = ACCEL * DT;  // acceleration limit
  if (dv > step) dv = step;
  if (dv < -step) dv = -step;
  vRef += dv;
  if (!rampStop && fabsf(vRef) < V_MIN && fabsf(vTarget) >= V_MIN) vRef = (vTarget > 0) ? V_MIN : -V_MIN;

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

  // ---- safety checks
  if (fabsf(vMeas) > ROLLING_SPEED * 2 && (vMeas > 0) != (vRef > 0)) {  // must last 200 ms
    if (++wrongDirTicks > 20) return CART_WRONG_DIR;
  } else
    wrongDirTicks = 0;
  if (abs(lastDuty) >= DUTY_KICK && fabsf(vMeas) < ROLLING_SPEED) {
    if (nowMs() - slowSinceMs > STALL_TIME_MS) return CART_STALL;
  } else
    slowSinceMs = nowMs();
  if (moveSwitch == FAR_SWITCH && farCounts > 0 && positionKnown && c > farCounts + OVERRUN_COUNTS) return CART_OVERRUN;
  if (moveSwitch == HOME_SWITCH && positionKnown && c < -OVERRUN_COUNTS) return CART_OVERRUN;
  if (nowMs() - moveStartMs > MOVE_TIMEOUT_MS) return CART_TIMEOUT;
  return CART_MOVING;
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% HINGE (pot, analog sensor) %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
int readPotN(int n) {
  long sum = 0;
  for (int i = 0; i < n; i++) sum += analogRead(POT);
  return sum / n;
}
int readPot() { return readPotN(POT_SAMPLES); }
int potClosed = POT_CLOSED, potOpen = POT_OPEN;  // used values: shifted when the hinge is found on its stop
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
uint32_t flapLimitMs() {          // time limit for the running hinge move (0 = no time check)
  int d = (flapTarget > 0.5f) ? 1 : 0;
  if (flapMsPerUnit[d] <= 0 || flapStartErr < FLAP_TIME_LIMIT_POS) return 0;
  return (uint32_t)(flapMsPerUnit[d] * flapStartErr * FLAP_TIME_FACTOR) + FLAP_TIME_EXTRA_MS;
}
// HINGE POSITION CONTROL: P controller with minimum duty and dead band, 100 Hz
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
  // closing near closed: the hinge lies on its stop when the slow-filtered pot stops moving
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
  // wrong way: the hinge moved more than 10 % AWAY from its target since the start
  if (fabs(e) > flapStartErr + 0.10f) {
    driveWinch(0);
    return FLAP_WRONG_WAY;
  }
  return FLAP_MOVING;
}

// The winch current disturbs the encoder (about -2800 counts in 2 s with the cart standing).
// The cart never moves while the hinge works, so its count is saved here and put back when the hinge stops.
long flapSavedCount = 0;
void restoreCount() {
  long c = readCount();
  if (c != flapSavedCount) {
    Serial.print("   encoder noise during the hinge move: ");
    Serial.print(c - flapSavedCount);
    Serial.println(" counts, position restored");
  }
  setCount(flapSavedCount);
}
void startFlap(float target, State s) {
  if (!hingeBusy()) flapSavedCount = readCount();
  flapTarget = target;
  flapStartMs = nowMs();
  stallRefPot = readPot();
  stallRefMs = nowMs();
  potFiltStart = true;
  flapStartErr = fabs(target - flapPos(stallRefPot));
  enterState(s);
}

// a hinge move ended normally: print its time, compare, learn (only full moves)
void learnFlapTime() {
  int d = (flapTarget > 0.5f) ? 1 : 0;
  uint32_t ms = nowMs() - flapStartMs;
  Serial.print(d ? "   hinge OPENED in " : "   hinge CLOSED in ");
  Serial.print(ms / 1000.0f, 1);
  Serial.print(" s");
  uint32_t lim = flapLimitMs();
  if (lim > 0) {
    Serial.print(" (expected ");
    Serial.print(flapMsPerUnit[d] * flapStartErr / 1000.0f, 1);
    Serial.print(" s)");
  }
  Serial.println();
  if (flapStartErr < 0.5f) return;
  float per = ms / flapStartErr;
  flapMsPerUnit[d] = (flapMsPerUnit[d] <= 0) ? per : 0.5f * (flapMsPerUnit[d] + per);
}

// the hinge was found on its stop: shift POT_CLOSED / POT_OPEN with the pot (slip / backlash)
void learnClosedStop() {
  int stopPot = (int)(potSlow + 0.5f);
  int dirOpen = (POT_OPEN > POT_CLOSED) ? 1 : -1;
  int newClosed = stopPot + dirOpen * CLOSED_MARGIN;
  Serial.print("   hinge on its stop at pot ");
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

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% SERVICE FUNCTIONS: stop, fault, arrival %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
// fault: both motors off, reason printed ("!!" lines are shown red in the GUI), back to READY
void fail(const char* why) {
  bool hinge = hingeBusy();
  stopAll();
  if (hinge) setCount(flapSavedCount);
  dumpCycle = false;
  Serial.print("!! ");
  Serial.println(why);
  enterState(S_READY);
}

// SPACE / reset button: everything off, at once
void stopEverything() {
  bool hinge = hingeBusy();
  stopAll();
  braking = false;
  if (hinge) setCount(flapSavedCount);
  dumpCycle = false;
  Serial.println("STOP: both motors off");
  if (state != S_READY) enterState(S_READY);
}

// x: the hinge stops where it is. The winch is switched off first, whatever the state is.
void stopHinge() {
  driveWinch(0);
  if (!hingeBusy()) {
    note("x: the hinge is not moving (winch is off)");
    return;
  }
  bool wasClosing = (state == S_HINGE_CLOSE);
  dumpCycle = false;
  setCount(flapSavedCount);
  int pot = readPot();
  float p = flapPos(pot);
  Serial.print("HINGE STOPPED by x at ");
  Serial.print(p * 100, 0);
  Serial.print(" % open (pot ");
  Serial.print(pot);
  Serial.println(")");
  if (wasClosing && interlock && p >= FLAP_CLOSED_OK)
    Serial.println("   the cart is locked while the hinge reads open: z = this position is closed, l = lock off");
  enterState(S_READY);
}

long binTarget(int n) { return (long)(BIN_FRACTION[n] * farCounts) + BIN_OFFSET[n]; }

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
    if (cleanFromHome && positionKnown && plausible) {
      farCounts = c;
      Serial.println(" -> FAR_COUNTS updated");
    } else {  // not one clean run from home: trust the stored length, correct the count
      Serial.println(" -> count set to FAR_COUNTS");
      if (farCounts > 0) {
        setCount(farCounts);
        positionKnown = true;
      }
    }
  }
}

// slot the cart stands on right now (0 = between slots)
int slotNow() {
  if (atHome()) return 1;
  if (atFar()) return 3;
  if (positionKnown && labs(readCount() - binTarget(2)) <= 4 * POS_TOL) return 2;
  return 0;
}

void arrive(CartResult r) {
  State was = state;
  brakeCart();
  if (r == CART_AT_SWITCH) syncAtSwitch(moveSwitch);
  if (was == S_GOTO) {
    Serial.print("Slot ");
    Serial.print(gotoSlotN);
    Serial.println(" reached.");
  } else if (was == S_HOMING)
    Serial.println("Home reached.");
  else {
    Serial.print("   jog stopped at count ");
    Serial.println(readCount());
  }
  enterState(S_READY);
}

void cartFail(CartResult r) {
  if (r == CART_HIT_END) {
    brakeCart();
    cleanFromHome = false;
    syncAtSwitch(atHome() ? HOME_SWITCH : FAR_SWITCH);
    fail("cart ran onto an end switch before its target (encoder drift) - position corrected, send the slot again");
    return;
  }
  if (r == CART_STALL) fail("cart STALLED: high duty but the encoder hardly moves (cart blocked? encoder wire?)");
  if (r == CART_OVERRUN) fail("switch not reached where expected (switch broken? FAR_COUNTS wrong?)");
  if (r == CART_WRONG_DIR) fail("encoder runs the wrong way (motor or encoder wires swapped?)");
  if (r == CART_TIMEOUT) fail("cart move took too long");
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% SERVICE FUNCTIONS: the key commands %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
// may the cart start a move now? (a running cart move may always be re-aimed)
bool cartMayMove() {
  if (cartDriving()) return true;
  if (hingeBusy()) {
    note("the hinge is moving - press x to stop it first");
    return false;
  }
  if (atHome() && atFar()) {
    fail("home AND far switch read pressed: wiring (NC) or a broken wire");
    return false;
  }
  if (interlock && !flapClosed()) {
    note("cart locked: the hinge is not closed.  s = close it,  z = this position is closed,  l = lock off");
    return false;
  }
  if (atHome()) {
    setCount(0);
    positionKnown = true;
  }  // standing on the home switch = position 0
  return true;
}

void gotoSlot(int n) {
  if (!cartMayMove()) return;
  bool standing = !cartDriving();
  gotoSlotN = n;
  if (n == 1) {
    if (standing && atHome()) {
      Serial.println("Slot 1 reached. (already there)");
      return;
    }
    startMove(0, HOME_SWITCH, !positionKnown, V_MAX, S_GOTO);
  } else if (n == 3) {
    if (standing && atFar()) {
      Serial.println("Slot 3 reached. (already there)");
      return;
    }
    startMove(farCounts, FAR_SWITCH, !(positionKnown && farCounts > 0), V_MAX, S_GOTO);
  } else {
    if (!positionKnown) {
      note("slot 2 needs a homed cart - press h first");
      return;
    }
    long t = binTarget(2);
    if (standing && labs(readCount() - t) <= POS_TOL) {
      Serial.println("Slot 2 reached. (already there)");
      return;
    }
    startMove(t, 0, false, V_MAX, S_GOTO);
  }
}

void goHome() {
  if (!cartMayMove()) return;
  if (!cartDriving() && atHome()) {
    Serial.println("Home reached. (already on the home switch, count = 0)");
    return;
  }
  startMove(0, HOME_SWITCH, !positionKnown, V_MAX, S_HOMING);
}

// a / d: called again and again while the key is held
void jog(int dir) {
  if (state == S_JOG && jogDir == dir && !rampStop) {
    jogRefreshMs = nowMs();
    return;
  }
  if (!cartMayMove()) return;
  if (!cartDriving() && dir < 0 && atHome()) {
    note("already on the home switch");
    return;
  }
  if (!cartDriving() && dir > 0 && atFar()) {
    note("already on the far switch");
    return;
  }
  jogDir = dir;
  jogRefreshMs = nowMs();
  bool known = positionKnown && farCounts > 0;
  startMove(dir < 0 ? 0 : farCounts, dir < 0 ? HOME_SWITCH : FAR_SWITCH, !known, V_JOG, S_JOG);
}

// w / s / e
void hingeCommand(bool open, bool cycle) {
  if (cartDriving()) {
    note("the cart is moving - stop it first (SPACE), then move the hinge");
    return;
  }
  if (abs(POT_OPEN - POT_CLOSED) < 300) {
    fail("POT_CLOSED / POT_OPEN not set");
    return;
  }
  if (open && state == S_HINGE_OPEN) {
    dumpCycle = cycle;
    return;
  }  // already opening
  if (open && state == S_HINGE_HOLD) {  // already open
    if (!cycle) {
      dumpCycle = false;
      restoreCount();
      Serial.println("Hinge open.");
      enterState(S_READY);
    }
    return;
  }
  if (!open && state == S_HINGE_CLOSE) return;  // already closing
  if (state == S_HINGE_NUDGE) driveWinch(0);
  dumpCycle = cycle;
  if (cycle) Serial.println("   dump cycle: open, hold, close (x stops the hinge at any time)");
  startFlap(open ? 1 : 0, open ? S_HINGE_OPEN : S_HINGE_CLOSE);
}

// o / i: short winch pulse without the pot
void nudge(bool lower) {
  if (cartDriving()) {
    note("the cart is moving - stop it first (SPACE)");
    return;
  }
  if (hingeBusy() && state != S_HINGE_NUDGE) {
    note("the hinge is moving - press x first");
    return;
  }
  if (state != S_HINGE_NUDGE) {
    flapSavedCount = readCount();
    enterState(S_HINGE_NUDGE);
  }
  Serial.println(lower ? "   hinge DOWN (pay out) nudge" : "   hinge UP (wind in) nudge");
  driveWinch((lower ? WINCH_OPEN_SIGN : -WINCH_OPEN_SIGN) * WINCH_MIN_DUTY);
  nudgeStartMs = nowMs();
}

void setClosedHere() {
  if (state != S_READY) {
    note("z only while nothing moves");
    return;
  }
  int pz = readPot();
  if (!potInRange(pz)) {
    Serial.println("   pot out of range - not set");
    return;
  }
  int shift = pz - potClosed;
  potClosed = pz;
  potOpen += shift;
  Serial.print("   hinge position now = CLOSED: closed ");
  Serial.print(potClosed);
  Serial.print(", open ");
  Serial.print(potOpen);
  Serial.print(" (shift ");
  Serial.print(shift);
  Serial.println(")");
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
  Serial.print(" = hinge ");
  Serial.print(flapPos(pot) * 100, 0);
  Serial.print(" % open");
  Serial.print(" (closed ");
  Serial.print(potClosed);
  Serial.print(", open ");
  Serial.print(potOpen);
  Serial.println(")");
  Serial.print("slots: 1 = 0, 2 = ");
  Serial.print(binTarget(2));
  Serial.print(", 3 = ");
  Serial.print(farCounts);
  Serial.print(" | cart lock ");
  Serial.println(interlock ? "ON" : "OFF");
}

void printHelp() {
  Serial.println();
  Serial.println("=== 102b Trash Cart - KEYBOARD DEMO ===");
  Serial.println(" 1 / 2 / 3  cart to slot      h  home            a / d  jog cart home / far (hold)");
  Serial.println(" w  open hinge    s  close hinge    e  dump cycle (open, hold, close)");
  Serial.println(" x  STOP HINGE    SPACE or 0  STOP EVERYTHING");
  Serial.println(" o / i  nudge hinge down / up   z  hinge now = closed   l  cart lock on/off   p  status   ?  help");
}

// "@T,state,count,far,homed,homeSw,farSw,pot,hinge%,speed,cartDuty,winch,lock,slot,target,cycle" for the GUI
void sendTelemetry() {
  bool control = (state == S_HINGE_OPEN || state == S_HINGE_CLOSE) && !potFiltStart;
  int pot = control ? (int)(potFilt + 0.5f) : readPotN(8);  // short read: do not hold up the cart loop
  int winch = winchDutyNow * WINCH_OPEN_SIGN;               // + = opening, - = closing
  long target = (state == S_GOTO || state == S_HOMING) ? targetCount : -1;
  Serial.printf("@T,%s,%ld,%ld,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%ld,%d\n", STATE_KEY[state], readCount(), farCounts,
                positionKnown ? 1 : 0, atHome() ? 1 : 0, atFar() ? 1 : 0, pot, (int)lroundf(flapPos(pot) * 100),
                cartDriving() ? (int)vMeas : 0, cartDutyNow, winch, interlock ? 1 : 0, slotNow(), target,
                dumpCycle ? 1 : 0);
}

void handleCommand(char cmd) {
  switch (cmd) {
    case 0: return;
    case 'x': stopHinge(); break;  // first: the hinge interrupt
    case ' ':
    case '0': stopEverything(); break;
    case '1':
    case '2':
    case '3': gotoSlot(cmd - '0'); break;
    case 'h': goHome(); break;
    case 'a': jog(-1); break;
    case 'd': jog(+1); break;
    case 'q':
      if (state == S_JOG) rampStop = true;
      break;  // jog key released
    case 'w': hingeCommand(true, false); break;
    case 's': hingeCommand(false, false); break;
    case 'e': hingeCommand(true, true); break;
    case 'o': nudge(true); break;
    case 'i': nudge(false); break;
    case 'z': setClosedHere(); break;
    case 'l':
      interlock = !interlock;
      Serial.println(interlock ? "   cart lock ON (cart only drives with the hinge closed)"
                               : "   cart lock OFF (cart drives with any hinge position - watch the bins!)");
      break;
    case 'p': printStatus(); break;
    case '?': printHelp(); break;
    case '+': telemetryOn = true; break;
    case '-': telemetryOn = false; break;
    default: note("unknown key - type ? for the list"); break;
  }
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
  printHelp();
  Serial.println("Power-up: nothing moves. Press h to home the cart (slot 2 needs it).");
  enterState(S_READY);
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% LOOP: event checkers + state machine %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
void loop() {
  checkSwitchEvents();
  if (braking && tickMs - brakeStartMs >= BRAKE_MS) {  // end of the short brake: coast
    braking = false;
    if (!cartDriving()) driveCart(0);
  }
  bool tick = controlTick;
  if (tick) controlTick = false;

  char cmd = checkSerial();
  if (checkResetButton()) cmd = ' ';
  handleCommand(cmd);

  static uint32_t lastTelemetryMs = 0;
  if (telemetryOn && nowMs() - lastTelemetryMs >= TELEMETRY_MS) {
    lastTelemetryMs = nowMs();
    sendTelemetry();
  }

  // jog dead-man: the key is no longer repeated (released, GUI closed, cable out) -> ramp down and stop
  if (state == S_JOG && !rampStop && nowMs() - jogRefreshMs > JOG_DEADMAN_MS) rampStop = true;

  switch (state) {
    case S_READY: break;

    case S_JOG:  // same control loop as the other cart moves
    case S_GOTO:
    case S_HOMING: {
      if (!tick) break;
      CartResult r = cartControlStep();
      if (r == CART_AT_TARGET || r == CART_AT_SWITCH)
        arrive(r);
      else if (r != CART_MOVING)
        cartFail(r);
      break;
    }

    case S_HINGE_OPEN: {
      if (!tick) break;
      FlapResult r = flapControlStep();
      if (r == FLAP_STALL && lastFlapPos > 0.8f) r = FLAP_DONE;
      if (r == FLAP_TIME_UP) {
        Serial.print("   opening stopped by TIME (pot says ");
        Serial.print(lastFlapPos * 100, 0);
        Serial.println(" % open)");
        r = FLAP_DONE;
      } else if (r == FLAP_DONE)
        learnFlapTime();
      if (r == FLAP_DONE) {
        driveWinch(0);
        if (dumpCycle)
          enterState(S_HINGE_HOLD);
        else {
          restoreCount();
          Serial.println("Hinge open.");
          enterState(S_READY);
        }
      } else if (r == FLAP_STALL)
        fail("winch stalled while opening (hinge stuck? WINCH_OPEN_SIGN wrong?)");
      else if (r == FLAP_BADPOT)
        fail("pot reading out of range (pot wire?) - o / i still move the hinge");
      else if (r == FLAP_WRONG_WAY)
        fail("winch runs the wrong way (hinge moves away from its target): flip WINCH_OPEN_SIGN");
      else if (stateMs() > FLAP_TIMEOUT_MS)
        fail("hinge did not open in time");
      break;
    }

    case S_HINGE_HOLD:
      if (stateMs() >= DUMP_HOLD_MS) startFlap(0, S_HINGE_CLOSE);
      break;

    case S_HINGE_CLOSE: {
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
          fail("hinge closing took far too long and the pot does not say closed - check the pot / cord");
          break;
        }
      } else if (r == FLAP_DONE)
        learnFlapTime();
      if (r == FLAP_STALL && lastFlapPos < FLAP_CLOSED_OK) r = FLAP_DONE;
      if (r == FLAP_DONE) {
        driveWinch(0);
        dumpCycle = false;
        restoreCount();
        Serial.println("Hinge closed.");
        enterState(S_READY);
      } else if (r == FLAP_STALL)
        fail("winch stalled while closing (cord stuck / hinge blocked / pot slipping)");
      else if (r == FLAP_BADPOT)
        fail("pot reading out of range (pot wire?) - o / i still move the hinge");
      else if (r == FLAP_WRONG_WAY)
        fail("winch runs the wrong way (hinge moves away from its target): flip WINCH_OPEN_SIGN");
      else if (stateMs() > FLAP_TIMEOUT_MS)
        fail("hinge did not close in time");
      break;
    }

    case S_HINGE_NUDGE:
      if (nowMs() - nudgeStartMs >= WINCH_NUDGE_MS) {
        driveWinch(0);
        setCount(flapSavedCount);
        int pot = readPot();
        Serial.print("   nudge done | pot ");
        Serial.print(pot);
        Serial.print(" = hinge ");
        Serial.print(flapPos(pot) * 100, 0);
        Serial.println(" % open  (z = this is closed)");
        enterState(S_READY);
      }
      break;
  }
}
