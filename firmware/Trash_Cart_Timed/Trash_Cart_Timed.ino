/*
  102b Trash Cart - MAIN PROGRAM, TIMED VERSION (no cart encoder, no flap-closed switch)
  MEC ENG 102B, Group 24
  Board: ESP32 DevKitC V4, Arduino IDE, ESP32 board package 3.x

  CART (no encoder): the position comes from TIME between the two limit switches.
    - Travel times are HARD-CODED (measured once with the bring-up sketch 'k'):
        TRAVEL_FWD_MS / TRAVEL_BACK_MS            full speed, switch to switch
        TRAVEL_FWD_SLOW_MS / TRAVEL_BACK_SLOW_MS  same run with the slow-down before the switch
      At power-up the cart only closes the flap and drives home. (All 0 = measure at power-up instead.)
    - Bin 1 = home switch, bin 3 = far switch (exact: the switch stops the cart).
      Bin 2 = middle: from the switch the cart is at, drive half the full-speed travel time.
    - SLOW-DOWN: the cart knows from the time when the switch is close. SLOW_BEFORE_MS before the
      expected arrival it drops to CART_SLOW_DUTY and creeps onto the switch.
    - Cart speed is OPEN LOOP (constant duty): without an encoder nothing measures the cart speed.
      Load is followed by the travel time update after every full home <-> far run.

  FLAP (no closed switch): POSITION CONTROL with the pot. The flap position p = 0 (POT_CLOSED) .. 1 (POT_OPEN)
    is the feedback; a P controller (with minimum duty and dead band) drives the winch to p = 0 or p = 1 and
    slows down in the last FLAP_SLOW_ZONE. Runs at 100 Hz from the hardware timer.

  SAFETY (all stop both motors and go to STOPPED, r / reset button restarts):
    Winch:  stops at the pot end points (never winds past closed / pays out past open), STALL check
            (winch on but pot does not move for STALL_MS = cord tight, flap stuck, pot slipping),
            pot out of range (broken wire), flap timeout.
    Cart:   moves only with the flap closed; ARRIVAL TIMEOUT (switch not reached within the expected time
            + ARRIVAL_MARGIN = broken switch, cart blocked or overrunning), WRONG DIRECTION (switch behind
            the cart not released / hit again), home AND far pressed = wiring.
            A blocked cart is only noticed by the timeout: real stall detection needs an encoder or a
            current sensor. Until the timeout the DRV8871 current limit protects the motor.

  Serial Monitor: 115200 baud, line ending "Newline".
    1 / 2 / 3  drive to that bin, open the flap, wait, close the flap
    s  STOP      r  reset (close flap, home)      k  measure the travel times again
    p  status    h  help                          Reset button on pin 27 (to GND) = r.

  STATE MACHINE: switch-case in loop(), every state prints its name when entered.
  INTERRUPTS (initialised in setup()):
    - Hardware TIMER interrupt, 1 kHz: onTickTimer() counts tickMs and sets controlTick every 10 ms.
    - EXTERNAL HARDWARE interrupts: home / far switch (CHANGE), reset button (FALLING).
  EVENT CHECKERS: checkSerial(), checkResetButton(), checkSwitchEvents(), wrongDirection(), flapControlStep(),
                  the timers in each state.
  SERVICE FUNCTIONS: driveCart(), driveWinch(), stopAll(), startCartToSwitch(), startTimedMove(),
                     startFlap(), arriveAtSwitch(), updateTravel(), fail(), restart().
*/

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% PINS (same as the bring-up sketch) %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
#define HOME_SWITCH  18  // Omron D2F wired NC: COM to GND, NC to pin -> HIGH = pressed (or wire broken)
#define FAR_SWITCH   19
#define RESET_BUTTON 27  // push button to GND -> LOW = pressed
#define POT          35  // flap pot wiper (ADC1, input-only pin)
// DRV8871 cart: PWM on IN1 = forward (away from home). Checked 2026-11-29 with the encoder after re-seating the wires
#define CART_IN1     16
#define CART_IN2     17
#define WINCH_IN1    32  // DRV8871 winch
#define WINCH_IN2    33
// pin 21 (flap-closed switch) is not used: the flap runs on the pot only

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% CONSTANTS (from the bring-up 'r' summary) %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
// ---- cart
const int CART_DUTY = 230;  // full speed duty (2026-11-29: 200 moves well, 160 only ~5 mm in 0.6 s, 140/120 stand still)
const int CART_SLOW_DUTY = 190;  // creep duty onto the switch (cart already rolling; check in the bring-up k that it does not stall)
const unsigned long SLOW_BEFORE_MS = 600;          // start creeping this long before the expected arrival (0 = off)

const unsigned long TRAVEL_FWD_MS = 0;             // home -> far, full speed           <-- measured with 'k'
const unsigned long TRAVEL_BACK_MS = 0;            // far -> home, full speed           <--
const unsigned long TRAVEL_FWD_SLOW_MS = 0;        // home -> far with the slow-down    <--
const unsigned long TRAVEL_BACK_SLOW_MS = 0;       // far -> home with the slow-down    <--
const bool UPDATE_TRAVEL_ON_FULL_RUN = true;       // a full home <-> far run corrects the times (load)

const float BIN_FRACTION[4] = {0, 0.0, 0.5, 1.0};  // 0 = home switch, 1 = far switch ([0] unused)
const long BIN_TRIM_MS[4] = {0, 0, 0, 0};          // + = further from home (tune bin 2 with the tape check)

const float ARRIVAL_MARGIN = 0.25;                 // switch must be reached within expected time x 1.25 ...
const unsigned long ARRIVAL_EXTRA_MS = 500;        // ... + 500 ms, else STOP
const unsigned long CART_TIMEOUT_MS = 25000;       // only while the travel time is unknown
const unsigned long LEAVE_SWITCH_MS = 2000;        // the cart must leave the switch behind it within this time
const unsigned long SWITCH_DEBOUNCE_MS = 5;

// ---- flap / winch (pot position control)
const int WINCH_OPEN_SIGN = -1;  // 32 = winch UP (closes), 33 = DOWN (opens), per the earlier test session; check with bring-up o
const int POT_CLOSED = 1083;                // flap closed, measured 2026-11-29 after re-seating the pot (+-14)
const int POT_OPEN = 2254;                  // flap open, measured 2026-11-29 (+-10)
const int WINCH_MAX_DUTY = 200;             // far from the target
const int WINCH_MIN_DUTY = 90;              // close to the target (must still turn the winch)
const float FLAP_SLOW_ZONE = 0.25;          // P control: full duty until 25 % before the target, then down to MIN
const float FLAP_TOL = 0.03;                // target reached within 3 % of the flap travel
const float FLAP_CLOSED_OK = 0.08;          // the cart may drive when the flap is within 8 % of closed
const unsigned long FLAP_TIMEOUT_MS = 15000;
const unsigned long STALL_MS = 700;         // winch on, pot moved less than STALL_COUNTS in this time = stall
const int STALL_COUNTS = 12;
const unsigned long STALL_IGNORE_MS = 400;  // not right after the start
const int POT_RANGE_MARGIN = 400;           // pot reading further than this outside closed..open = wire broken
const unsigned long DUMP_WAIT_MS = 3000;

const int PWM_FREQ = 20000, PWM_BITS = 8;
const int POT_SAMPLES = 64;             // average per pot reading (about 0.6 ms)
const float POT_ALPHA = 0.3;            // low-pass on the 100 Hz flap control steps (about 30 ms)
const uint32_t CONTROL_PERIOD_MS = 10;  // flap control loop 100 Hz

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% STATES %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
enum State {
  S_START_CLOSE,
  S_HOMING,
  S_CAL_FWD,
  S_CAL_BACK,
  S_IDLE,
  S_TO_SWITCH,
  S_CREEP,
  S_TIMED_MOVE,
  S_FLAP_OPEN,
  S_FLAP_WAIT,
  S_FLAP_CLOSE,
  S_STOPPED
};
const char* STATE_NAME[] = {"START: closing flap (pot control)", "HOMING: cart to home switch",
                            "CALIBRATE: home -> far (timing)",   "CALIBRATE: far -> home (timing)",
                            "IDLE: waiting for 1 / 2 / 3",       "MOVE: full speed to a switch",
                            "MOVE: creeping onto the switch",    "MOVE: timed (no switch at the target)",
                            "FLAP: opening (pot control)",       "FLAP: open, waiting",
                            "FLAP: closing (pot control)",       "STOPPED: motors off, type r or press reset"};
State state = S_START_CLOSE;
uint32_t stateStartMs = 0;

enum Where { W_UNKNOWN, W_HOME, W_FAR, W_TIMED };
enum FlapResult { FLAP_MOVING, FLAP_DONE, FLAP_STALL, FLAP_BADPOT };
Where where = W_UNKNOWN;
float posFraction = -1;                                            // 0 = home, 1 = far, -1 unknown

float travelFwdMs = TRAVEL_FWD_MS, travelBackMs = TRAVEL_BACK_MS;  // full speed
float travelFwdSlowMs = TRAVEL_FWD_SLOW_MS, travelBackSlowMs = TRAVEL_BACK_SLOW_MS;
bool calibrateRequested = (TRAVEL_FWD_MS == 0 || TRAVEL_BACK_MS == 0);

int jobBin = 0;            // 1..3, 0 = none
float jobFraction = 0;
int cartDir = 0;           // +1 forward (away from home), -1 back
int switchTarget = 0;      // HOME_SWITCH or FAR_SWITCH
bool thenTimed = false;    // after the switch: the timed part to bin 2
uint32_t moveStartMs = 0;  // start of the whole cart move (S_TO_SWITCH + S_CREEP)
long creepAtMs = -1;       // move time at which to slow down, -1 = never
uint32_t moveLimitMs = 0;  // timeout (to a switch) or drive time (timed move)
bool fullRun = false;      // started at the other switch -> measures the travel time
bool creepUsed = false;
bool leftBackSwitch = false;

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% INTERRUPTS: hardware timer + external pin interrupts %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
hw_timer_t* tickTimer = NULL;
volatile uint32_t tickMs = 0;       // +1 every ms (TIMER interrupt)
volatile bool controlTick = false;  // every CONTROL_PERIOD_MS: run the flap control loop
const int SW_PIN[2] = {HOME_SWITCH, FAR_SWITCH};
const char* SW_NAME[2] = {"home switch", "far switch"};
volatile bool swEdge[2] = {false, false};  // set by the switch ISRs
volatile uint32_t swEdgeMs[2] = {0, 0};
volatile bool resetEdge = false;           // set by the reset button ISR
bool swState[2] = {false, false};          // debounced: true = pressed

void ARDUINO_ISR_ATTR onTickTimer() {      // TIMER ISR
  tickMs = tickMs + 1;
  if (tickMs % CONTROL_PERIOD_MS == 0) controlTick = true;
}
void ARDUINO_ISR_ATTR homeISR() {
  swEdge[0] = true;
  swEdgeMs[0] = tickMs;
}  // EXTERNAL ISRs
void ARDUINO_ISR_ATTR farISR() {
  swEdge[1] = true;
  swEdgeMs[1] = tickMs;
}
void ARDUINO_ISR_ATTR resetISR() { resetEdge = true; }
uint32_t nowMs() { return tickMs; }

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% SERVICE FUNCTIONS: motors %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
void driveCart(int d) {  // d > 0 forward (away from home), d < 0 back, 0 = brake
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
void driveWinch(int d) {  // d > 0 / d < 0: the two directions, 0 = brake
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

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% EVENT CHECKERS: sensors %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
// Limit switches (EXTERNAL interrupts). NC wiring: pressed = HIGH; a broken wire also reads "pressed",
// so the cart never drives toward a switch that is not connected. Debounce: read SWITCH_DEBOUNCE_MS after the edge.
void checkSwitchEvents() {
  for (int i = 0; i < 2; i++) {
    if (swEdge[i] && nowMs() - swEdgeMs[i] >= SWITCH_DEBOUNCE_MS) {
      swEdge[i] = false;
      bool p = digitalRead(SW_PIN[i]) == HIGH;
      if (p != swState[i]) {
        swState[i] = p;
        Serial.print("[EVENT] ");
        Serial.print(SW_NAME[i]);
        Serial.println(p ? " PRESSED" : " released");
      }
    }
  }
}
bool atHome() { return swState[0]; }
bool atFar() { return swState[1]; }

// Reset button (EXTERNAL interrupt, FALLING): true once per press, 300 ms lock-out against bounce
bool checkResetButton() {
  static uint32_t lastMs = 0;
  if (!resetEdge) return false;
  resetEdge = false;
  if (nowMs() - lastMs < 300 || digitalRead(RESET_BUTTON) != LOW) return false;
  lastMs = nowMs();
  return true;
}

// Serial: returns the command letter (or 0)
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

// ---- flap pot (analog sensor)
int readPot() {
  long sum = 0;
  for (int i = 0; i < POT_SAMPLES; i++) sum += analogRead(POT);
  return sum / POT_SAMPLES;
}
float flapPos(int pot) { return (float)(pot - POT_CLOSED) / (float)(POT_OPEN - POT_CLOSED); }  // 0 closed, 1 open
bool flapClosed() { return flapPos(readPot()) < FLAP_CLOSED_OK; }
bool potInRange(int pot) {
  int lo = min(POT_CLOSED, POT_OPEN) - POT_RANGE_MARGIN, hi = max(POT_CLOSED, POT_OPEN) + POT_RANGE_MARGIN;
  return pot >= lo && pot <= hi;
}

// FLAP POSITION CONTROL (P controller, called every CONTROL_PERIOD_MS from the timer tick).
// Also the EVENT CHECKER for "flap reached target", "winch stalled" and "pot out of range".
// The pot reading is filtered twice (no capacitor on pin 35): 64-sample average in readPot(), then a
// low-pass (POT_ALPHA) over the 100 Hz control steps. Measured 2026-11-29 at rest: +-27 counts raw.
int stallRefPot = 0;
uint32_t stallRefMs = 0, flapStartMs = 0;
float flapTarget = 0;
float lastFlapPos = 0;
float potFilt = 0;
bool potFiltStart = true;
FlapResult flapControlStep() {
  int raw = readPot();
  if (!potInRange(raw)) {
    driveWinch(0);
    return FLAP_BADPOT;
  }
  if (potFiltStart) {
    potFilt = raw;
    potFiltStart = false;
  } else
    potFilt += POT_ALPHA * (raw - potFilt);
  int pot = (int)(potFilt + 0.5f);
  float p = flapPos(pot);
  lastFlapPos = p;
  float e = flapTarget - p;  // + = needs to open
  if (fabs(e) < FLAP_TOL) {
    driveWinch(0);
    return FLAP_DONE;
  }
  float k = fabs(e) / FLAP_SLOW_ZONE;
  if (k > 1) k = 1;  // proportional part, saturated
  int duty = WINCH_MIN_DUTY + (int)((WINCH_MAX_DUTY - WINCH_MIN_DUTY) * k);
  driveWinch((e > 0 ? WINCH_OPEN_SIGN : -WINCH_OPEN_SIGN) * duty);
  // stall: the winch runs but the pot does not move
  if (abs(pot - stallRefPot) > STALL_COUNTS) {
    stallRefPot = pot;
    stallRefMs = nowMs();
  }
  if (nowMs() - flapStartMs > STALL_IGNORE_MS && nowMs() - stallRefMs > STALL_MS) {
    driveWinch(0);
    return FLAP_STALL;
  }
  return FLAP_MOVING;
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% SERVICE FUNCTIONS: states, moves, flap %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
void enterState(State s) {
  state = s;
  stateStartMs = nowMs();
  Serial.print("[STATE] ");
  Serial.println(STATE_NAME[s]);
}
uint32_t stateMs() { return nowMs() - stateStartMs; }
uint32_t moveMs() { return nowMs() - moveStartMs; }

void fail(const char* why) {
  stopAll();
  Serial.print("!! ");
  Serial.println(why);
  if (!atHome() && !atFar()) {
    where = W_UNKNOWN;
    posFraction = -1;
  }
  jobBin = 0;
  enterState(S_STOPPED);
}

// EVENT CHECKER: wrong direction. The switch BEHIND the cart must be released within LEAVE_SWITCH_MS
// and must not be pressed again.
bool backSwitch() { return (cartDir > 0) ? atHome() : atFar(); }
bool wrongDirection() {
  if (!backSwitch()) {
    leftBackSwitch = true;
    return false;
  }
  if (leftBackSwitch) return true;
  return moveMs() > LEAVE_SWITCH_MS;
}

void startFlap(float target, State s) {
  flapTarget = target;
  flapStartMs = nowMs();
  stallRefPot = readPot();
  stallRefMs = nowMs();
  potFiltStart = true;
  enterState(s);
}

bool travelKnown() { return travelFwdMs > 0 && travelBackMs > 0; }
bool slowKnown() { return SLOW_BEFORE_MS > 0 && travelFwdSlowMs > 0 && travelBackSlowMs > 0; }

// Drive to the switch at one end. Knows from the time when the switch is close: slows down before it.
void startCartToSwitch(int sw, State s) {
  switchTarget = sw;
  cartDir = (sw == FAR_SWITCH) ? +1 : -1;
  fullRun = (sw == FAR_SWITCH && where == W_HOME) || (sw == HOME_SWITCH && where == W_FAR);
  creepAtMs = -1;
  creepUsed = false;
  if (travelKnown() && s == S_TO_SWITCH) {
    float f = (posFraction >= 0) ? posFraction : (cartDir > 0 ? 0.0f : 1.0f);   // unknown: assume the far end
    float tFull = (cartDir > 0) ? (1.0f - f) * travelFwdMs : f * travelBackMs;  // full-speed time to the switch
    float extra = 0;
    if (slowKnown()) {
      extra = (cartDir > 0) ? (travelFwdSlowMs - travelFwdMs) : (travelBackSlowMs - travelBackMs);
      creepAtMs = (tFull > SLOW_BEFORE_MS) ? (long)(tFull - SLOW_BEFORE_MS) : 0;
    }
    float expected = tFull + extra;  // expected arrival
    moveLimitMs = (uint32_t)(expected * (1.0f + ARRIVAL_MARGIN)) + ARRIVAL_EXTRA_MS;
  } else {
    moveLimitMs = travelKnown() ? (uint32_t)(((cartDir > 0) ? travelFwdMs : travelBackMs) * (1.0f + ARRIVAL_MARGIN)) +
                                      ARRIVAL_EXTRA_MS
                                : CART_TIMEOUT_MS;
  }
  where = W_UNKNOWN;
  posFraction = -1;
  leftBackSwitch = false;
  moveStartMs = nowMs();
  enterState(s);
  if (creepAtMs == 0) {
    creepUsed = true;
    driveCart(cartDir * CART_SLOW_DUTY);
    enterState(S_CREEP);
  } else
    driveCart(cartDir * CART_DUTY);
}

// Timed move from the switch the cart is at to jobFraction (full speed, no switch at the target)
void startTimedMove() {
  long t;
  if (where == W_HOME) {
    cartDir = +1;
    t = (long)(jobFraction * travelFwdMs);
  } else {
    cartDir = -1;
    t = (long)((1.0f - jobFraction) * travelBackMs);
  }
  t += BIN_TRIM_MS[jobBin] * cartDir;
  if (t < 0) t = 0;
  moveLimitMs = t;
  Serial.print("   drive ");
  Serial.print(cartDir > 0 ? "forward" : "back");
  Serial.print(" for ");
  Serial.print(t);
  Serial.println(" ms");
  where = W_UNKNOWN;
  posFraction = -1;
  leftBackSwitch = false;
  moveStartMs = nowMs();
  enterState(S_TIMED_MOVE);
  driveCart(cartDir * CART_DUTY);
}

// a complete switch-to-switch run: correct the travel times (load, supply)
void updateTravel(int dir, uint32_t t) {
  float& full = (dir > 0) ? travelFwdMs : travelBackMs;
  float& slow = (dir > 0) ? travelFwdSlowMs : travelBackSlowMs;
  float& measured = creepUsed ? slow : full;
  if (measured <= 0) {
    measured = t;
    return;
  }
  float ratio = ((measured + t) / 2.0f) / measured;  // half a step toward the new value
  if (ratio < 0.8f) ratio = 0.8f;
  if (ratio > 1.25f) ratio = 1.25f;
  full *= ratio;
  if (slow > 0) slow *= ratio;  // load slows the whole run: scale both
  Serial.print("   run took ");
  Serial.print(t);
  Serial.print(" ms -> full-speed travel now ");
  Serial.print(full, 0);
  Serial.println(" ms");
}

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
  jobFraction = BIN_FRACTION[n];
  Serial.print("Job: bin ");
  Serial.print(n);
  Serial.print(" (fraction ");
  Serial.print(jobFraction, 2);
  Serial.println(")");
  if (jobFraction <= 0.001f) {
    if (where == W_HOME)
      startFlap(1, S_FLAP_OPEN);
    else {
      thenTimed = false;
      startCartToSwitch(HOME_SWITCH, S_TO_SWITCH);
    }
    return;
  }
  if (jobFraction >= 0.999f) {
    if (where == W_FAR)
      startFlap(1, S_FLAP_OPEN);
    else {
      thenTimed = false;
      startCartToSwitch(FAR_SWITCH, S_TO_SWITCH);
    }
    return;
  }
  if (where == W_TIMED && fabs(posFraction - jobFraction) < 0.01f) {
    startFlap(1, S_FLAP_OPEN);
    return;
  }
  if (where == W_HOME || where == W_FAR) {
    startTimedMove();
    return;
  }
  thenTimed = true;  // in between: nearer switch first
  startCartToSwitch(jobFraction < 0.5f ? HOME_SWITCH : FAR_SWITCH, S_TO_SWITCH);
}

// the switch the cart drove to is pressed
void arriveAtSwitch() {
  driveCart(0);
  if (fullRun && UPDATE_TRAVEL_ON_FULL_RUN && travelKnown()) updateTravel(cartDir, moveMs());
  where = (switchTarget == HOME_SWITCH) ? W_HOME : W_FAR;
  posFraction = (where == W_HOME) ? 0 : 1;
  if (jobBin == 0)
    enterState(S_IDLE);
  else if (thenTimed) {
    thenTimed = false;
    delay(200);
    startTimedMove();
  } else
    startFlap(1, S_FLAP_OPEN);
}

void printStatus() {
  int pot = readPot();
  Serial.print("state: ");
  Serial.println(STATE_NAME[state]);
  Serial.print("cart: ");
  if (where == W_HOME)
    Serial.print("at HOME");
  else if (where == W_FAR)
    Serial.print("at FAR");
  else if (where == W_TIMED) {
    Serial.print("timed position, fraction ");
    Serial.print(posFraction, 2);
  } else
    Serial.print("unknown");
  Serial.print(" | home ");
  Serial.print(atHome() ? "PRESSED" : "open");
  Serial.print(", far ");
  Serial.print(atFar() ? "PRESSED" : "open");
  Serial.print(" | pot ");
  Serial.print(pot);
  Serial.print(" = flap ");
  Serial.print(flapPos(pot) * 100, 0);
  Serial.println(" % open");
  Serial.print("travel full speed: home->far ");
  Serial.print(travelFwdMs, 0);
  Serial.print(" ms, far->home ");
  Serial.print(travelBackMs, 0);
  Serial.print(" ms | with slow-down: ");
  Serial.print(travelFwdSlowMs, 0);
  Serial.print(" / ");
  Serial.print(travelBackSlowMs, 0);
  Serial.println(" ms");
}

void printHelp() {
  Serial.println();
  Serial.println("=== 102b Trash Cart (timed cart, pot-controlled flap) ===");
  Serial.println(" 1 / 2 / 3  go to bin, dump, close     s  STOP      r  reset (or button)");
  Serial.println(" k  measure travel times again          p  status    h  help");
}

void restart() {
  stopAll();
  jobBin = 0;
  thenTimed = false;
  where = atHome() ? W_HOME : (atFar() ? W_FAR : W_UNKNOWN);
  posFraction = (where == W_HOME) ? 0 : ((where == W_FAR) ? 1 : -1);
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
  analogReadResolution(12);

  // ---- HARDWARE TIMER interrupt: 1 MHz timer clock, alarm every 1000 us (= 1 ms), auto-reload
  tickTimer = timerBegin(1000000);
  timerAttachInterrupt(tickTimer, &onTickTimer);
  timerAlarm(tickTimer, 1000, true, 0);

  // ---- EXTERNAL HARDWARE interrupts: limit switches on every change, reset button on press
  attachInterrupt(digitalPinToInterrupt(HOME_SWITCH), homeISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(FAR_SWITCH), farISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RESET_BUTTON), resetISR, FALLING);

  delay(1000);
  for (int i = 0; i < 2; i++) swState[i] = digitalRead(SW_PIN[i]) == HIGH;  // start values
  printHelp();
  restart();
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% LOOP: event checkers + state machine %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
void loop() {
  checkSwitchEvents();
  bool tick = controlTick;  // 100 Hz control tick from the timer interrupt
  if (tick) controlTick = false;

  // ---- EVENTS that work in every state
  char cmd = checkSerial();
  if (checkResetButton()) cmd = 'r';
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
  if (cmd == 'k' && state == S_IDLE) {
    calibrateRequested = true;
    travelFwdSlowMs = travelBackSlowMs = 0;
    restart();
    return;
  }
  if (cmd != 0 && cmd != 'p' && cmd != 'h' && state == S_STOPPED)
    Serial.println("   stopped - type r (or press reset) first");
  else if (cmd != 0 && cmd != 'p' && cmd != 'h' && state != S_IDLE)
    Serial.println("   busy - type s to stop");

  switch (state) {
    case S_START_CLOSE: {  // close the flap (pot control) before the cart moves
      if (!tick) break;
      FlapResult r = flapControlStep();
      if (r == FLAP_STALL && lastFlapPos < FLAP_CLOSED_OK) r = FLAP_DONE;  // cord tight at closed = closed
      if (r == FLAP_DONE) {
        if (atHome()) {
          where = W_HOME;
          posFraction = 0;
          if (calibrateRequested)
            startCartToSwitch(FAR_SWITCH, S_CAL_FWD);
          else
            enterState(S_IDLE);
        } else
          startCartToSwitch(HOME_SWITCH, S_HOMING);
      } else if (r == FLAP_STALL)
        fail("winch stalled while closing (cord stuck / flap blocked / pot slipping)");
      else if (r == FLAP_BADPOT)
        fail("pot reading out of range (pot wire?)");
      else if (stateMs() > FLAP_TIMEOUT_MS)
        fail("flap did not close in time");
      break;
    }

    case S_HOMING:
      if (atHome()) {
        driveCart(0);
        where = W_HOME;
        posFraction = 0;
        if (calibrateRequested)
          startCartToSwitch(FAR_SWITCH, S_CAL_FWD);
        else
          enterState(S_IDLE);
      } else if (wrongDirection())
        fail("cart drives the wrong way (into / stays on the FAR switch): cart motor wires swapped?");
      else if (moveMs() > moveLimitMs)
        fail("home switch not reached in time (switch broken? cart blocked?)");
      break;

    case S_CAL_FWD:  // only if the travel times are not hard-coded
      if (atFar()) {
        driveCart(0);
        where = W_FAR;
        posFraction = 1;
        travelFwdMs = moveMs();
        Serial.print("   home -> far ");
        Serial.print(travelFwdMs, 0);
        Serial.println(" ms");
        delay(300);
        startCartToSwitch(HOME_SWITCH, S_CAL_BACK);
      } else if (wrongDirection())
        fail("cart drives the wrong way (stays on the HOME switch): cart motor wires swapped?");
      else if (moveMs() > CART_TIMEOUT_MS)
        fail("far switch not reached in time");
      break;

    case S_CAL_BACK:
      if (atHome()) {
        driveCart(0);
        where = W_HOME;
        posFraction = 0;
        travelBackMs = moveMs();
        Serial.print("   far -> home ");
        Serial.print(travelBackMs, 0);
        Serial.println(" ms (no slow-down until hard-coded)");
        calibrateRequested = false;
        printStatus();
        enterState(S_IDLE);
      } else if (wrongDirection())
        fail("cart drives the wrong way (stays on the FAR switch): cart motor wires swapped?");
      else if (moveMs() > CART_TIMEOUT_MS)
        fail("home switch not reached in time");
      break;

    case S_IDLE:
      if (cmd >= '1' && cmd <= '3') startJob(cmd - '0');
      break;

    case S_TO_SWITCH:  // full speed
      if ((switchTarget == HOME_SWITCH) ? atHome() : atFar())
        arriveAtSwitch();
      else if (wrongDirection())
        fail("cart drives the wrong way: cart motor wires swapped?");
      else if (moveMs() > moveLimitMs)
        fail("switch not reached in time (switch broken? cart blocked?)");
      else if (creepAtMs >= 0 && moveMs() >= (uint32_t)creepAtMs) {
        creepUsed = true;
        driveCart(cartDir * CART_SLOW_DUTY);
        enterState(S_CREEP);
      }
      break;

    case S_CREEP:  // slow, the switch should come any moment
      if ((switchTarget == HOME_SWITCH) ? atHome() : atFar())
        arriveAtSwitch();
      else if (wrongDirection())
        fail("cart drives the wrong way: cart motor wires swapped?");
      else if (moveMs() > moveLimitMs)
        fail("switch not reached in time (switch broken? cart blocked or overrunning?)");
      break;

    case S_TIMED_MOVE:
      if (wrongDirection())
        fail("cart drives the wrong way (does not leave the switch): cart motor wires swapped?");
      else if (moveMs() >= moveLimitMs) {
        driveCart(0);
        where = W_TIMED;
        posFraction = jobFraction;
        startFlap(1, S_FLAP_OPEN);
      } else if ((cartDir > 0 && atFar()) || (cartDir < 0 && atHome())) {
        driveCart(0);
        where = atFar() ? W_FAR : W_HOME;
        posFraction = (where == W_FAR) ? 1 : 0;
        Serial.println("   reached a switch before the time was up (BIN_TRIM_MS too large?) - dumping here");
        startFlap(1, S_FLAP_OPEN);
      }
      break;

    case S_FLAP_OPEN: {
      if (!tick) break;
      FlapResult r = flapControlStep();
      if (r == FLAP_STALL && lastFlapPos > 0.8f) r = FLAP_DONE;  // hanging on its stop = open
      if (r == FLAP_DONE) {
        driveWinch(0);
        enterState(S_FLAP_WAIT);
      } else if (r == FLAP_STALL)
        fail("winch stalled while opening (flap stuck? WINCH_OPEN_SIGN wrong?)");
      else if (r == FLAP_BADPOT)
        fail("pot reading out of range (pot wire?)");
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
      if (r == FLAP_STALL && lastFlapPos < FLAP_CLOSED_OK) r = FLAP_DONE;
      if (r == FLAP_DONE) {
        if (jobBin > 0) {
          Serial.print("Bin ");
          Serial.print(jobBin);
          Serial.println(" done.");
        }
        jobBin = 0;
        enterState(S_IDLE);
      } else if (r == FLAP_STALL)
        fail("winch stalled while closing (cord stuck / flap blocked / pot slipping)");
      else if (r == FLAP_BADPOT)
        fail("pot reading out of range (pot wire?)");
      else if (stateMs() > FLAP_TIMEOUT_MS)
        fail("flap did not close in time");
      break;
    }

    case S_STOPPED:  // only r / reset button leaves this state (handled above)
      break;
  }
}
