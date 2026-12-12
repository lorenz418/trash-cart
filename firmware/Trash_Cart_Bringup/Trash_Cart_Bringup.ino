/*
  102b Trash Cart - BRING-UP / DIAGNOSTIC sketch
  MEC ENG 102B, Group 24
  Board: ESP32 DevKitC V4, Arduino IDE, ESP32 board package 3.x

  Use this BEFORE the full program (Trash_Cart_Timed.ino) to test every
  part on its own and to measure the constants the main program needs.

  2026-11-30: the cart encoder is broken -> HAVE_ENCODER = false. The cart position now
  comes from TIME between the home and far switch: 'k' measures the travel time
  home -> far -> home, 'g' drives to the middle by time so you can check it with a tape.
  There is NO flap-closed switch: the flap pot is the only flap sensor. 'x' / 'y' save the pot value
  with the flap closed / open; the winch jogs stop by themselves at those values or when the pot
  stops moving (cord tight, flap at its stop, pot slipping).
  Same pins and same motor/encoder logic as the main program.

  Serial Monitor: 115200 baud, line ending "Newline".
  Type ONE letter and press Enter. Type h for the menu.

  SAFETY
    - Motors are switched off at power-up (before anything else happens).
    - ANY key you send while a motor runs stops BOTH motors at once (brake).
      That key is then thrown away, so pressing Enter is a safe "stop".
    - Every motor command has a maximum run time and then brakes by itself.
    - s = stop everything.
    - Keep a hand on the 12 V plug the first time a motor moves.

  Repeat a jog letter to jog longer: "f" = 300 ms, "fff" = 900 ms (max 3 s).
  Same for the winch: "o" = 2 s, "oooo" = 8 s (max 10 s).
*/

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% PINS (same as the main program) %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
#define HOME_SWITCH   18  // Omron D2F wired NC: COM to GND, NC to pin -> HIGH = pressed
#define FAR_SWITCH    19  // Omron D2F wired NC -> HIGH = pressed
#define CLOSED_SWITCH 21  // NOT USED (no flap-closed switch on this cart)
#define RESET_BUTTON  27  // optional push button to GND (not wired: type r)
#define POT           35  // flap pot middle leg (ADC1, input-only pin)
#define ENC_A         25  // cart encoder A (not used while HAVE_ENCODER = false)
#define ENC_B         26  // cart encoder B
// DRV8871 cart: PWM on IN1 = forward (away from home). Checked 2026-11-29 with the encoder after re-seating the wires
#define CART_IN1      16
#define CART_IN2      17
#define WINCH_IN1     32  // DRV8871 winch
#define WINCH_IN2     33

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% SETTINGS %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
const bool HAVE_ENCODER = true;  // TEST 2026-11-29: encoder back on after the GND fix (false = c / d off, use k / g)
const unsigned long TRAVEL_MAX_MS = 25000;   // 'k': max for one home <-> far run
const unsigned long LEAVE_SWITCH_MS = 2000;  // cart must leave the switch behind it within this time
const int TRAVEL_RUNS = 2;                   // 'k': home -> far -> home this many times
const int CART_SLOW_DUTY = 190;              // creep duty before the switch (same as the main program)
const unsigned long SLOW_BEFORE_MS = 600;    // creep this long before the expected arrival (same as main)
const unsigned long STALL_MS = 700;          // winch on, pot moved less than STALL_COUNTS = stop
const int STALL_COUNTS = 12;
const unsigned long STALL_IGNORE_MS = 400;
const int POT_END_TOL = 40;                    // "end point reached" within this many counts
const int PWM_FREQ = 20000, PWM_BITS = 8;
const float MM_PER_REV = 40.0;                 // GT2 20T pulley
const float DEFAULT_COUNTS_PER_REV = 2464.0;   // placeholder until 'c' is done

const int CART_DUTY_START = 230;               // cart jog duty at power-up (= CART_DUTY of the main program)
const int CART_DUTY_STEP = 20;                 // '+' / '-' step
const int CART_DUTY_MIN = 40;
const int CART_DUTY_MAX = 230;                 // same limit as the main program
const unsigned long CART_JOG_MS = 300;         // one 'f' or 'b'
const unsigned long CART_JOG_MAX_MS = 3000;    // never longer than this

const int WINCH_DUTY = 200;                    // same as the main program
const unsigned long WINCH_JOG_MS = 500;        // one 'o' or 'i' (short: no closed switch)
const unsigned long WINCH_JOG_MAX_MS = 10000;
const unsigned long FLAP_TEST_MAX_MS = 30000;  // flap timing test, each direction
const unsigned long POT_STILL_MS = 2000;       // "pot stopped changing" = no change for 2 s
const int POT_STILL_BAND = 15;                 // change smaller than this = no change
const int POT_SAMPLES = 64;                    // pot averaging (no capacitor on pin 35: measured +-27 counts at rest)

const unsigned long MONITOR_MS = 200;          // live monitor print period
const unsigned long LINE_WAIT_MS = 30;         // time to collect the rest of a typed line

// Defaults from the main program (printed in the summary if not measured here)
const int DEFAULT_POT_CLOSED = 1200;
const int DEFAULT_POT_OPEN = 2600;
const unsigned long DEFAULT_FLAP_TIMEOUT_MS = 20000;
const float DEFAULT_BIN_MM[4] = {0, 0, 315, 580};

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% VARIABLES %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;
volatile long count = 0;  // encoder count (changed by the ISRs)

int cartDuty = CART_DUTY_START;
int winchOpenSign = +1;  // flip with 'w' if 'o' winds the cord IN
bool monitorOn = false;
unsigned long lastMonitorMs = 0;

// Measured values (false = not measured yet, the summary then prints the default)
bool haveCountsPerRev = false;
float measuredCountsPerRev = 0;
bool haveFlapTest = false;
int potClosed = 0, potOpen = 0;
unsigned long openTimeMs = 0, closeTimeMs = 0;
bool haveBin[4] = {false, false, false, false};
float binMM[4] = {0, 0, 0, 0};
bool haveFar = false;
float farMM = 0;
float lastDistanceMM = 0;
bool haveTravel = false;
unsigned long travelFwdMs = 0, travelBackMs = 0;
unsigned long travelFwdSlowMs = 0, travelBackSlowMs = 0;
bool havePotClosed = false, havePotOpen = false;  // saved with x / y
int travelDuty = 0;                               // cart duty used for the travel times

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% ENCODER (same logic as the main program) %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
void IRAM_ATTR ENCAisr() {
  portENTER_CRITICAL_ISR(&encoderMux);
  if (digitalRead(ENC_A) == digitalRead(ENC_B))
    count++;
  else
    count--;
  portEXIT_CRITICAL_ISR(&encoderMux);
}
void IRAM_ATTR ENCBisr() {
  portENTER_CRITICAL_ISR(&encoderMux);
  if (digitalRead(ENC_A) != digitalRead(ENC_B))
    count++;
  else
    count--;
  portEXIT_CRITICAL_ISR(&encoderMux);
}
long readCount() {
  portENTER_CRITICAL(&encoderMux);
  long c = count;
  portEXIT_CRITICAL(&encoderMux);
  return c;
}
void zeroCount() {
  portENTER_CRITICAL(&encoderMux);
  count = 0;
  portEXIT_CRITICAL(&encoderMux);
}
float countsPerRev() { return haveCountsPerRev ? measuredCountsPerRev : DEFAULT_COUNTS_PER_REV; }
float countsToMM(long c) { return c / (countsPerRev() / MM_PER_REV); }

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% MOTORS (same as the main program) %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
void driveCart(int d) {  // d > 0 forward (away from home), d < 0 reverse, 0 = brake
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

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% SENSORS %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
// Limit / flap switches are wired NC (COM->GND, NC->pin): pressed = contact opens = HIGH.
// The optional reset button is a normal push button to GND: pressed = LOW.
bool pressed(int pin) { return (pin == RESET_BUTTON) ? (digitalRead(pin) == LOW) : (digitalRead(pin) == HIGH); }
const char* swText(int pin) { return pressed(pin) ? "PRESSED" : "open"; }

int readPot() {  // average of 16 readings, 0..4095
  long sum = 0;
  for (int i = 0; i < POT_SAMPLES; i++) sum += analogRead(POT);
  return sum / POT_SAMPLES;
}

// flap-closed switch, must read pressed 3 times in a row (simple debounce)
int closedHits = 0;
bool flapClosedDebounced() {
  if (pressed(CLOSED_SWITCH))
    closedHits++;
  else
    closedHits = 0;
  return closedHits >= 3;
}

void printSensorLine() {
  if (HAVE_ENCODER) {
    long c = readCount();
    Serial.print("enc ");
    Serial.print(c);
    Serial.print(" (");
    Serial.print(countsToMM(c), 1);
    Serial.print(" mm) | ");
  }
  Serial.print("home ");
  Serial.print(swText(HOME_SWITCH));
  Serial.print(" | far ");
  Serial.print(swText(FAR_SWITCH));
  Serial.print(" | reset-btn ");
  Serial.print(swText(RESET_BUTTON));
  Serial.print(" | pot ");
  Serial.println(readPot());
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% SERIAL INPUT %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
// While a motor runs: any key stops both motors. The key and the rest of its
// line are thrown away so they are not run as a new command.
void flushInput() {
  unsigned long t = millis();
  while (millis() - t < LINE_WAIT_MS) {
    while (Serial.available()) {
      Serial.read();
      t = millis();
    }
  }
}
bool keyStop() {
  if (Serial.available()) {
    stopAll();
    flushInput();
    return true;
  }
  return false;
}
// Wait (motors off) until the user presses Enter. Returns the first character typed.
char waitForEnter(unsigned long maxMs) {
  unsigned long t = millis();
  while (millis() - t < maxMs) {
    if (Serial.available()) {
      char c = Serial.read();
      flushInput();
      return c;
    }
  }
  return 0;
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% HELP %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
void printHelp() {
  Serial.println();
  Serial.println("==================== 102b BRING-UP MENU ====================");
  Serial.println(" (type one letter + Enter; any key stops a running motor)");
  Serial.println(" SENSORS (12 V can stay unplugged)");
  Serial.println("   m  live monitor on/off (encoder, switches, pot every 200 ms)");
  Serial.println("   p  print sensors once");
  if (HAVE_ENCODER) {
    Serial.println("   z  zero the encoder count");
    Serial.println("   c  calibrate COUNTS_PER_REV: turn the output shaft 1 turn by hand");
    Serial.println("   d  measure a distance: push the cart by hand, read counts and mm");
  } else {
    Serial.println("   (encoder OFF: z / c / d not used)");
  }
  Serial.println(" CART MOTOR (12 V on, belt/cart free to move)");
  Serial.println("   f  jog forward (away from home)  - fff = 3x longer");
  Serial.println("   b  jog backward (toward home)    - bbb = 3x longer");
  Serial.println("   +  / -  cart duty up / down by 20 (40..230)");
  Serial.println("   k  measure travel time home -> far -> home (at the current duty)");
  Serial.println("   g  drive to the MIDDLE by time (cart must be on home or far switch)");
  Serial.println(" WINCH / FLAP (12 V on)");
  Serial.println("   o  pay out cord (flap opens)  0.5 s - oooo = 2 s, stops at POT_OPEN / pot not moving");
  Serial.println("   i  wind in cord (flap closes) 0.5 s - iiii = 2 s, stops at POT_CLOSED / pot not moving");
  Serial.println("   x  save pot NOW as POT_CLOSED (flap closed)    y  save pot NOW as POT_OPEN (flap fully open)");
  Serial.println("   w  flip winch direction (WINCH_OPEN_SIGN) if o/i are swapped");
  Serial.println("   t  flap test: open to POT_OPEN, Enter, close to POT_CLOSED (needs x and y)");
  Serial.println(" OTHER");
  Serial.println("   r  summary: constants to paste into the main program");
  Serial.println("   s  STOP both motors");
  Serial.println("   h  this menu");
  Serial.print(" now: cart duty ");
  Serial.print(cartDuty);
  Serial.print(", WINCH_OPEN_SIGN ");
  Serial.print(winchOpenSign > 0 ? "+1" : "-1");
  if (HAVE_ENCODER) {
    Serial.print(", COUNTS_PER_REV ");
    Serial.print(countsPerRev(), 0);
    Serial.println(haveCountsPerRev ? " (measured)" : " (placeholder)");
  } else {
    Serial.print(", travel time ");
    Serial.print(travelFwdMs);
    Serial.print(" / ");
    Serial.print(travelBackMs);
    Serial.println(haveTravel ? " ms (measured)" : " (not measured, type k)");
  }
  Serial.println("=============================================================");
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% CART JOG %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
void reportCartJog(int dir, long delta, unsigned long ranMs, const char* why) {
  if (!HAVE_ENCODER) {
    Serial.print("  stopped (");
    Serial.print(why);
    Serial.print(") after ");
    Serial.print(ranMs);
    Serial.println(" ms");
    Serial.print("  Check by eye: did the cart move ");
    Serial.print(dir > 0 ? "AWAY from" : "TOWARD");
    Serial.println(" home? If not: unplug 12 V, swap the two cart motor wires (DRV8871 cart OUT1/OUT2).");
    return;
  }
  Serial.print("  stopped (");
  Serial.print(why);
  Serial.print(") after ");
  Serial.print(ranMs);
  Serial.print(" ms | encoder change ");
  Serial.print(delta);
  Serial.print(" counts = ");
  Serial.print(countsToMM(delta), 1);
  Serial.print(" mm");
  if (ranMs > 0) {
    Serial.print(" | ~");
    Serial.print(countsToMM(delta) * 1000.0 / ranMs, 0);
    Serial.print(" mm/s");
  }
  Serial.println();

  if (labs(delta) < 10) {
    Serial.println("  ?? Encoder hardly moved. Did the cart move?");
    Serial.println("     no  -> 12 V on? duty too low (type + a few times)? DRV8871 wiring?");
    Serial.println("     yes -> encoder power (3.3 V, GND), A=25 / B=26 wires?");
  } else if ((delta > 0) == (dir > 0)) {
    Serial.println("  OK: count goes UP forward / DOWN backward.");
    Serial.println("      Check by eye: did FORWARD move the cart AWAY from the home switch?");
    Serial.println("      If it moved TOWARD home: swap the cart motor wires AND swap ENC_A/ENC_B wires.");
  } else {
    Serial.println("  !! WRONG SIGN: forward PWM must make the count INCREASE.");
    Serial.println("     If FORWARD moved the cart AWAY from home: swap the ENC_A / ENC_B wires (or the pin numbers).");
    Serial.println("     If FORWARD moved the cart TOWARD home: swap the two cart motor wires (DRV8871 #1 OUT1/OUT2).");
  }
}

// dir = +1 forward, -1 backward. Runs for runMs, or until a key, or until a
// limit switch gets pressed that was not pressed at the start.
void cartJog(int dir, unsigned long runMs) {
  if (runMs > CART_JOG_MAX_MS) runMs = CART_JOG_MAX_MS;
  bool homeAtStart = pressed(HOME_SWITCH), farAtStart = pressed(FAR_SWITCH);
  long c0 = readCount();
  Serial.print("Cart ");
  Serial.print(dir > 0 ? "FORWARD" : "BACKWARD");
  Serial.print(" at duty ");
  Serial.print(cartDuty);
  Serial.print(" for ");
  Serial.print(runMs);
  Serial.println(" ms");

  const char* why = "time up";
  unsigned long t0 = millis();
  driveCart(dir * cartDuty);
  while (millis() - t0 < runMs) {
    if (keyStop()) {
      why = "key pressed";
      break;
    }
    if (!homeAtStart && pressed(HOME_SWITCH)) {
      why = "HOME switch hit";
      break;
    }
    if (!farAtStart && pressed(FAR_SWITCH)) {
      why = "FAR switch hit";
      break;
    }
  }
  driveCart(0);
  unsigned long ranMs = millis() - t0;
  delay(150);  // let the cart come to rest
  long delta = readCount() - c0;
  reportCartJog(dir, delta, ranMs, why);
}

void changeDuty(int steps) {
  cartDuty = constrain(cartDuty + steps * CART_DUTY_STEP, CART_DUTY_MIN, CART_DUTY_MAX);
  Serial.print("Cart jog duty = ");
  Serial.print(cartDuty);
  Serial.println(" / 255");
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% ENCODER CALIBRATION %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
// Hand turning only (motors stay off). Shows the count live until Enter.
long handMeasure(const char* prompt) {
  stopAll();
  zeroCount();
  Serial.println(prompt);
  Serial.println("  (count shown every 0.5 s, press Enter when done, max 2 min)");
  unsigned long t0 = millis(), tPrint = 0;
  while (millis() - t0 < 120000UL) {
    if (Serial.available()) {
      flushInput();
      break;
    }
    if (millis() - tPrint >= 500) {
      tPrint = millis();
      long c = readCount();
      Serial.print("   count ");
      Serial.print(c);
      Serial.print("  (");
      Serial.print(countsToMM(c), 1);
      Serial.println(" mm)");
    }
  }
  return readCount();
}

void calibrateCountsPerRev() {
  long c = handMeasure("COUNTS_PER_REV: mark the output shaft (or pulley), turn it EXACTLY one turn by hand.");
  Serial.print("Counts for one output-shaft turn: ");
  Serial.println(c);
  if (labs(c) < 100) {
    Serial.println("  ?? Too few counts - check the encoder wiring, or the shaft was not turned. Not saved.");
    return;
  }
  measuredCountsPerRev = labs(c);
  haveCountsPerRev = true;
  Serial.print("  Saved: COUNTS_PER_REV = ");
  Serial.print(measuredCountsPerRev, 0);
  Serial.print("  (placeholder was ");
  Serial.print(DEFAULT_COUNTS_PER_REV, 0);
  Serial.println(")");
  Serial.println("  Tip: repeat 2-3 times (or turn 5 turns and divide by 5) for a better value.");
  if (c < 0) Serial.println("  Note: count went DOWN - fine if you turned the shaft the 'toward home' way.");
}

void measureDistance() {
  long c = handMeasure("DISTANCE: unplug 12 V (a powered DRV8871 brakes the motor), then push the cart by hand.");
  lastDistanceMM = countsToMM(c);
  Serial.print("Moved ");
  Serial.print(c);
  Serial.print(" counts = ");
  Serial.print(lastDistanceMM, 1);
  Serial.println(" mm");
  if (!haveCountsPerRev) Serial.println("  (mm uses the placeholder COUNTS_PER_REV - do 'c' first for real mm)");
  Serial.println("  Started at the HOME switch? Save it: type 1, 2 or 3 = that bin, 4 = far switch, Enter = skip");
  char k = waitForEnter(30000);
  if (k >= '1' && k <= '3') {
    int n = k - '0';
    binMM[n] = lastDistanceMM;
    haveBin[n] = true;
    Serial.print("  Saved as BIN_POSITION_MM[");
    Serial.print(n);
    Serial.print("] = ");
    Serial.println(lastDistanceMM, 0);
  } else if (k == '4') {
    farMM = lastDistanceMM;
    haveFar = true;
    Serial.print("  Saved: far switch at ");
    Serial.print(farMM, 0);
    Serial.println(" mm from home");
  } else {
    Serial.println("  Not saved.");
  }
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% WINCH / FLAP (pot only, no closed switch) %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
bool nearValue(int p, int v) { return abs(p - v) <= POT_END_TOL; }
// past or at the end point, seen from the other end point (works for both pot directions)
bool reachedClosed(int p) {
  if (!havePotClosed) return false;
  if (!havePotOpen) return nearValue(p, potClosed);
  return (potOpen > potClosed) ? (p <= potClosed + POT_END_TOL) : (p >= potClosed - POT_END_TOL);
}
bool reachedOpen(int p) {
  if (!havePotOpen) return false;
  if (!havePotClosed) return nearValue(p, potOpen);
  return (potOpen > potClosed) ? (p >= potOpen - POT_END_TOL) : (p <= potOpen + POT_END_TOL);
}

// open = true: pay out (flap opens by gravity). open = false: wind in (flap closes).
// Returns the run time; whyOut tells why it stopped.
unsigned long winchRun(bool open, unsigned long runMs, const char*& whyOut, bool printPot) {
  const char* why = "time up";
  int potRef = readPot();
  unsigned long t0 = millis(), tRef = millis(), tPrint = millis();
  driveWinch((open ? winchOpenSign : -winchOpenSign) * WINCH_DUTY);
  while (millis() - t0 < runMs) {
    if (keyStop()) {
      why = "key pressed";
      break;
    }
    int pnow = readPot();
    if (open ? reachedOpen(pnow) : reachedClosed(pnow)) {
      why = open ? "POT_OPEN reached" : "POT_CLOSED reached";
      break;
    }
    if (abs(pnow - potRef) > STALL_COUNTS) {
      potRef = pnow;
      tRef = millis();
    }
    if (millis() - t0 > STALL_IGNORE_MS && millis() - tRef > STALL_MS) {
      why = "pot stopped moving (cord tight? flap at its stop? pot slipping?)";
      break;
    }
    if (printPot && millis() - tPrint >= 250) {
      tPrint = millis();
      Serial.print("   pot ");
      Serial.println(pnow);
    }
    delay(2);
  }
  driveWinch(0);
  whyOut = why;
  return millis() - t0;
}

void winchJog(bool open, unsigned long runMs) {
  if (runMs > WINCH_JOG_MAX_MS) runMs = WINCH_JOG_MAX_MS;
  int potStart = readPot();
  if (!open && reachedClosed(potStart)) {
    Serial.println("Pot says the flap is already CLOSED (POT_CLOSED) - not winding in.");
    return;
  }
  if (open && reachedOpen(potStart)) {
    Serial.println("Pot says the flap is already OPEN (POT_OPEN) - not paying out.");
    return;
  }
  Serial.print("Winch ");
  Serial.print(open ? "PAY OUT (flap should OPEN)" : "WIND IN (flap should CLOSE)");
  Serial.print(" for max ");
  Serial.print(runMs);
  Serial.print(" ms, pot ");
  Serial.println(potStart);
  const char* why;
  unsigned long ran = winchRun(open, runMs, why, true);
  int potEnd = readPot();
  Serial.print("  stopped (");
  Serial.print(why);
  Serial.print(") after ");
  Serial.print(ran);
  Serial.print(" ms | pot ");
  Serial.print(potStart);
  Serial.print(" -> ");
  Serial.print(potEnd);
  Serial.print(" (change ");
  Serial.print(potEnd - potStart);
  Serial.println(")");
  if (open) {
    Serial.println("  Check by eye: did the cord PAY OUT and the flap OPEN?");
    Serial.println(
        "  If the winch WOUND THE CORD IN instead: type w here, and flip WINCH_OPEN_SIGN in the main program.");
  }
  if (abs(potEnd - potStart) < 20 && strcmp(why, "time up") == 0)
    Serial.println("  ?? Pot hardly changed. Flap stuck, cord slack, or pot not wired (3.3 V / GND / wiper to 35)?");
}

void flipWinchSign() {
  winchOpenSign = -winchOpenSign;
  Serial.print("WINCH_OPEN_SIGN is now ");
  Serial.println(winchOpenSign > 0 ? "+1" : "-1");
  Serial.println("  (try o again: it must pay the cord out. Use the same value in the main program.)");
}

void savePotClosed() {
  potClosed = readPot();
  havePotClosed = true;
  Serial.print("POT_CLOSED = ");
  Serial.print(potClosed);
  Serial.println("  (flap must be fully CLOSED now, cord just tight)");
}
void savePotOpen() {
  potOpen = readPot();
  havePotOpen = true;
  Serial.print("POT_OPEN = ");
  Serial.print(potOpen);
  Serial.println("  (flap must hang fully OPEN on its stop now)");
  if (havePotClosed && abs(potOpen - potClosed) < 300)
    Serial.println("  ?? Closed and open differ by less than 300: pot slipping on its shaft or wrong pot pins?");
}

// flap test with the saved end points: open, Enter, close. Measures both times.
void flapTimingTest() {
  if (!havePotClosed || !havePotOpen) {
    Serial.println("Save the end points first: close the flap (i), type x; open it (o), type y.");
    return;
  }
  if (abs(potOpen - potClosed) < 300) {
    Serial.println("POT_OPEN and POT_CLOSED are too close (< 300) - check the pot.");
    return;
  }
  if (!reachedClosed(readPot())) {
    Serial.println("Flap is not closed (pot). Close it first with i, then t again.");
    return;
  }
  const char* why;
  Serial.println("FLAP TEST 1) paying out until POT_OPEN (any key stops)");
  openTimeMs = winchRun(true, FLAP_TEST_MAX_MS, why, true);
  Serial.print("   OPEN: ");
  Serial.print(why);
  Serial.print(", ");
  Serial.print(openTimeMs);
  Serial.print(" ms, pot ");
  Serial.println(readPot());
  if (strcmp(why, "key pressed") == 0) return;
  Serial.println("   Press Enter to close the flap (s + Enter = stop here, flap stays open).");
  char k = waitForEnter(60000);
  if (k == 0 || k == 's' || k == 'S') {
    Serial.println("   Test stopped. Close the flap later with i.");
    return;
  }
  Serial.println("FLAP TEST 2) winding in until POT_CLOSED");
  closeTimeMs = winchRun(false, FLAP_TEST_MAX_MS, why, true);
  Serial.print("   CLOSED: ");
  Serial.print(why);
  Serial.print(", ");
  Serial.print(closeTimeMs);
  Serial.print(" ms, pot ");
  Serial.println(readPot());
  haveFlapTest = true;
  Serial.print("  -> const unsigned long FLAP_TIMEOUT_MS = ");
  Serial.print(recommendedFlapTimeout());
  Serial.println(";");
}

unsigned long recommendedFlapTimeout() {
  unsigned long longest = max(openTimeMs, closeTimeMs);
  unsigned long t = longest * 3 / 2 + 2000;
  return ((t + 999) / 1000) * 1000;  // round up to a whole second
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% TRAVEL TIME (no encoder) %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
// Drive until the switch at that end is pressed. Returns the time in ms, 0 = failed (message printed).
// creepAtMs >= 0: drop to CART_SLOW_DUTY after that time (the slow-down of the main program), -1 = never
unsigned long runToSwitch(int dir, long creepAtMs) {
  int target = dir > 0 ? FAR_SWITCH : HOME_SWITCH, behind = dir > 0 ? HOME_SWITCH : FAR_SWITCH;
  if (pressed(target)) return 1;  // already there
  bool leftBehind = !pressed(behind), creeping = false;
  unsigned long t0 = millis();
  driveCart(dir * cartDuty);
  while (true) {
    unsigned long t = millis() - t0;
    if (keyStop()) {
      Serial.println("   key pressed - stopped");
      return 0;
    }
    if (!creeping && creepAtMs >= 0 && (long)t >= creepAtMs) {
      creeping = true;
      driveCart(dir * CART_SLOW_DUTY);
    }
    if (pressed(target)) {
      delayMicroseconds(5000);
      if (pressed(target)) {
        driveCart(0);
        return t;
      }
    }
    if (!pressed(behind))
      leftBehind = true;
    else if (leftBehind || t > LEAVE_SWITCH_MS) {
      driveCart(0);
      Serial.println("   !! WRONG WAY: the switch behind the cart was pressed / never released.");
      Serial.println("      Unplug 12 V and swap the two cart motor wires (DRV8871 cart OUT1/OUT2).");
      return 0;
    }
    if (t > TRAVEL_MAX_MS) {
      driveCart(0);
      Serial.println("   !! switch not reached in 25 s (switch? cart stuck? duty too low?)");
      return 0;
    }
  }
}

void measureTravel() {
  if (pressed(HOME_SWITCH) && pressed(FAR_SWITCH)) {
    Serial.println("Home AND far read PRESSED: check the switch wiring (NC) first.");
    return;
  }
  Serial.print("TRAVEL TIME at duty ");
  Serial.print(cartDuty);
  Serial.println(" (any key stops). 1) to the home switch");
  if (!runToSwitch(-1, -1)) return;
  delay(400);
  unsigned long sumF = 0, sumB = 0, minF = 999999, maxF = 0, minB = 999999, maxB = 0;
  for (int i = 1; i <= TRAVEL_RUNS; i++) {
    unsigned long f = runToSwitch(+1, -1);
    if (f <= 1) return;
    delay(400);
    unsigned long b = runToSwitch(-1, -1);
    if (b <= 1) return;
    delay(400);
    Serial.print("   run ");
    Serial.print(i);
    Serial.print(": home -> far ");
    Serial.print(f);
    Serial.print(" ms, far -> home ");
    Serial.print(b);
    Serial.println(" ms");
    sumF += f;
    sumB += b;
    minF = min(minF, f);
    maxF = max(maxF, f);
    minB = min(minB, b);
    maxB = max(maxB, b);
  }
  travelFwdMs = sumF / TRAVEL_RUNS;
  travelBackMs = sumB / TRAVEL_RUNS;
  travelDuty = cartDuty;
  haveTravel = true;
  Serial.print("  mean: home -> far ");
  Serial.print(travelFwdMs);
  Serial.print(" ms (spread ");
  Serial.print(maxF - minF);
  Serial.print("), far -> home ");
  Serial.print(travelBackMs);
  Serial.print(" ms (spread ");
  Serial.print(maxB - minB);
  Serial.println(")");
  if (maxF - minF > travelFwdMs / 20 || maxB - minB > travelBackMs / 20)
    Serial.println(
        "  ?? Runs differ by more than 5 %: belt slipping, cart sticking, or duty too low. Try + and k again.");
  if (SLOW_BEFORE_MS > 0) {
    Serial.print("  2) the same with the slow-down (duty ");
    Serial.print(CART_SLOW_DUTY);
    Serial.print(" for the last ");
    Serial.print(SLOW_BEFORE_MS);
    Serial.println(" ms before the switch)");
    unsigned long sf = 0, sb = 0;
    for (int i = 1; i <= TRAVEL_RUNS; i++) {
      unsigned long f = runToSwitch(+1, (long)travelFwdMs - (long)SLOW_BEFORE_MS);
      if (f <= 1) return;
      delay(400);
      unsigned long b = runToSwitch(-1, (long)travelBackMs - (long)SLOW_BEFORE_MS);
      if (b <= 1) return;
      delay(400);
      Serial.print("   slow run ");
      Serial.print(i);
      Serial.print(": home -> far ");
      Serial.print(f);
      Serial.print(" ms, far -> home ");
      Serial.print(b);
      Serial.println(" ms");
      sf += f;
      sb += b;
    }
    travelFwdSlowMs = sf / TRAVEL_RUNS;
    travelBackSlowMs = sb / TRAVEL_RUNS;
    Serial.print("  mean with slow-down: ");
    Serial.print(travelFwdSlowMs);
    Serial.print(" / ");
    Serial.print(travelBackSlowMs);
    Serial.println(" ms");
    Serial.println(
        "  Did the cart creep gently onto the switch? Too slow / stuck: raise CART_SLOW_DUTY in both sketches.");
  }
  Serial.println("  Cart is at HOME. Next: g drives to the middle by time - check it with a tape.");
}

// Speed step test for the encoder controller: forward at the current duty for 1.2 s, encoder logged every
// 50 ms, brake, wait, then the same backward (cart ends where it started). Stops at a switch or on any key.
bool stepRun(int dir) {
  long c0 = readCount();
  bool homeAtStart = pressed(HOME_SWITCH), farAtStart = pressed(FAR_SWITCH);
  Serial.print("STEP ");
  Serial.print(dir > 0 ? "forward" : "backward");
  Serial.print(" duty ");
  Serial.println(cartDuty);
  Serial.println("  t_ms count");
  unsigned long t0 = millis(), tLog = 0;
  driveCart(dir * cartDuty);
  while (millis() - t0 < 1200) {
    if (keyStop()) {
      Serial.println("  key pressed - stopped");
      return false;
    }
    if ((!homeAtStart && pressed(HOME_SWITCH)) || (!farAtStart && pressed(FAR_SWITCH))) {
      driveCart(0);
      Serial.println("  switch hit - stopped");
      return false;
    }
    if (millis() - t0 >= tLog) {
      Serial.print("  ");
      Serial.print(millis() - t0);
      Serial.print(" ");
      Serial.println(readCount() - c0);
      tLog += 50;
    }
  }
  driveCart(0);
  delay(300);
  Serial.print("  after brake: ");
  Serial.println(readCount() - c0);
  return true;
}
void stepTest() {
  if (!HAVE_ENCODER) {
    Serial.println("Encoder OFF.");
    return;
  }
  if (stepRun(+1)) {
    delay(500);
    stepRun(-1);
  }
}

void goMiddle() {
  if (!haveTravel) {
    Serial.println("Measure the travel time first: k");
    return;
  }
  if (cartDuty != travelDuty) {
    Serial.println("Duty changed since k - type k again (the times belong to one duty).");
    return;
  }
  int dir;
  unsigned long t;
  if (pressed(HOME_SWITCH)) {
    dir = +1;
    t = travelFwdMs / 2;
  } else if (pressed(FAR_SWITCH)) {
    dir = -1;
    t = travelBackMs / 2;
  } else {
    Serial.println("Cart must be ON the home or far switch (jog with b / f until it stops there).");
    return;
  }
  Serial.print("MIDDLE: drive ");
  Serial.print(dir > 0 ? "forward" : "back");
  Serial.print(" for ");
  Serial.print(t);
  Serial.println(" ms");
  unsigned long t0 = millis();
  driveCart(dir * cartDuty);
  while (millis() - t0 < t) {
    if (keyStop()) {
      Serial.println("   key pressed - stopped");
      return;
    }
  }
  driveCart(0);
  Serial.println(
      "  Now measure with a tape: L = full travel (cart position at home -> at far), a = cart position now from home.");
  Serial.println(
      "  Middle is L/2. If the cart stopped short, set in the main program (from home; from far the sign flips):");
  Serial.print("    BIN_TRIM_MS[2] = (L/2 - a) / L * ");
  Serial.print(travelFwdMs);
  Serial.println("   (ms, + = drive longer)");
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% SUMMARY %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
void printBinArray() {
  Serial.print("const float BIN_POSITION_MM[4] = {0");
  for (int n = 1; n <= 3; n++) {
    Serial.print(", ");
    Serial.print(haveBin[n] ? binMM[n] : DEFAULT_BIN_MM[n], 0);
  }
  Serial.print("};      // ");
  for (int n = 1; n <= 3; n++) {
    Serial.print("bin");
    Serial.print(n);
    Serial.print(haveBin[n] ? " measured " : " DEFAULT ");
  }
  Serial.println();
}

void printSummary() {
  Serial.println();
  Serial.println("// ===== paste into Trash_Cart_Timed.ino (CONSTANTS section) =====");
  if (HAVE_ENCODER) {
    Serial.print("const float COUNTS_PER_REV = ");
    Serial.print(countsPerRev(), 1);
    Serial.println(haveCountsPerRev ? ";   // measured with 'c'" : ";   // NOT MEASURED - placeholder, run 'c'");
  }
  Serial.print("const int  CART_DUTY      = ");
  Serial.print(haveTravel ? travelDuty : cartDuty);
  Serial.println(";       // duty used for the travel times");
  Serial.print("const int  CART_SLOW_DUTY = ");
  Serial.print(CART_SLOW_DUTY);
  Serial.println(";");
  Serial.print("const unsigned long SLOW_BEFORE_MS = ");
  Serial.print(SLOW_BEFORE_MS);
  Serial.println(";");
  if (haveTravel) {
    Serial.print("const unsigned long TRAVEL_FWD_MS       = ");
    Serial.print(travelFwdMs);
    Serial.println(";   // measured with 'k'");
    Serial.print("const unsigned long TRAVEL_BACK_MS      = ");
    Serial.print(travelBackMs);
    Serial.println(";");
    Serial.print("const unsigned long TRAVEL_FWD_SLOW_MS  = ");
    Serial.print(travelFwdSlowMs);
    Serial.println(";");
    Serial.print("const unsigned long TRAVEL_BACK_SLOW_MS = ");
    Serial.print(travelBackSlowMs);
    Serial.println(";");
  } else {
    Serial.println(
        "// TRAVEL_FWD_MS / TRAVEL_BACK_MS: NOT MEASURED (k). Leave 0: the main program measures at power-up.");
  }
  Serial.print("const int WINCH_OPEN_SIGN = ");
  Serial.print(winchOpenSign > 0 ? "+1" : "-1");
  Serial.println(";        // check with 'o': it must pay the cord out");
  Serial.print("const int  POT_CLOSED = ");
  Serial.print(havePotClosed ? potClosed : DEFAULT_POT_CLOSED);
  Serial.println(havePotClosed ? ";           // saved with 'x'" : ";           // NOT MEASURED - close the flap, type x");
  Serial.print("const int  POT_OPEN   = ");
  Serial.print(havePotOpen ? potOpen : DEFAULT_POT_OPEN);
  Serial.println(havePotOpen ? ";           // saved with 'y'" : ";           // NOT MEASURED - open the flap, type y");
  if (haveFlapTest) {
    Serial.print("const unsigned long FLAP_TIMEOUT_MS = ");
    Serial.print(recommendedFlapTimeout());
    Serial.println("; // from 't': 1.5 x longest flap move + 2 s");
  }
  if (HAVE_ENCODER) printBinArray();
  if (HAVE_ENCODER && haveFar) {
    Serial.print("const float MAX_TRAVEL_MM = ");
    Serial.print(farMM - 10, 0);
    Serial.println(";      // far switch minus 10 mm");
  }
  if (HAVE_ENCODER) {
    Serial.println("// BIN_POSITION_MM guidance: start with the cart ON the home switch, run 'd',");
    Serial.println("//   push the cart until the hatch is centred over the bin, press Enter, type the bin number.");
    Serial.println("//   Bin 1 is at home (0) on this cart if the hatch is already over it there.");
  } else {
    Serial.println("// Bins (no encoder): bin 1 = home switch, bin 3 = far switch, bin 2 = middle by time.");
    Serial.println("//   Tune bin 2 with BIN_TRIM_MS[2] after 'g' and a tape measure.");
  }
  Serial.println("// =====================================================================");
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% COMMANDS %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
// Reads one typed line. Returns its first character and how many times that
// character repeats at the start (e.g. "fff" -> 'f', 3).
char readCommand(int& repeats) {
  char c = Serial.read();
  stopAll();  // ANY character stops the motors first
  repeats = 1;
  bool sameRun = true;
  unsigned long t = millis();
  while (millis() - t < LINE_WAIT_MS) {  // collect the rest of the line
    if (Serial.available()) {
      char n = Serial.read();
      t = millis();
      if (n == '\n') break;
      if (sameRun && n == c)
        repeats++;
      else
        sameRun = false;
    }
  }
  if (c >= 'A' && c <= 'Z') c = c + ('a' - 'A');
  return c;
}

void runCommand(char c, int repeats) {
  switch (c) {
    case 'h':
    case '?': printHelp(); break;
    case 'm':
      monitorOn = !monitorOn;
      Serial.println(monitorOn ? "Monitor ON (m = off)" : "Monitor OFF");
      break;
    case 'p': printSensorLine(); break;
    case 'z':
      zeroCount();
      Serial.println("Encoder count = 0");
      break;
    case 'c':
      if (HAVE_ENCODER)
        calibrateCountsPerRev();
      else
        Serial.println("Encoder OFF (HAVE_ENCODER = false).");
      break;
    case 'd':
      if (HAVE_ENCODER)
        measureDistance();
      else
        Serial.println("Encoder OFF (HAVE_ENCODER = false).");
      break;
    case 'k': measureTravel(); break;
    case 'g': goMiddle(); break;
    case 'v': stepTest(); break;
    case 'f': cartJog(+1, CART_JOG_MS * repeats); break;
    case 'b': cartJog(-1, CART_JOG_MS * repeats); break;
    case '+': changeDuty(+repeats); break;
    case '-': changeDuty(-repeats); break;
    case 'o': winchJog(true, WINCH_JOG_MS * repeats); break;
    case 'i': winchJog(false, WINCH_JOG_MS * repeats); break;
    case 'w': flipWinchSign(); break;
    case 't': flapTimingTest(); break;
    case 'x': savePotClosed(); break;
    case 'y': savePotOpen(); break;
    case 'r': printSummary(); break;
    case 's': Serial.println("STOP: both motors braked"); break;  // already stopped in readCommand
    case '\r':
    case '\n':
    case ' ': break;  // empty line: motors stopped, nothing else
    default:
      Serial.print("Unknown command '");
      Serial.print(c);
      Serial.println("' - type h for the menu");
      break;
  }
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%% SETUP / LOOP %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
void setup() {
  // 1) Motor outputs LOW first (DRV8871 coasts) - before anything else
  pinMode(CART_IN1, OUTPUT);
  digitalWrite(CART_IN1, LOW);
  pinMode(CART_IN2, OUTPUT);
  digitalWrite(CART_IN2, LOW);
  pinMode(WINCH_IN1, OUTPUT);
  digitalWrite(WINCH_IN1, LOW);
  pinMode(WINCH_IN2, OUTPUT);
  digitalWrite(WINCH_IN2, LOW);
  // 2) PWM on the motor pins, then brake
  ledcAttach(CART_IN1, PWM_FREQ, PWM_BITS);
  ledcAttach(CART_IN2, PWM_FREQ, PWM_BITS);
  ledcAttach(WINCH_IN1, PWM_FREQ, PWM_BITS);
  ledcAttach(WINCH_IN2, PWM_FREQ, PWM_BITS);
  stopAll();

  Serial.begin(115200);
  pinMode(HOME_SWITCH, INPUT_PULLUP);
  pinMode(FAR_SWITCH, INPUT_PULLUP);
  pinMode(RESET_BUTTON, INPUT_PULLUP);  // pin 21 (flap-closed switch) not used
  analogReadResolution(12);
  if (HAVE_ENCODER) {
    pinMode(ENC_A, INPUT_PULLUP);
    pinMode(ENC_B, INPUT_PULLUP);  // 25/26 have internal pull-ups
    attachInterrupt(ENC_A, ENCAisr, CHANGE);
    attachInterrupt(ENC_B, ENCBisr, CHANGE);
  }

  delay(1000);
  Serial.println();
  Serial.println("102b Trash Cart BRING-UP sketch - motors are OFF.");
  Serial.println("Start with 12 V UNPLUGGED: type m and check every sensor.");
  printHelp();
}

void loop() {
  if (Serial.available()) {
    int repeats;
    char c = readCommand(repeats);
    runCommand(c, repeats);
  }
  if (monitorOn && millis() - lastMonitorMs >= MONITOR_MS) {
    lastMonitorMs = millis();
    printSensorLine();
  }
}
