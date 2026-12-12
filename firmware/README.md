# Firmware (ESP32)

All sketches target an **ESP32 DevKitC V4** with the Arduino IDE and the ESP32 board package 3.x.
Each sketch lives in a folder of the same name, as the Arduino IDE requires.

| Sketch | Purpose | Status |
|---|---|---|
| [`Trash_Cart_Main`](Trash_Cart_Main/Trash_Cart_Main.ino) | **Main program, exactly as it ran on the cart.** Encoder-based position + velocity control. | Tested on the cart |
| [`Trash_Cart_Main_Next`](Trash_Cart_Main_Next/Trash_Cart_Main_Next.ino) | Main program plus flap jog (`o`/`i`) and "nothing moves after power-up". | Compiles, never uploaded |
| [`Trash_Cart_Course_Format`](Trash_Cart_Course_Format/Trash_Cart_Course_Format.ino) | Same logic as `Trash_Cart_Main`, restructured into the course's event-checker / service-function format. | Compiles, not tested on the cart |
| [`Trash_Cart_Timed`](Trash_Cart_Timed/Trash_Cart_Timed.ino) | Fallback **without the encoder**: position from travel time between the limit switches. | Compiles, fallback only |
| [`Trash_Cart_Bringup`](Trash_Cart_Bringup/Trash_Cart_Bringup.ino) | Bring-up and calibration: test every sensor and motor on its own, measure constants. | Used during assembly |

The keyboard-controlled demo sketch lives with its GUI in [`../keyboard-demo`](../keyboard-demo).

## Uploading

The board has no working auto-reset. Hold **BOOT**, tap **EN**, keep holding BOOT, start the upload, then tap EN again.
Close the Serial Monitor and the vision script first, the serial port can only be opened once.

## Serial commands (`Trash_Cart_Main`)

115200 baud, line ending "Newline". Type one character and press Enter.

| Command | Action |
|---|---|
| `1` / `2` / `3` | Job: drive to that bin, open the flap, wait 3 s, close the flap, drive home, print `Bin n done.` |
| `s` | STOP: both motors off |
| `r` or reset button | Restart: close the flap, home (no calibration run) |
| `k` | Calibration run home → far → home (IDLE only) |
| `z` | Current flap position counts as "closed" (until power-off) |
| `p` | Status (state, encoder count, switches, pot) |
| `d` | Toggle debug output of the control loops |
| `j` / `g` | Test move: 1500 counts away from home / back home (flap untouched) |
| `h` | Help |

## How `Trash_Cart_Main` works

**Power-up sequence:** close flap → home the cart → calibration run home → far → home (measures the track length `FAR_COUNTS`) → IDLE.

- **State machine:** `switch (state)` in `loop()`. States: `S_START_CLOSE`, `S_HOMING`, `S_CAL_FWD`, `S_CAL_BACK`, `S_IDLE`, `S_MOVE`, `S_FLAP_OPEN`, `S_FLAP_WAIT`, `S_FLAP_CLOSE`, `S_STOPPED`.
- **Interrupts:** 1 kHz hardware timer (time base, 100 Hz control tick); external interrupts on encoder A/B, both limit switches and the reset button.
- **Cascaded cart control at 100 Hz:**
  - *Position loop:* trapezoidal profile, `v = min(V_MAX, sqrt(2·a·s))`, produces the velocity set-point.
  - *Velocity loop:* measured feed-forward `duty = 139 + v/33`, plus PI with anti-windup, plus a break-away kick for static friction.
- **Switch search:** the last 3000 counts before a switch run slowly, then the cart keeps creeping until the switch is really pressed (motor PWM noise makes the encoder drift).
- **Self-calibration:** every arrival at home zeroes the encoder; every arrival at the far switch re-measures `FAR_COUNTS` (accepted if within 15 %).
- **Flap control:** P controller on the potentiometer with a minimum duty of 200. Detects when the door lies on its stop (pot still for 1 s) and re-learns the closed value. A second, time-based check stops the winch if a move takes longer than 1.25 × the learned time + 2 s.
- **Safety:** cart stalled, encoder cable off, switch not found, wrong direction, timeout, pot out of range, winch stalled → STOP with a `!! ...` message. Stopping means *coast* (both driver inputs LOW), so a loose wire can never mean full speed.

### Key constants (top of the sketch)

| Constant | Value | Meaning |
|---|---|---|
| `FAR_COUNTS_HARD` | 30845 | Track length in encoder counts (re-measured at start, last 30682) |
| `POT_CLOSED` / `POT_OPEN` | 1220 / 2321 | Flap pot readings (12-bit ADC) |
| `WINCH_OPEN_SIGN` | −1 | Winch direction |
| `V_MAX` / `V_SWITCH` | 2400 / 600 counts/s | Cruise speed / switch approach speed |
| `ACCEL` / `DECEL` | 3000 counts/s² | Gentle, the belt slips in its clamps under hard pulls |

## `Trash_Cart_Main_Next`

Same as the main program, plus:

- `o` lowers the flap for 0.5 s, `i` raises it for 0.5 s (IDLE or STOPPED only). Then press `z` to store the position as closed.
- **Nothing moves after power-up.** The program waits in STOPPED until `r` or the reset button.
- The encoder count is saved and restored around a jog (the winch disturbs the encoder).

## `Trash_Cart_Course_Format`

Same logic and numbers as the main program, laid out like the course examples:

- Pins as `const int PIN_...`, `enum State` + `stateName()`, `changeState()` prints `--> State: ...`
- An **EVENT CHECKERS** block (`checkBinCommand()`, `checkCartAtTarget()`, `checkCartAtSwitch()`, `checkFlapOpen()`, `checkFlapClosed()`, `checkDumpTimeOver()`, `checkCartFault()`, ...)
- A **SERVICES** block (`serviceStartJob()`, `serviceStopCart()`, `serviceZeroEncoder()`, `serviceStartOpeningFlap()`, `serviceStartReturnHome()`, `serviceEnterFault()`, ...)
- States: `CLOSING_AT_START`, `HOMING`, `CALIBRATING_TO_FAR`, `CALIBRATING_TO_HOME`, `IDLE`, `MOVING_TO_BIN`, `OPENING_FLAP`, `DUMPING`, `CLOSING_FLAP`, `RETURNING_HOME`, `FAULT`

## `Trash_Cart_Timed`

Written when the encoder seemed broken (the real cause was a missing ground connection). Position comes from **travel time**: bins 1 and 3 are the switches, bin 2 is half the measured travel time from whichever switch the cart is on, with a slow-down just before each switch.

- Commands: `1`/`2`/`3`, `s`, `r`, `k` (re-measure travel times), `p`, `h`
- Constants: `CART_DUTY = 230`, `TRAVEL_FWD_MS` / `TRAVEL_BACK_MS` (0 = measure at start), `UPDATE_TRAVEL_ON_FULL_RUN = true`

## `Trash_Cart_Bringup`

Test every part on its own before running the main program. Any key stops a running motor.

| Command | Action |
|---|---|
| `m` / `p` | Sensor monitor on/off / print once |
| `z` / `c` / `d` | Zero encoder / measure counts per revolution by hand / measure distance by hand |
| `f` / `b` | Short cart move forward / back (`fff` = 3× longer) |
| `+` / `-` | Cart duty up / down |
| `k` | Measure travel time home → far → home |
| `g` | Drive to the middle by time |
| `o` / `i` | Winch lower / raise, 0.5 s each |
| `x` / `y` | Store current pot reading as `POT_CLOSED` / `POT_OPEN` |
| `w` | Reverse winch direction (starts at +1 after each upload, the main program needs −1) |
| `t` | Flap test open / close |
| `r` | Summary: constants to copy into the main program |
| `s` / `h` | Stop / help |

## Formatting

The sketches are formatted with the [`.clang-format`](../.clang-format) in the repo root:

```bash
clang-format -i firmware/*/*.ino keyboard-demo/*/*.ino
```
