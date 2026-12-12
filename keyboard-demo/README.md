# Trash Cart: Keyboard Demo

![Keyboard GUI during a dump cycle (practice mode)](../docs/images/keyboard_gui_dump_cycle.png)

Manual control of the cart from the MacBook keyboard, for showing the basic motions. No camera, no OpenAI key, no Python packages.

| File | What it is |
|---|---|
| `Trash_Cart_Keyboard_Demo/Trash_Cart_Keyboard_Demo.ino` | ESP32 sketch. Same pins, constants and control loops as `Trash_Cart_Main`, but every motion is started and stopped by a key. |
| `keyboard_gui.html` | The GUI. Runs in Google Chrome and talks to the ESP32 over USB (Web Serial). |
| `start_gui.command` | Double-click to open the GUI in Chrome. |

**Status: the sketch compiles (ESP32 core 3.3.11) and the GUI was tested in practice mode. It has not run on the cart yet.** Do the first test with a hand on the 12 V plug.

## Start

1. Upload `Trash_Cart_Keyboard_Demo/Trash_Cart_Keyboard_Demo.ino` (hold BOOT, tap EN, keep BOOT held, upload, then press EN). Close the Serial Monitor afterwards, the port can only be open once.
2. Double-click `start_gui.command` (or open `keyboard_gui.html` in Chrome).
3. Click **Connect ESP32** and pick the USB serial port.
4. Press **H** once to home the cart. Nothing moves before a key is pressed.

**Practice mode** (button in the GUI) answers the keys with a simulated cart, to rehearse without hardware.

## Keys

| Key | What happens |
|---|---|
| `1` `2` `3` | Cart drives to that slot (1 = home end, 2 = middle, 3 = far end). Cart only, the hinge is not touched. |
| `A` / `D` | Cart moves left / right **while the key is held**, ramps down on release. |
| `H` | Home: onto the home switch, encoder = 0. |
| `W` | Open the hinge. Stops by itself when the pot says open. |
| `S` | Close the hinge. Stops by itself when closed or on its stop. |
| `E` | Dump cycle: open, hold 3 s, close. |
| **`X`** | **Stop the hinge now.** Winch off, hinge stays where it is. Works in every state, also during `E`. |
| **`Space`** / `Esc` | **Stop everything.** Both motors off. The reset button on pin 27 does the same. |
| `O` / `I` | Nudge the hinge down / up for 0.5 s without the pot. |
| `Z` | The hinge position now counts as closed (if the pot slipped). |
| `L` | Cart lock on / off. With the lock on (default) the cart only drives while the hinge reads closed. |
| `P` | Print the status to the log. |

`A` is always "left on the screen". If the home switch is on your right when you stand in front of the cart, click **Flip view**: the picture is mirrored and `A` / `D` swap, so the keys match what you see.

## Good to know

- **After `X` while closing**, the pot may still read "open" and the cart lock refuses to drive. Press `Z` (this position is closed) or `L` (lock off). The GUI shows this hint.
- **Slot 2 needs `H` first.** Slots 1 and 3 stop on the limit switches and work without homing (slowly, until the position is known).
- **A fault** (stall, pot out of range, timeout, ...) switches both motors off and shows the reason in red. There is no reset sequence: the next key starts the next motion.
- **Jog dead-man:** the GUI repeats `A` / `D` every 80 ms. If the repeats stop for 350 ms (key released, window loses focus, USB cable out), the cart ramps down by itself.
- The cart and the hinge never move at the same time: stop one before starting the other.
- The keys also work in the Arduino Serial Monitor (115200 baud): one letter = one command, `?` prints the list. Note that the letters differ from the main program (`s` closes the hinge here, STOP is `Space` or `0`).
- Jog speed is `V_JOG` (1800 counts/s), slot moves use `V_MAX` (2880, 20 % above the main program), the dump hold is `DUMP_HOLD_MS`, all at the top of the sketch.
