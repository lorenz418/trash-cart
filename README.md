# Trash Cart

**A camera-guided trash sorter. A phone camera classifies an item, then a belt-driven cart carries it along a rail and drops it into the right bin.**

Built for **MEC ENG 102B Mechatronics Design** at UC Berkeley (Fall 2026).

<p align="center">
  <img src="docs/images/cad_turntable.gif" alt="360° turntable of the Trash Cart CAD model" width="640">
</p>

<p align="center">
  <a href="cad/trash_cart.stl"><b>Rotate the 3D model in your browser</b></a> ·
  <a href="cad/trash_cart.step">STEP</a> ·
  <a href="cad/trash_cart_rev_d.f3d">Fusion 360 source</a>
  <br><sub>The STL is a lightweight preview for GitHub's viewer (small hardware removed, extrusions simplified). The STEP and Fusion files are the full model.</sub>
</p>

---

## What it does

1. You drop an item into the hopper on the cart.
2. A phone above the rail streams the hopper floor to a laptop. An OpenAI vision model labels the item as **trash**, **cans & bottles** or **paper**.
3. The laptop sends `1`, `2` or `3` over USB to an **ESP32**.
4. The ESP32 drives the cart to that bin with cascaded position + velocity control on a Hall encoder.
5. A worm-gear winch lowers the hopper's floor flap, holds it open for 3 s, and pulls it closed again. A potentiometer on the hinge closes the loop.
6. The cart returns home, re-zeroes on the limit switch and reports `Bin n done`. The laptop then waits for the next item.

```mermaid
flowchart LR
    A[Phone camera<br/>DroidCam] -->|video over WiFi| B[Laptop<br/>trash_sorter_gpt.py]
    B -->|image| C[OpenAI<br/>vision model]
    C -->|class| B
    B -->|"'1' / '2' / '3'"| D[ESP32<br/>Trash_Cart_Main]
    D -->|PWM| E[Cart motor<br/>JGB37-520 + encoder]
    D -->|PWM| F[Winch motor<br/>JGY-370 worm gear]
    G[Limit switches<br/>flap pot] --> D
    D -->|"Bin n done"| B
```

## Gallery

| Isometric | Isometric (other side) |
|---|---|
| ![Isometric front-right view](docs/images/cad_iso_front_right.png) | ![Isometric front-left view](docs/images/cad_iso_front_left.png) |

| Side elevation: cart on the rail above the three bins |
|---|
| ![Side view](docs/images/cad_side.png) |

| Underside: hopper flap on its piano hinge | Top view | End view |
|---|---|---|
| ![Underside view](docs/images/cad_iso_back.png) | ![Top view](docs/images/cad_top.png) | ![End view](docs/images/cad_front.png) |

<details>
<summary>Wireframe</summary>

![Wireframe view](docs/images/cad_wireframe.png)
</details>

## Specifications

### Mechanical

| | |
|---|---|
| Overall size | approx. 1090 × 555 × 737 mm (L × W × H, incl. camera mast) |
| Frame | 20 × 20 mm T-slot extrusion, aluminium diagonal braces (25 × 3 flat bar), printed PETG corner brackets |
| Floor | 9 mm birch plywood plate |
| Bins | 3 × 340 × 270 × 230 mm, separated by 6 mm birch plywood dividers |
| Rail | 2 × 1000 mm V-slot extrusion, 4 POM V-wheels (Ø 23.9 mm) with eccentric spacers, printed anti-lift catches |
| Cart drive | GT2 6 mm belt, 20T pulleys on an 8 mm × 388 mm drive shaft in KFL08 flange bearings, tensioned idlers |
| Hopper | Box of 3/8 in (9.5 mm) plywood panels on a laser-cut deck |
| Flap | Single floor flap on a 320 mm piano hinge, raised and lowered by cords over 624ZZ redirect bearings, fixed 85° open stop |
| Cabling | 10 × 10 mm cable chain from frame to cart |
| Camera | Smartphone in a printed clamp on a 250 mm T-slot mast |
| Electronics | ABS enclosure 150 × 100 × 70 mm, perfboard with ESP32 on headers, PG7 cable glands |

### Electrical

| Part | Model | Connection |
|---|---|---|
| Controller | ESP32 DevKitC V4 | USB from the laptop (power + serial) |
| Cart motor | JGB37-520, 12 V, 178 rpm, Hall encoder | DRV8871 #1 on GPIO 16 / 17; encoder A/B on GPIO 25 / 26 (3.3 V) |
| Winch motor | JGY-370, 12 V, 10 rpm, worm gear | DRV8871 #2 on GPIO 32 (close) / 33 (open) |
| Limit switches | 2 × Omron D2F-01L, wired **NC** | Home GPIO 18, far GPIO 19, `INPUT_PULLUP`, a broken wire reads "pressed" (fail-safe) |
| Flap position | TT P160, 10 kΩ linear pot | GPIO 35 (ADC1) |
| Reset / stop button | Push button to GND (optional) | GPIO 27 |
| Supply | 12 V / 5 A DC | All grounds joined |

![Circuit diagram](docs/images/circuit_diagram.png)

### Control

| | |
|---|---|
| Architecture | Event-driven state machine (`switch (state)` in `loop()`) |
| Time base | 1 kHz hardware timer interrupt, control loops at 100 Hz |
| Cart position loop | Trapezoidal profile, `v = min(V_MAX, √(2·a·s))`, 2400 counts/s cruise, 3000 counts/s² |
| Cart velocity loop | Measured feed-forward (`duty = 139 + v/33`) + PI with anti-windup + break-away kick |
| Track length | ≈ 30 845 encoder counts, re-measured on every home → far run |
| Flap loop | P control on the pot with a 200-duty minimum, learns its closed stop, time-based sanity check |
| Motor PWM | 20 kHz, 8-bit |
| Safety | Stall, lost encoder, wrong direction, missing switch, timeout, pot out of range, winch stall → coast to stop with a `!!` message |

## Keyboard demo

To demo the machine without the camera, a browser GUI drives the cart straight from the keyboard over **Web Serial**. It also has a **practice mode** that simulates the cart, so you can try it with no hardware connected.

![Keyboard GUI during a dump cycle](docs/images/keyboard_gui_dump_cycle.png)

| Key | Action |
|---|---|
| `1` `2` `3` | Drive to slot |
| `A` / `D` (hold) | Jog left / right |
| `H` | Home |
| `W` / `S` | Open / close the flap |
| `E` | Dump cycle (open, hold 3 s, close) |
| `X` | Stop the flap |
| `Space` / `Esc` | Stop everything |

See [`keyboard-demo/`](keyboard-demo) for the full key list and setup.

## Repository layout

```
trash-cart/
├── firmware/                 ESP32 sketches (Arduino)
│   ├── Trash_Cart_Main/          main program, as run on the cart
│   ├── Trash_Cart_Main_Next/     + flap jog, safe power-up (untested)
│   ├── Trash_Cart_Course_Format/ same logic in the course's event/service format
│   ├── Trash_Cart_Timed/         fallback without encoder
│   └── Trash_Cart_Bringup/       sensor/motor tests and calibration
├── keyboard-demo/            Web Serial GUI + its ESP32 sketch
├── vision/                   camera → OpenAI vision → serial
├── tools/draw_circuit.py     generates the circuit diagram
├── cad/                      Fusion 360 source, full STEP, preview STL
└── docs/images/              renders and screenshots
```

## Getting started

**Firmware.** Open [`firmware/Trash_Cart_Main/Trash_Cart_Main.ino`](firmware/Trash_Cart_Main/Trash_Cart_Main.ino) in the Arduino IDE with the ESP32 board package 3.x and upload it. The board has no auto-reset: hold BOOT, tap EN, upload, then tap EN. Commands and tuning constants are in [`firmware/README.md`](firmware/README.md).

**Vision.**

```bash
cd vision
python -m venv .venv && .venv/bin/pip install opencv-python pyserial openai
export OPENAI_API_KEY="sk-..."
.venv/bin/python trash_sorter_gpt.py --manual --camera http://<phone-ip>:4747/video
```

**Keyboard demo.** Upload `keyboard-demo/Trash_Cart_Keyboard_Demo`, then double-click `keyboard-demo/start_gui.command` (opens Chrome).

## Lessons learned

- **Motor PWM noise reaches the encoder.** Slow runs drifted by up to ~2600 counts. The fix was to re-zero at every switch, creep the last 3000 counts onto a switch, and freeze the count while the winch runs.
- **One missing ground looked like a broken encoder.** `Trash_Cart_Timed` was written as a fallback before the real cause turned up.
- **The pot slips in its holder.** The firmware re-learns the closed position when the flap rests on its stop. A keyed or glued coupling would be better.
- **Coast, don't brake, on a fault.** With both driver inputs LOW, a loose wire means "off", never "full speed".

## Code style

- C++: [`.clang-format`](.clang-format) (Google base, 120 columns). Run `clang-format -i firmware/*/*.ino keyboard-demo/*/*.ino`.
- Python: [`ruff`](https://docs.astral.sh/ruff/) (config in [`pyproject.toml`](pyproject.toml)). Run `ruff format . && ruff check .`.

---

<sub>Course project for MEC ENG 102B, UC Berkeley, Fall 2026.</sub>
