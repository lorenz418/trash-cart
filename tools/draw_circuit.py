"""Draw the circuit diagram for Trash_Cart_Main.ino as PNG + PDF.

Encoder on pins 25/26, no capacitor, no flap-closed switch.

Usage: python draw_circuit.py <out_stem>
"""

import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyBboxPatch, Rectangle

V12, GND, V33, SIG, MOT = "#d62728", "#7f7f7f", "#e0a030", "#2f6fd6", "#2ca05a"
fig, ax = plt.subplots(figsize=(17, 12))
ax.set_xlim(0, 170)
ax.set_ylim(0, 120)
ax.set_aspect("equal")
ax.axis("off")


def rbox(x, y, w, h, fc="#f7f7f7", ec="k", ls="-"):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.4", fc=fc, ec=ec, ls=ls, lw=1.6, zorder=2))


def wire(xs, ys, c, lw=2.2, ls="-"):
    ax.plot(xs, ys, color=c, lw=lw, ls=ls, solid_capstyle="round", zorder=1)


def dot(x, y, c="k"):
    ax.add_patch(Circle((x, y), 0.7, fc=c, ec=c, zorder=3))


def lab(x, y, t, ha="left", c="k", fs=10, w="normal", va="center"):
    ax.text(x, y, t, ha=ha, va=va, fontsize=fs, color=c, weight=w, zorder=4)


ax.text(
    85,
    117.5,
    "Trash Cart (Group 24): circuit diagram, matches Trash_Cart_Main.ino (2026-11-29)",
    ha="center",
    fontsize=16,
    weight="bold",
)
for i, (c, t) in enumerate([(V12, "+12 V"), (GND, "Ground"), (V33, "3.3 V"), (SIG, "Signal"), (MOT, "Motor leads")]):
    wire([4 + i * 24, 10 + i * 24], [111, 111], c, lw=4)
    lab(11.5 + i * 24, 111, t, fs=11)
dot(126, 111)
lab(128, 111, "= joined (crossing lines without a dot are not joined)", fs=10)

# ---- supply, fuse, buses
rbox(68, 97, 34, 9)
lab(85, 103.5, "12 V 5 A DC supply", ha="center", fs=12, w="bold")
lab(77, 99, "+", ha="center", fs=12)
lab(93, 99, "-", ha="center", fs=12)
wire([77, 77], [97, 86], V12)
lab(
    73.5,
    92,
    "no fuse: the supply has its own short-circuit\nprotection, the DRV8871s limit the motor current",
    ha="right",
    fs=9,
)
wire([93, 93], [97, 82], GND)
wire([8, 162], [86, 86], V12, lw=3)
lab(9, 87.8, "+12 V (screw terminal)", c=V12, fs=10)
wire([8, 162], [82, 82], GND, lw=3)
lab(9, 80.2, "GND (screw terminal)", c="#555", fs=10)
dot(77, 86, V12)
dot(93, 82, GND)

# ---- ESP32
ex, ey, ew, eh = 66, 18, 38, 56
rbox(ex, ey, ew, eh, fc="#1f3b70")
lab(ex + ew / 2, ey + eh / 2 + 3, "ESP32", ha="center", c="w", fs=18, w="bold")
lab(ex + ew / 2, ey + eh / 2 - 2, "DevKitC V4", ha="center", c="w", fs=12)
lab(ex + ew / 2, ey + eh / 2 - 6.5, "powered by USB (laptop)", ha="center", c="#cfd8ea", fs=10)
wire([85, 85], [82, ey + eh + 0.4], GND)
dot(85, 82, GND)
lab(85, ey + eh - 2.5, "GND", ha="center", c="w", fs=10)
for p, y in {"32": 66, "33": 60, "35": 40}.items():
    lab(ex + 1.5, y, p, c="w", fs=12, w="bold")
for p, y in {"16": 66, "17": 60, "18": 48, "19": 36, "27": 26}.items():
    lab(ex + ew - 1.5, y, p, ha="right", c="w", fs=12, w="bold")
lab(ex + 1.5, ey + 3, "3V3", c="w", fs=10)
lab(ex + ew - 1.5, ey + 3, "GND", ha="right", c="w", fs=10)
lab(ex + ew / 2, ey + 10, "not used: 21", ha="center", c="#ffcf6a", fs=9.5)
for p, y in {"25": 43, "26": 40.5}.items():
    lab(ex + ew - 1.5, y, p, ha="right", c="w", fs=11, w="bold")


def driver(x, name, out_left):
    rbox(x, 55, 22, 18)
    lab(x + 11, 64.5, name, ha="center", fs=12, w="bold")
    lab(x + 11, 61.2, "DRV8871", ha="center", fs=10)
    lab(x + 4, 71, "VM", ha="center", fs=9.5)
    lab(x + 18, 71, "GND", ha="center", fs=9.5)
    lo, ro = ("OUT1", "OUT2"), ("IN1", "IN2")
    if not out_left:
        lo, ro = ro, lo
    lab(x + 1.2, 66, lo[0], fs=9)
    lab(x + 1.2, 58, lo[1], fs=9)
    lab(x + 20.8, 66, ro[0], ha="right", fs=9)
    lab(x + 20.8, 58, ro[1], ha="right", fs=9)
    wire([x + 4, x + 4], [73.4, 86], V12)
    dot(x + 4, 86, V12)
    wire([x + 18, x + 18], [73.4, 82], GND)
    dot(x + 18, 82, GND)


# winch driver: OUT on the left (motor), IN on the right (ESP32)
driver(30, "Winch", True)
wire([52.4, ex], [66, 66], SIG)
wire([52.4, ex], [60, 60], SIG)
wire([52.4, 52.4], [58, 60], SIG)
rbox(3, 55, 20, 18)
lab(13, 70, "Winch motor", ha="center", fs=11, w="bold")
lab(13, 62.5, "JGY-370\n12 V, 10 rpm,\nworm gear\n(on the cart,\nvia drag chain)", ha="center", fs=9)
wire([23.4, 29.6], [66, 66], MOT, lw=2.6)
wire([23.4, 29.6], [58, 58], MOT, lw=2.6)
# cart driver: IN on the left (ESP32), OUT on the right (motor)
driver(118, "Cart", False)
wire([ex + ew, 117.6], [66, 66], SIG)
wire([ex + ew, 117.6], [60, 60], SIG)
wire([117.6, 117.6], [60, 58], SIG)
rbox(146, 53, 21, 21)
lab(156.5, 71, "Cart motor", ha="center", fs=11, w="bold")
lab(156.5, 66, "JGB37-520\n12 V, 178 rpm\n(on the frame)", ha="center", fs=9)
wire([140.4, 145.6], [66, 66], MOT, lw=2.6)
wire([140.4, 145.6], [58, 58], MOT, lw=2.6)
ax.add_patch(Rectangle((147.5, 54.2), 18.5, 5.2, fc="#e8f1fb", ec="#1f5fa8", zorder=3))
lab(156.7, 56.8, "Hall encoder\nA   B  VCC GND", ha="center", c="#1f3b70", fs=7.5)
# encoder A -> 25, B -> 26 (EXTERNAL interrupts, CHANGE), VCC -> 3.3 V rail, GND -> GND rail
wire([ex + ew, 158, 158], [43, 43, 53.8], SIG)
wire([ex + ew, 160.5, 160.5], [40.5, 40.5, 53.8], SIG)
wire([163, 163], [53.8, 14], V33)
dot(163, 14, V33)
wire([165.3, 165.3], [53.8, 10], GND)
dot(165.3, 10, GND)
lab(105.3, 38.1, "A/B: ext. interrupts", fs=7, c=SIG)

# ---- limit switches (NC wiring)
for nm, y in (("Home switch", 48), ("Far switch", 36)):
    rbox(124, y - 3.5, 22, 7)
    lab(135, y + 1, nm, ha="center", fs=10.5, w="bold")
    lab(135, y - 1.8, "Omron D2F-01L", ha="center", fs=8.5)
    wire([ex + ew, 123.6], [y, y], SIG)
    lab(121.5, y + 1.3, "NC", ha="right", fs=8.5, c=SIG)
    wire([146.4, 156], [y, y], GND)
    lab(148, y + 1.3, "COM", fs=8.5, c="#555")
    dot(156, y, GND)
wire([156, 156], [48, 10], GND)
lab(
    129,
    27,
    "NC wiring + INPUT_PULLUP:\npressed = HIGH, a broken wire\n"
    "also reads 'pressed' (fail-safe).\nEXTERNAL INTERRUPTS (CHANGE).",
    fs=8.5,
    va="center",
)

# ---- optional stop/reset button
rbox(108, 12.5, 18, 7.5, fc="#ffffff", ls="--")
lab(117, 17.6, "Push button", ha="center", fs=10, w="bold")
lab(117, 14.6, "optional: STOP / reset", ha="center", fs=8)
wire([ex + ew, 106, 106, 107.6], [26, 26, 16, 16], SIG, ls="--")
wire([126.4, 132, 132], [16, 16, 10], GND, ls="--")
lab(107, 28.2, "pin 27, FALLING interrupt", fs=8.5, c=SIG)

# ---- pot + capacitor
rbox(5, 28, 24, 18)
lab(17, 43, "Flap pot", ha="center", fs=12, w="bold")
lab(17, 38.5, "TT P160, 10 kOhm linear\n(on the flap hinge)", ha="center", fs=9.5)
lab(8, 31, "end", fs=9.5)
lab(17, 31, "wiper", ha="center", fs=9.5)
lab(26, 31, "end", ha="right", fs=9.5)
wire([8, 8], [27.6, 14], V33)
wire([26, 26], [27.6, 10], GND)
wire([17, 17, 40, 40, ex], [27.6, 24, 24, 40, 40], SIG)
lab(42, 33, "no capacitor: 64-sample\naverage + low-pass\nin software", fs=8.5)
lab(41, 42.5, "analog in (ADC1)", fs=9, c=SIG)

# ---- breadboard rails
wire([5, 166], [14, 14], V33, lw=3)
lab(6, 15.6, "breadboard 3.3 V rail", c="#b07800", fs=10)
wire([5, 167], [10, 10], GND, lw=3)
lab(6, 8.2, "breadboard GND rail", c="#555", fs=10)
wire([ex + 3, ex + 3], [ey - 0.4, 14], V33)
dot(ex + 3, 14, V33)
dot(8, 14, V33)
wire([ex + ew - 3, ex + ew - 3], [ey - 0.4, 10], GND)
for x in (ex + ew - 3, 26, 156, 132):
    dot(x, 10, GND)
lab(85, 4, "Common ground: the 12 V supply GND, both DRV8871 GNDs and the ESP32 GND are joined.", ha="center", fs=10)

fig.savefig(sys.argv[1] + ".png", dpi=110, bbox_inches="tight")
fig.savefig(sys.argv[1] + ".pdf", bbox_inches="tight")
print("ok")
