r"""
102b Trash Cart - camera sorter on the PC with the ChatGPT (OpenAI) vision API.

  camera (OpenCV) -> photo of the item on the flap -> OpenAI vision model: trash / cans_and_bottles / paper / empty
  -> bin number -> ESP32 over the USB cable ('1' / '2' / '3', same commands as typed in the Serial Monitor)
  -> waits for "Bin n done" -> ready for the next item.

The ESP32 runs Trash_Cart_Main.ino (unchanged). Close the Arduino Serial Monitor first (the port can only be open once).

Setup (once):
  python -m venv .venv
  .venv/bin/pip install opencv-python pyserial openai        (Windows: .venv\Scripts\pip ...)
  set the API key yourself (never put it in this file):
      Mac / Linux:         export OPENAI_API_KEY="sk-..."
      Windows PowerShell:  $env:OPENAI_API_KEY = "sk-..."
Run:
  python trash_sorter_gpt.py                       (auto: port of the ESP32, camera 0)
  python trash_sorter_gpt.py --port COM9 --camera 1 --manual
  python trash_sorter_gpt.py --camera http://<phone-ip>:4747/video   (phone camera app over WiFi)
  --dry-run : classify only, send nothing to the ESP32 (to test camera + API first)

Keys in the camera window:
  c  classify now          s  STOP the cart (sends 's')     r  reset / home (sends 'r')
  e  take a new "empty" picture (reference for the automatic trigger)     q  quit
Automatic trigger (default): when the picture differs from the empty reference and then stays still for
STILL_S seconds, it takes the photo and classifies. --manual: only on 'c'.
"""

import argparse
import base64
import os
import re
import sys
import threading
import time

import cv2
import serial
import serial.tools.list_ports
from openai import OpenAI

# ---------------- settings
MODEL = "gpt-4o-mini"  # any OpenAI model that accepts images; change if your account offers a newer one
CLASS_TO_BIN = {"trash": 1, "cans_and_bottles": 2, "paper": 3}  # bin 1 = home, 2 = middle, 3 = far
CHANGE_THRESHOLD = 12.0  # mean grey difference to the empty picture that counts as "something is there"
STILL_S = 1.0  # the picture must stay still this long before it is classified
STILL_THRESHOLD = 3.0  # mean grey difference between frames that still counts as "still"
JOB_TIMEOUT_S = 180  # max wait for "Bin n done"
PROMPT = (
    "You see the floor of a small trash hopper (a wooden flap) from above. "
    "Classify the item lying on it into exactly one category:\n"
    "- cans_and_bottles: drink cans, plastic or glass bottles\n"
    "- paper: paper, cardboard, newspaper, paper cups without lid\n"
    "- trash: anything else (wrappers, food waste, plastic bags, mixed items)\n"
    "- empty: nothing is lying on the flap\n"
    "Answer with only the category word."
)


def find_port():
    for p in serial.tools.list_ports.comports():
        if "CP210" in (p.description or "") or "SLAB" in p.device or "usbserial" in p.device:
            return p.device
    ports = [p.device for p in serial.tools.list_ports.comports()]
    return ports[0] if ports else None


class Cart:
    """Serial link to the ESP32. A reader thread collects lines; the state is read from them."""

    def __init__(self, port):
        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate, self.ser.timeout = port, 115200, 0.1
        self.ser.dtr = False  # do not reset the ESP32 when opening
        self.ser.rts = False
        self.ser.open()
        self.lines = []
        self.lock = threading.Lock()
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        buf = b""
        while True:
            try:
                buf += self.ser.read(256)
            except serial.SerialException:
                return
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode("ascii", "replace").rstrip()
                if text:
                    print("   ESP32:", text)
                    with self.lock:
                        self.lines.append(text)

    def send(self, cmd):
        self.ser.write((cmd + "\n").encode("ascii"))

    def run_job(self, n):
        """Send bin n and wait for 'Bin n done' (True) or a STOP / error (False)."""
        with self.lock:
            self.lines.clear()
        self.send(str(n))
        t0 = time.time()
        while time.time() - t0 < JOB_TIMEOUT_S:
            time.sleep(0.2)
            with self.lock:
                new, self.lines = self.lines, []
            for ln in new:
                if f"Bin {n} done" in ln:
                    return True
                if "STOPPED" in ln or ln.startswith("!!") or "busy" in ln or "stopped - type r" in ln:
                    return False
        return False


def classify(client, frame):
    ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 85])
    b64 = base64.b64encode(jpg.tobytes()).decode("ascii")
    r = client.chat.completions.create(
        model=MODEL,
        messages=[
            {
                "role": "user",
                "content": [
                    {"type": "text", "text": PROMPT},
                    {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}", "detail": "low"}},
                ],
            }
        ],
        max_completion_tokens=1000,  # newer models count their internal reasoning here too
    )
    raw = (r.choices[0].message.content or "").strip()
    print("  model answered:", repr(raw))
    word = raw.lower().replace(" ", "_").replace("-", "_").strip("._*`'\"")
    for k in list(CLASS_TO_BIN) + ["empty"]:
        if k in word:
            return k
    # looser matches on whole words only (a sentence like "I can't see" must NOT count as a can)
    words = set(re.findall(r"[a-z]+", raw.lower()))
    if words & {"cans", "bottle", "bottles", "aluminium", "aluminum", "soda"} or (words & {"can"} and len(words) <= 3):
        return "cans_and_bottles"
    if words & {"paper", "cardboard", "newspaper"}:
        return "paper"
    if words & {"trash", "garbage", "waste", "wrapper"}:
        return "trash"
    if words & {"empty", "nothing", "none"}:
        return "empty"
    return "unknown"  # anything else: the cart does NOT move


def grey(frame):
    g = cv2.cvtColor(cv2.resize(frame, (160, 120)), cv2.COLOR_BGR2GRAY)
    return cv2.GaussianBlur(g, (5, 5), 0)


def main():
    global MODEL
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None)
    ap.add_argument(
        "--camera",
        default="0",
        help="camera number (0, 1, ...) or a stream URL from a phone app, e.g. http://192.168.1.23:4747/video",
    )
    ap.add_argument("--manual", action="store_true", help="classify only when 'c' is pressed")
    ap.add_argument("--dry-run", action="store_true", help="do not send anything to the ESP32")
    ap.add_argument(
        "--model", default=MODEL, help="OpenAI model id with image input, exactly as listed in your account"
    )
    a = ap.parse_args()

    if not os.environ.get("OPENAI_API_KEY"):
        sys.exit("OPENAI_API_KEY is not set (see the top of this file).")
    client = OpenAI()
    MODEL = a.model
    print("model:", MODEL)

    cart = None
    if not a.dry_run:
        port = a.port or find_port()
        if not port:
            sys.exit("No serial port found: is the ESP32 plugged in? Use --port COMx.")
        print("ESP32 on", port)
        cart = Cart(port)

    cam = cv2.VideoCapture(int(a.camera) if a.camera.isdigit() else a.camera)
    if not cam.isOpened():
        sys.exit(f"Camera {a.camera} not found: try --camera 1")
    time.sleep(1.0)
    ok, frame = cam.read()
    empty = grey(frame)
    prev = empty
    still_since = None
    status = "ready - put an item on the flap" + ("  (press c)" if a.manual else "")

    while True:
        ok, frame = cam.read()
        if not ok:
            continue
        g = grey(frame)
        changed = cv2.absdiff(g, empty).mean() > CHANGE_THRESHOLD
        moving = cv2.absdiff(g, prev).mean() > STILL_THRESHOLD
        prev = g
        if changed and not moving:
            still_since = still_since or time.time()
        else:
            still_since = None

        view = frame.copy()
        cv2.putText(view, status, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.imshow("Trash sorter (c classify, s stop, r reset, e empty, q quit)", view)
        key = cv2.waitKey(1) & 0xFF

        if key == ord("q"):
            break
        if key == ord("s") and cart:
            cart.send("s")
            status = "STOP sent - press r to reset"
            continue
        if key == ord("r") and cart:
            cart.send("r")
            status = "reset sent (flap closes, cart homes)"
            continue
        if key == ord("e"):
            empty = g
            status = "new empty picture taken"
            continue

        trigger = key == ord("c") or (not a.manual and still_since and time.time() - still_since >= STILL_S)
        if not trigger:
            continue
        status = "classifying ..."
        print("classifying ...")
        try:
            kind = classify(client, frame)
        except Exception as ex:  # network / key / model problem: never move the cart
            print("API error:", ex)
            status = "API error - see console"
            still_since = None
            continue
        print("  ->", kind)
        if kind not in CLASS_TO_BIN:
            status = f"'{kind}' - nothing to do"
            still_since = None
            if kind == "empty":
                empty = g
            continue
        n = CLASS_TO_BIN[kind]
        status = f"{kind} -> bin {n}" + (" (dry run)" if a.dry_run else " ... cart working")
        cv2.putText(view, status, (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 200, 255), 2)
        cv2.imshow("Trash sorter (c classify, s stop, r reset, e empty, q quit)", view)
        cv2.waitKey(1)
        if cart:
            done = cart.run_job(n)
            status = f"bin {n} done - ready" if done else "cart did not finish (STOP / error) - check, then r"
        time.sleep(1.0)
        ok, frame = cam.read()
        empty = grey(frame) if ok else empty  # the flap is empty again: new reference
        prev = empty
        still_since = None

    cam.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("stopped (Ctrl+C)")
