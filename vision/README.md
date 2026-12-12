# Vision sorter (laptop)

`trash_sorter_gpt.py` is the "brain" of the cart. A phone camera looks down at the flap, the script classifies the item
with an OpenAI vision model and sends the bin number to the ESP32 over USB.

```
phone camera (DroidCam, WiFi) ─► OpenCV frame ─► OpenAI vision model ─► "1" / "2" / "3" ─► ESP32 (USB serial)
                                                                              ▲                     │
                                                                              └──── "Bin n done" ◄──┘
```

| Class | Bin |
|---|---|
| `trash` | 1 (home end) |
| `cans_and_bottles` | 2 (middle) |
| `paper` | 3 (far end) |
| `empty` / unclear | no move |

## Setup

```bash
python -m venv .venv
.venv/bin/pip install opencv-python pyserial openai
export OPENAI_API_KEY="sk-..."      # never commit the key
```

## Run

```bash
python trash_sorter_gpt.py --manual --camera http://<phone-ip>:4747/video
```

| Option | Meaning |
|---|---|
| `--manual` | Classify only on key press. Default: classify automatically once the picture differs from the empty reference and then holds still. |
| `--camera` | Camera index or stream URL |
| `--model` | OpenAI model (default `gpt-4o-mini`, any model that accepts images) |
| `--port` | ESP32 serial port (auto-detected if omitted) |
| `--dry-run` | Classify only, send nothing to the ESP32 |

Keys in the camera window: `c` classify and drive, `s` stop, `r` reset, `e` new empty reference picture, `q` quit.

The script waits for `Bin n done` from the ESP32 before it accepts the next item.
