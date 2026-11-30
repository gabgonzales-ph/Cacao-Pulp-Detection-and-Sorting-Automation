# Cacao Pulp Detection and Sorting Automation

A Raspberry Pi–based cacao pulp detection and sorting system using a USB webcam and a YOLOv8n TensorFlow Lite model. The system classifies cacao pulp as **good (accept)** or **reject**, controls a conveyor, cracker and dispenser through relays, and uses an SG90 servo arm to remove confirmed rejects from the belt.

A 16×2 I2C LCD displays the system status and detection counts.

## Features

- Real-time cacao pulp detection using a YOLOv8n TFLite model (threaded inference).
- Two-class classification:
  - **Good:** Opaque milky white or light off-white pulp.
  - **Reject:** Brown, grey, yellow-green, translucent, black-streaked, or moldy pulp.
- Tracker with confidence-weighted class voting. Once a pulp is confirmed its class is locked, so it is counted once and never re-classified.
- Automatic reject removal using an SG90 servo when a confirmed reject touches the trigger line.
- Optional belt-latency compensation (`BELT_SPEED_PX_S`).
- Relay-controlled conveyor, cracker, and dispenser.
- 16×2 I2C LCD status display.
- Start button and Safe Shutdown button.
- Emergency-stop button **and** latching enable switch (see [Stop inputs](#stop-inputs)).
- Camera dropout recovery.
- Automatic return to IDLE after 30 seconds without newly confirmed pulp during the belt stage.
- After a finished batch, the Idle screen shows the final count (`Last G:# R:#`) until the next Start.
- Start-up self-check and periodic `[HEALTH]` log lines, written to the console and `system.log`.

---

## Hardware

| Component | Details |
|---|---|
| Raspberry Pi 4B (4 GB) | Main controller |
| USB Webcam | Sonix Webcam, MJPG 640×480 at 30 FPS |
| 16×2 I2C LCD | PCF8574 backpack, address `0x27` |
| SG90 servo | Reject kicker arm |
| Relay module | 3 channels, active-LOW relay inputs |
| Conveyor motor | 12 V DC |
| Cracker motor | Relay-controlled |
| Dispenser motor | Relay-controlled |
| Start button | Momentary push button |
| Safe Shutdown button | Momentary push button |
| Emergency-stop button | Normally-open push button |
| Enable switch | Latching switch, normally open |

## GPIO Wiring

All GPIO numbers use **BCM numbering**.

| GPIO | Physical Pin | Function |
|---:|---:|---|
| GPIO 2 | 3 | I2C SDA → LCD |
| GPIO 3 | 5 | I2C SCL → LCD |
| GPIO 5 | 29 | Emergency-stop button → GND |
| GPIO 6 | 31 | Enable switch → GND |
| GPIO 12 | 32 | Servo signal (PWM) |
| GPIO 17 | 11 | Safe Shutdown button → GND |
| GPIO 23 | 16 | Conveyor relay IN (active LOW) |
| GPIO 24 | 18 | Cracker relay IN (active LOW) |
| GPIO 25 | 22 | Dispenser relay IN (active LOW) |
| GPIO 27 | 13 | Start button → GND |

> The authoritative pin numbers are defined in `components/buttons.py`, `components/estop.py`, `components/motors.py`, `components/rejector.py` and `components/lcd.py`. If you change a pin there, update this table.

### Button wiring

Connect one leg of each button to its assigned GPIO pin and the other leg to GND.

The application uses internal pull-up resistors. No external resistor or VCC connection is required for these button inputs. All inputs read HIGH when idle and LOW when pressed.

### Stop inputs

Two inputs are OR-combined. The system is **stopped** while either is active:

- **Emergency-stop button (GPIO5):** stopped while pressed.
- **Enable switch (GPIO6):** stopped while the switch is **released** (or its wire is broken). Engage the switch to run. If it is released at boot, the system starts in the stopped state.

While either input is active:

- **Only the dispenser and cracker relays turn off.** The conveyor keeps running, and detection and kicking continue.
- The dispenser countdown is frozen.
- Start cannot begin a new batch.
- The LCD shows `Emergency Stop`.

When both inputs are clear, the dispenser and cracker relays are restored for the current state.

### Servo power

- Power the SG90 from a separate buck converter adjusted to 5.0 V.
- Do not power the servo directly from the Raspberry Pi's 5 V rail.
- Connect the buck converter GND to Raspberry Pi GND.
- Check that the servo arm can move freely without touching the conveyor or frame.

### Relay wiring

- Relay inputs are active LOW.
- The relay logic side is powered from the Raspberry Pi 5 V rail.
- Motor power comes from the appropriate external motor supply.
- Verify relay contact wiring and motor supply ratings before operation.

**Safety note:** The stop function depends on software and is not a certified safety circuit. It switches off only the dispenser and cracker; **the conveyor keeps running**. The normally-open emergency-stop button cannot detect a broken wire (the enable switch does stop the system if its wire breaks). If the application crashes or hangs, relay behaviour depends on the last commanded state. For a proper emergency stop, install a suitably rated hardware circuit that physically interrupts motor and actuator power independently of the Raspberry Pi.

---

## Software Environment

The current Raspberry Pi environment uses:

- Raspberry Pi OS 64-bit (Debian Trixie)
- Python 3.13
- OpenCV
- NumPy
- RPi.GPIO
- RPLCD
- ai-edge-litert
- v4l-utils
- i2c-tools (used by the start-up LCD check)

The Python virtual environment is located at:

```text
~/cacao_pulp/venv313
```

## Raspberry Pi Setup

### 1. Enable I2C

Run:

```bash
sudo raspi-config
```

Go to:

**Interface Options → I2C → Enable**

Reboot:

```bash
sudo reboot
```

Verify the LCD address:

```bash
i2cdetect -y 1
```

The LCD should appear at address `0x27`.

### 2. Install system packages

```bash
sudo apt update
sudo apt upgrade -y
sudo apt install -y i2c-tools v4l-utils
```

### 3. Clone the repository

```bash
cd ~
git clone https://github.com/gabgonzales-ph/Cacao-Pulp-Detection-and-Sorting-Automation.git cacao_pulp
cd ~/cacao_pulp
```

### 4. Create the Python virtual environment

```bash
python3 -m venv ~/cacao_pulp/venv313 --system-site-packages
source ~/cacao_pulp/venv313/bin/activate
pip install --upgrade pip
pip install numpy opencv-python RPi.GPIO RPLCD ai-edge-litert
```

Verify the installations:

```bash
python -c "from ai_edge_litert.interpreter import Interpreter; print('TFLite OK')"
python -c "import RPi.GPIO; print('GPIO OK')"
python -c "import RPLCD; print('RPLCD OK')"
python -c "import cv2; print('OpenCV OK')"
```

### 5. Configure the Raspberry Pi boot settings

Enable I2C in:

```bash
sudo nano /boot/firmware/config.txt
```

Make sure this setting is present:

```ini
dtparam=i2c_arm=on
```

**Important: Do not enable this overlay:**

```ini
dtoverlay=gpio-shutdown,gpio_pin=17
```

GPIO17 is managed by the Python application for the Safe Shutdown button. The application handles the required 2-second button hold before initiating shutdown.

If the old overlay was previously added, remove it from `/boot/firmware/config.txt` and reboot.

### 6. Add the trained TFLite model

The script loads the model from:

```text
~/cacao_pulp/models/v8.tflite
```

This is set by `MODEL_PATH` in `main.py`. If you deploy a different model, change `MODEL_PATH` (or rename the file).

At start-up the script reads the model's input size and layout, and checks that the number of output classes matches `CLASSES` (`0 = good`, `1 = reject`). A mismatch is reported as a warning in the self-check. The camera detection crop is resized to the model input (416×416).

If the model file is missing or fails to load, **detection is disabled**: relays, buttons and the LCD still work, the camera is not opened, and no rejects are kicked. Check the self-check `Model` line and do not run automatic sorting without confirming that the intended model has loaded successfully.

### 7. Configure Safe Shutdown permissions

The system runs under the `cacaoadmin` service account. The application needs permission to execute:

```bash
sudo -n shutdown -h now
```

Configure a narrowly scoped sudoers rule for the service account using `visudo`. Do not grant unrestricted sudo access merely to enable shutdown.

### 8. Install the systemd service

Create the service file:

```bash
sudo nano /etc/systemd/system/cacao-sorter.service
```

Example configuration:

```ini
[Unit]
Description=Cacao Pulp Sorting System
After=multi-user.target

[Service]
Type=simple
User=cacaoadmin
WorkingDirectory=/home/cacaoadmin/cacao_pulp
ExecStartPre=/bin/sleep 8
ExecStart=/home/cacaoadmin/cacao_pulp/venv313/bin/python /home/cacaoadmin/cacao_pulp/main.py
ExecStop=/bin/sh -c 'pinctrl set 23 op dh'
Restart=on-failure
RestartSec=5
KillSignal=SIGTERM
TimeoutStopSec=15

[Install]
WantedBy=multi-user.target
```

Make sure the repository, virtual environment, model path, and permissions match the actual installation.

The application handles `SIGTERM` (sent by systemd) by leaving the main loop, switching all relays off and releasing the GPIO.

Reload systemd and enable the service:

```bash
sudo systemctl daemon-reload
sudo systemctl enable cacao-sorter.service
sudo systemctl start cacao-sorter.service
```

Check its status:

```bash
sudo systemctl status cacao-sorter.service --no-pager
```

View service logs:

```bash
sudo journalctl -u cacao-sorter.service -f
```

---

## Operating Logic

The main operating sequence is:

```text
IDLE --Start--> FEEDING <--Start--> SORTING --> IDLE
```

| State | Relays | LCD | Notes |
|---|---|---|---|
| IDLE | All off | `System Ready` / `Press Start` | Waiting for Start. Hold Shutdown 2 s to power off the Pi. After a batch that ended normally (belt empty), line 1 shows `Last G:n R:n` instead of `System Ready` until the next Start. |
| FEEDING | Cracker + dispenser + conveyor on | `Feeding` / `G:n R:n` | Detection active. Start switches to SORTING. |
| SORTING, stage 1 (DISPENSE) | Dispenser + conveyor on, cracker off | `Sorting` / `G:n R:n` | Runs for `DISPENSER_SEC`. |
| SORTING, stage 2 (BELT) | Conveyor only | `Sorting` / `G:n R:n` | Runs until no newly confirmed pulp for `EMPTY_WINDOW_SEC`, then IDLE. |

Pressing **Start** during either SORTING stage returns to FEEDING: all three relays turn on and both SORTING timers are reset. Press Start again to return to SORTING, which restarts both timers. Detection and good/reject counts continue across these switches.

Pressing the **Shutdown button** (a plain press, acted on at release) during FEEDING or SORTING aborts the batch: all relays turn off, pending kicks are cleared, timers and counts are reset, and the system returns to IDLE. In IDLE, **holding Shutdown for 2 seconds** cleanly shuts down the Pi. A press that began during a batch never counts toward the hold.

### Dispense stage

- The dispenser and conveyor run for `DISPENSER_SEC` (currently `120.0` seconds).
- The countdown is frozen while a stop input is active or the camera is paused.
- When it finishes, the dispenser turns off and the belt stage begins.

### Belt and sorting stage

- The conveyor transports pulp through the camera detection area.
- Confirmed detections update the good and reject counts.
- Confirmed rejects activate the servo kicker.
- Pending or unconfirmed detections do not reset the empty-window timer.

### 30-second empty-window behavior

```python
EMPTY_WINDOW_SEC = 30.0
```

- The timer starts when the dispenser turns off, so it never runs while the dispenser is on.
- Each newly confirmed good or reject count resets the timer.
- Yellow (pending) detections do not reset the timer.
- If no new confirmed pulp is detected for 30 seconds, the system turns off all outputs and returns to IDLE.
- `BELT_SEC` (currently `160.0` seconds) is a fixed-timer fallback used **only** when there is no camera/model. It is not the normal belt-stage limit.

### Detection and tracking

- Only pulp inside the detection zone is detected. The zone is a crop of `CROP_W × CROP_H` = `416 × 470` base pixels (640×480 units) anchored to the top edge of the frame, and is resized to the model input.
- A pulp's class is decided by confidence-weighted voting over its first frames (`CONFIRM_FRAMES = 3`) and is confirmed once it has been seen that many times and one class holds at least `CLASS_AGREE` (`0.25`) of the votes. With only two classes the leading class always holds at least 0.5 of the votes, so at `0.25` the agreement check never blocks confirmation; raise `CLASS_AGREE` (for example to `0.65`) if you want a pulp to stay pending until the model is consistent.
- After confirmation the class never changes. The track survives short dropouts (`CONFIRMED_MAX_MISSED = 6` frames) so a pulp is not counted twice, and extra boxes on a confirmed pulp are ignored.
- A confirmed reject triggers the servo once its box touches the trigger line (`TRIGGER_LINE_OFFSET = 465` px from the top of the zone).
- Detection settings: `CONF_THRESHOLD = 0.25`, `NMS_THRESHOLD = 0.4`, `NUM_THREADS = 3`. Unconfirmed tracks survive `MAX_MISSED = 4` frames without a match.

### Latency compensation and kick delay

Inference takes roughly 0.1–0.5 s, so a detection shows where the pulp *was* when its frame was captured. If `BELT_SPEED_PX_S` is set, boxes and the trigger line are shifted by `speed × age` so rejects are kicked on time. Measure it by timing one pulp across the detection zone: `speed = CROP_H / seconds`.

```bash
BELT_SPEED=120 python main.py
```

The default is `0` (off). `KICK_DELAY_SEC` is also still `0.0`; set it from the camera-to-kicker distance divided by belt speed. Both are reported as INFO in the logs until configured.

### Camera recovery

| Setting | Value | Behavior |
|---|---:|---|
| `CAM_PAUSE_SEC` | 0.5 s | No frame for this long: belt stops, LCD shows `Camera problem` / `Belt paused`. |
| `CAM_REOPEN_SEC` | 2.0 s | The webcam is closed and reopened, then again every 4 s. |
| `CAM_ABORT_SEC` | 15.0 s | Batch aborted, back to IDLE with `Camera Error` on the LCD. |

- During the DISPENSE stage the countdown pauses, so no dispenser time is lost.
- During the BELT stage the empty window restarts at a full 30 seconds after recovery.
- Tracks are not advanced across the pause.

The webcam is also looked up by its `/dev/v4l/by-id/...` path when reopening; check `CAM_BY_ID` in `main.py` if you change the camera.

---

## Logging and Self-Check

### Log files

| File | Contents |
|---|---|
| `system.log` | Everything: state changes, button presses, stop-input changes, relay commands, camera events, confirmations, kicks, batch summaries, health lines. Rotates at 2 MB, 5 backups. |
| `error.log` | Warnings and errors only (appended). |

The console shows the same messages at INFO level. Set `VERBOSE=1` to also show debug lines (per-inference detections, per-second FPS, camera control values) on the console; the file always keeps them.

### Start-up self-check

A short table is printed to the console and `system.log` at boot (it is **not** shown on the LCD):

| Item | What is checked |
|---|---|
| LCD | Initialised, and the address responds on I2C. |
| Buttons | Start and Shutdown pins read HIGH (not held, shorted or miswired). |
| Cracker, Dispenser, Conveyor | Relay setup ran and the relays were commanded OFF. |
| Servo | Servo setup ran (GPIO12). |
| Model | File found, loaded, input size and class count correct. |
| Camera | Opens, delivers frames, resolution, read rate and brightness (and any camera controls that failed to apply). |

Statuses are `OK` and `FAIL`. A FAIL does not stop boot (except a failed hardware init, which shows `Init Failed` on the LCD); it only reports which part is not working.

**Limits:** relays and the servo have no feedback line, so the log shows the *commanded* state, not a measured one. Confirm relays by their LEDs and the servo by eye. The self-check never switches a relay or moves the servo.

### Health line

While running, a `[HEALTH]` line is logged every 10 s (every 60 s in IDLE; set `HEALTH_INTERVAL` to change the running interval). It reports state, stop inputs, camera, loop FPS, inference thread and speed, LCD, commanded relay states (C = conveyor, K = cracker, D = dispenser), good/reject counts, kicks, CPU temperature and power status. Rate-limited warnings are logged for a dead or stalled inference thread, low FPS, high CPU temperature (≥ 75 °C) and under-voltage or throttling.

---

## Servo Rejector

The SG90 servo is controlled through GPIO12.

Current intended servo settings (defined in `components/rejector.py`):

| Setting | Value |
|---|---:|
| Rest angle | 90° |
| Kick angle | 0° |
| Movement time | 0.20 seconds |
| Hold time | 0.15 seconds |

The servo moves from its 90° rest position to 0° to kick a reject, then returns to 90°. Kicks are queued and fired in order by a worker thread, so they never block detection.

Test the servo with the conveyor and other machinery disconnected before normal operation. Confirm that the arm does not collide with the belt or frame.

---

## Running Manually

Stop the systemd service first to avoid sharing the camera and GPIO resources:

```bash
sudo systemctl stop cacao-sorter.service
```

Activate the environment:

```bash
cd ~/cacao_pulp
source venv313/bin/activate
```

Run:

```bash
python main.py
```

Optional environment variables:

| Variable | Effect |
|---|---|
| `SHOW_PREVIEW=1` | Show the live camera preview with boxes, the detection zone (cyan) and the trigger line (white). Needs a display or VNC session. |
| `VERBOSE=1` | Show debug log lines on the console. |
| `DEBUG_SCORES=1` | Print the best raw model score about once a second (even below the threshold) and save `debug_crop.jpg`, the exact image fed to the model, every 5 s. |
| `BELT_SPEED=<px/s>` | Belt speed for latency compensation. |
| `HEALTH_INTERVAL=<s>` | Seconds between health lines while running. |

Example:

```bash
SHOW_PREVIEW=1 VERBOSE=1 python main.py
```

Press **Q** in the preview window or **Ctrl+C** in the terminal to stop the application.

Restart the service when finished:

```bash
sudo systemctl start cacao-sorter.service
```

---

## Pin State Check

Use `pinctrl` to inspect the configured GPIO pins:

```bash
pinctrl get 2
pinctrl get 3
pinctrl get 5
pinctrl get 6
pinctrl get 12
pinctrl get 17
pinctrl get 23
pinctrl get 24
pinctrl get 25
pinctrl get 27
```

---

## Troubleshooting

Check `system.log` first; it records the self-check and every state change.

| Symptom | Possible fix |
|---|---|
| LCD shows "Init Failed" | Check `~/cacao_pulp/error.log` and the self-check in `system.log`, I2C configuration, and LCD wiring. |
| LCD blank or address `0x27` missing | Run `i2cdetect -y 1`; check SDA, SCL, VCC, and GND. The sorter still runs without the LCD. |
| LCD shows "Emergency Stop" at boot or can't start | The enable switch (GPIO6) is released or its wire is broken, or the e-stop button (GPIO5) is pressed. Engage the switch and release the button. |
| Start does nothing | A stop input is active (check the LCD and the `[BUTTON]` / `[ESTOP]` log lines). |
| LCD shows "Camera problem" | Camera stopped delivering frames. Check the USB cable and port; the system retries and aborts after 15 s. |
| LCD shows "Camera Error" on the idle screen | The last batch was aborted because the camera did not recover. Check the camera and restart the batch. |
| LCD shows `Last G:# R:#` on the idle screen | Normal: the last batch finished (belt empty) with that many confirmed good and reject pulp. It clears when you press Start. It is not shown after a Shutdown-button abort or a camera abort. |
| Could not open webcam | Stop the service and check `sudo lsof /dev/video0`. Confirm `DEVICE_INDEX` in `webcam_config.py`. |
| Camera works manually but not at boot | Increase `ExecStartPre` delay and reload systemd. |
| Conveyor does not turn on | Check relay wiring, motor supply, and active-LOW configuration in `components/motors.py`. |
| Cracker or dispenser does not operate | Check GPIO24/GPIO25 wiring, relay configuration, and motor power. They are also off while a stop input is active. |
| Servo does not kick correctly | Check GPIO12, separate 5 V supply, common GND, and mechanical clearance. Check that the belt speed / `KICK_DELAY_SEC` are set. |
| Rejects are kicked late or early | Set `BELT_SPEED` and `KICK_DELAY_SEC`; check `TRIGGER_LINE_OFFSET`. |
| Safe Shutdown button does nothing | Check GPIO17 wiring, the 2-second hold in IDLE, and sudoers permission. Confirm the GPIO17 shutdown overlay is not enabled. During a batch the button aborts to IDLE instead. |
| Model fails to load / no detection | Check `MODEL_PATH`, model filename, virtual environment, and LiteRT installation. The self-check shows `Model` and/or `Camera` as FAIL and the log states "DETECTION IS OFF". |
| Detection is inaccurate | Verify the loaded model, the camera crop, lighting, and confidence threshold. Use `DEBUG_SCORES=1` to see raw scores and the exact model input image. |
| Script exits immediately | Inspect `~/cacao_pulp/error.log`, `system.log` and `sudo journalctl -u cacao-sorter.service`. |
| System returns to IDLE unexpectedly | Check confirmed detection counts, the 30-second empty-window timer, camera recovery, and the Shutdown button (a press during a batch aborts it). |
| `[HEALTH]` warns about CPU temperature or power | Improve cooling or use a better power supply; under-voltage can cause camera dropouts. |

---

## Model and Dataset

The script currently loads **`models/v8.tflite`**.

The training dataset uses two classes:

| Class ID | Class |
|---:|---|
| 0 | Good |
| 1 | Reject |

The class order must match `CLASSES` in `main.py`.

### V3 reference results

The following were recorded for the earlier **V3** model. Dataset and metrics for V8 have not been added here yet.

- 1,003 images total.
- 751 training images.
- 252 validation images.
- 416×416 training images.
- Additional empty-belt background images.

| Metric | Result |
|---|---:|
| mAP50 | 0.993 |
| mAP50-95 | 0.826 |
| Good precision | 0.953 |
| Good recall | 1.000 |
| Reject precision | 0.986 |
| Reject recall | 0.955 |

These are dataset validation results, not guaranteed real-world sorting accuracy. The validation set is not an independent production test set, and live conveyor performance still needs to be measured.

---

## Project Status and Testing

The latest software changes (V8 model, enable switch, new logging and self-check, updated state machine) still require hardware testing.

Before production operation, verify:

- [ ] The intended model (`v8.tflite`) loads on startup and the self-check shows `Model` OK.
- [ ] Camera crop and model input are configured correctly.
- [ ] Conveyor, cracker, and dispenser relays operate correctly.
- [ ] Servo returns to its 90° rest position.
- [ ] `BELT_SPEED` and `KICK_DELAY_SEC` are measured and set.
- [ ] Confirmed good and reject detections update the counts correctly.
- [ ] Pending detections do not reset the 30-second timer.
- [ ] Confirmed detections reset the timer.
- [ ] The system returns to IDLE after 30 seconds without confirmed pulp.
- [ ] Start during SORTING returns to FEEDING, and the next Start restarts both timers.
- [ ] Camera recovery restarts the full 30-second window and does not lose dispenser time.
- [ ] Camera/model-unavailable fallback timeout works.
- [ ] Shutdown button aborts a batch when pressed during FEEDING/SORTING.
- [ ] Safe Shutdown works with a 2-second hold in IDLE.
- [ ] Emergency-stop button and enable switch each turn off only the dispenser and cracker, freeze the countdown, and block Start, in every operating state.
- [ ] All relays turn off during shutdown and error handling.

**Do not treat the system as production-ready until the latest software changes have been tested on the actual hardware.**

---

## Repository

GitHub:

https://github.com/gabgonzales-ph/Cacao-Pulp-Detection-and-Sorting-Automation/