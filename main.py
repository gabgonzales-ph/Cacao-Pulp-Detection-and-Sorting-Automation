#main.py // do not remove this comment
# Cacao pulp sorter: main pipeline.
# Detection settings and flow taken from the coffee-bean project (centre-crop
# detection zone, tracker with class lock, trigger line, camera-failure
# recovery, threaded inference, clean shutdown on SIGTERM), wired to the cacao
# hardware: 3 relays (conveyor, cracker, dispenser), servo kicker, 16x2 LCD, Start button.
#
#   IDLE --Start--> FEEDING <--> SORTING --> IDLE
#
#   IDLE      all relays off. LCD: "System Ready / Press Start".
#   FEEDING   cracker + dispenser + conveyor on, detection active.
#             LCD: "Feeding" + counts. Start = switch to SORTING.
#   SORTING   cracker off. Two stages:
#               1) DISPENSE: dispenser + conveyor run DISPENSER_SEC
#               2) BELT: dispenser off, conveyor runs alone until the camera
#                  sees no newly CONFIRMED pulp for EMPTY_WINDOW_SEC (then IDLE).
#                  Without a camera/model it falls back to a fixed BELT_SEC.
#             LCD: "Sorting" + counts.
#             Start during either SORTING stage switches back to FEEDING:
#             all three relays turn on and the SORTING timers are reset.
#             Press Start again to return to SORTING, restarting both timers.
#             Detection and batch counts continue across these mode switches.
#             When the conveyor timer finishes, the process returns to IDLE.
#   The empty window only starts when the dispenser turns off, so it is never
#   running while the dispenser is on.
#
# Camera dropout: the belt pauses and the LCD shows "Camera problem" over the
# Feeding/Sorting text. DISPENSE stage: countdown pauses, no time lost.
# BELT stage: the empty window restarts at full EMPTY_WINDOW_SEC on recovery.
#
# Stop inputs (components/estop.py), OR-combined:
#   - Emergency stop BUTTON, GPIO5: stop while pressed.
#   - ENABLE SWITCH, GPIO6 (latching, normally open): stop while RELEASED (or
#     if its wire is broken). Engage it to run. Released at boot = stopped.
# While EITHER is active ONLY the dispenser and cracker relays turn off. The
# conveyor keeps running and detection/kicking carry on. While stopped the
# dispenser countdown is frozen, Start cannot begin a new batch, and the LCD
# shows "Emergency Stop" for either input. When BOTH are
# clear the dispenser/cracker relays are restored for the current state.
#
# The Shutdown button (GPIO17) is read in components/buttons.py (the kernel
# gpio-shutdown overlay must be removed from config.txt):
#   FEEDING / SORTING (any sub-state, camera dropout, stop active):
#       a plain press, acted on at RELEASE, aborts the batch -> IDLE
#       (relays off, kicks cleared, timers and G/R counts reset)
#   IDLE: hold 2 s -> clean shutdown of the Pi. A press that began during a
#       batch never counts toward the hold.
#
# Tracker decision stability: a pulp's class is decided by confidence-weighted
# voting over its first frames and only confirmed once one class holds
# CLASS_AGREE of the votes. After confirmation the class never changes, the
# track survives longer dropouts (no respawn / double count), and extra boxes
# landing on a confirmed pulp are ignored.
#
# Latency compensation: inference takes ~0.1-0.5 s, so a detection describes where
# the pulp WAS when its frame was captured. Each frame is time-stamped; boxes are
# moved forward by BELT_SPEED_PX_S x age (for drawing and for the trigger line) and
# tracks are advanced between detections so matching still works on a moving belt.
# BELT_SPEED_PX_S = 0 turns this off.
#
# System logging and self-check (added):
#   - Every message goes to the console AND to system.log (rotating, 2 MB x 5,
#     next to main.py). Warnings/errors are also appended to error.log as before.
#     VERBOSE=1 shows debug lines (per-inference detections, per-second FPS,
#     camera control values) on the console too; the file always keeps them.
#   - At start-up a SELF-CHECK table is printed: LCD, buttons, stop inputs,
#     relays, servo, model, camera, camera controls, a timed test inference,
#     config sanity, CPU temperature / power, disk, shutdown permission.
#     Statuses: OK / WARN / FAIL / SKIP / INFO. A FAIL does not stop boot; it
#     is reported so you can see exactly which part is not working.
#   - While running, a [HEALTH] line is printed every HEALTH_INTERVAL_SEC
#     (every HEALTH_IDLE_INTERVAL_SEC in IDLE) with state, stop inputs, camera,
#     inference thread, LCD, commanded relay states, counts and CPU/power, plus
#     rate-limited warnings (inference stalled, low FPS, hot, under-voltage).
#   - State changes, button presses, stop-input changes, relay changes, camera
#     dropouts, confirmations, kicks and a per-batch summary are all logged.
#   LIMITS: relays and the servo have no feedback line, so the log shows the
#   state that was COMMANDED, not a measured one. The self-check never switches
#   a relay or moves the servo.

import logging
import os
import queue
import shutil
import signal
import subprocess
import sys
import threading
import time
from logging.handlers import RotatingFileHandler

HERE = os.path.dirname(os.path.abspath(__file__))
ERROR_LOG = os.path.join(HERE, "error.log")
SYSTEM_LOG = os.path.join(HERE, "system.log")

# ─── Logging / health settings ───────────────────────────────────────────────
HEALTH_INTERVAL_SEC = float(os.environ.get("HEALTH_INTERVAL", "10"))   # while FEEDING/SORTING
HEALTH_IDLE_INTERVAL_SEC = 60.0     # while IDLE
VERBOSE = os.environ.get("VERBOSE", "0") == "1"
INF_WARN_MS = 250.0         # self-check: slower than this per frame is flagged
INF_STALE_SEC = 5.0         # running: no finished inference this long = warning
LOW_FPS_WARN = 5.0          # running: main-loop FPS below this = warning
TEMP_WARN_C = 75.0          # Pi 4 starts throttling near 80 C

syslog = logging.getLogger("cacao")
syslog.setLevel(logging.DEBUG)
syslog.propagate = False
_console = logging.StreamHandler(sys.stdout)
_console.setLevel(logging.DEBUG if VERBOSE else logging.INFO)
_console.setFormatter(logging.Formatter("%(asctime)s %(levelname)-7s %(message)s", "%H:%M:%S"))
syslog.addHandler(_console)
try:
    _file = RotatingFileHandler(SYSTEM_LOG, maxBytes=2_000_000, backupCount=5, encoding="utf-8")
    _file.setLevel(logging.DEBUG)
    _file.setFormatter(logging.Formatter("%(asctime)s %(levelname)-7s %(message)s",
                                         "%Y-%m-%d %H:%M:%S"))
    syslog.addHandler(_file)
except Exception as _e:
    print(f"[WARN] cannot open {SYSTEM_LOG}: {_e!r} - logging to console only")


def log_error(msg, level=logging.ERROR):
    """Log to console + system.log, and append to error.log (as before)."""
    syslog.log(level, msg)
    try:
        with open(ERROR_LOG, "a") as f:
            f.write(f"{time.ctime()}: {msg}\n")
    except Exception:
        pass


_last_warn = {}


def warn_limited(key, msg, interval=30.0, level=logging.WARNING):
    """Log a repeating condition at most once per `interval` seconds."""
    t = time.time()
    if t - _last_warn.get(key, 0.0) >= interval:
        _last_warn[key] = t
        syslog.log(level, msg)


def _excepthook(exc_type, exc, tb):
    """Uncaught exception: log the traceback and force the relays off."""
    syslog.critical("UNCAUGHT EXCEPTION - switching relays off", exc_info=(exc_type, exc, tb))
    try:
        fn = globals().get("_all_off")
        if fn:
            fn()
    except Exception:
        pass
    try:
        with open(ERROR_LOG, "a") as f:
            f.write(f"{time.ctime()}: UNCAUGHT EXCEPTION {exc_type.__name__}: {exc}\n")
    except Exception:
        pass


sys.excepthook = _excepthook


def _thread_excepthook(args):
    syslog.error("Thread %s crashed: %r", getattr(args.thread, "name", "?"), args.exc_value,
                 exc_info=(args.exc_type, args.exc_value, args.exc_traceback))


threading.excepthook = _thread_excepthook

import cv2
import numpy as np

from webcam_config import (DEVICE_INDEX, RESOLUTION, FRAMERATE,
                           CAMERA_CONTROLS, INITIAL_WAIT, LOCK_WAIT)
from components.buttons import (setup_buttons, start_pressed, shutdown_event,
                                cleanup_buttons)
from components.estop import setup_estop, estop_active, estop_cause
from components.motors import (setup_motors, all_on as _all_on, all_off as _all_off,
                               motors_on as _motors_on, cracker_off as _cracker_off,
                               dispenser_on as _dispenser_on, cleanup_motors)
try:
    from components.motors import dispenser_off as _dispenser_off
except ImportError:
    _dispenser_off = None
from components.rejector import (setup_rejector, schedule_kick,
                                 clear_pending, cleanup_rejector)
from components.lcd import setup_lcd, lcd_show as _lcd_show, lcd_clear as _lcd_clear

# Pin numbers / constants used only by the self-check (fallbacks = documented values).
try:
    from components.buttons import START_BUTTON_PIN, SHUTDOWN_BUTTON_PIN
except ImportError:
    START_BUTTON_PIN, SHUTDOWN_BUTTON_PIN = 27, 17
try:
    from components.estop import (ESTOP_PIN, ENABLE_PIN, ESTOP_NORMALLY_CLOSED,
                                  ENABLE_STOP_LEVEL)
except ImportError:
    ESTOP_PIN, ENABLE_PIN, ESTOP_NORMALLY_CLOSED, ENABLE_STOP_LEVEL = 5, 6, False, 1
try:
    from components.lcd import LCD_ADDRESS
except ImportError:
    LCD_ADDRESS = 0x27

# ─── Relay wrappers: same behaviour, plus a log line whenever a relay changes ─
# The state recorded here is the COMMANDED state (the relays give no feedback).
relay_state = {"conveyor": None, "cracker": None, "dispenser": None}   # None = not set yet


def _set_relays(**kw):
    changed = []
    for k, v in kw.items():
        if relay_state[k] != v:
            relay_state[k] = v
            changed.append(f"{k} {'ON' if v else 'OFF'}")
    if changed:
        syslog.info("[RELAY] commanded: %s", ", ".join(changed))


def all_on():
    _all_on()
    _set_relays(conveyor=True, cracker=True, dispenser=True)


def all_off():
    _all_off()
    _set_relays(conveyor=False, cracker=False, dispenser=False)


def motors_on():                     # conveyor only
    _motors_on()
    _set_relays(conveyor=True)


def cracker_off():
    _cracker_off()
    _set_relays(cracker=False)


def dispenser_on():
    _dispenser_on()
    _set_relays(dispenser=True)


def dispenser_off():
    if _dispenser_off is not None:
        _dispenser_off()
        _set_relays(dispenser=False)
    else:
        # Fallback if motors.py has no per-relay dispenser_off:
        # everything off, then conveyor back on.
        all_off()
        motors_on()


motors_off = all_off

# ─── Debug / Display Toggle ──────────────────────────────────────────────────
# SHOW_PREVIEW=1 when running manually with a display. Leave unset under systemd.
SHOW_PREVIEW = os.environ.get("SHOW_PREVIEW", "0") == "1"
PREVIEW_WIDTH = 640        # preview window width; the frame is shrunk to this for display only
# DEBUG_SCORES=1 prints the best raw model score about once a second, even when it is
# below CONF_THRESHOLD, so you can tell "model sees nothing" from "threshold too high".
DEBUG_SCORES = os.environ.get("DEBUG_SCORES", "0") == "1"

# ─── Model / detection settings (same values as the coffee project) ──────────
MODEL_PATH     = os.path.join(HERE, "models", "v5.tflite")
CLASSES        = {0: "good", 1: "reject"}      # same order as training data.yaml
REJECT_CLASS   = 1
CONF_THRESHOLD = 0.5       # minimum model confidence (0-1) to count a detection; tune on the belt
NMS_THRESHOLD  = 0.4
NUM_THREADS    = 3

CONFIRM_FRAMES = 1        # frames a pulp must be seen before it is counted
CLASS_AGREE    = 0.65       # winning class needs this share of the confidence-weighted votes to confirm
PROXIMITY_PX   = 80        # max centre distance to match a detection to a track
MAX_MISSED     = 4         # frames an UNCONFIRMED track survives with no match
CONFIRMED_MAX_MISSED = 6  # frames a CONFIRMED track survives (prevents respawn with a new class)
GHOST_IOU      = 0.15      # unmatched box overlapping a confirmed pulp by this much is a duplicate
COLOR_PENDING = (0, 255, 255)
COLOR_GOOD    = (0, 255, 0)
COLOR_REJECT  = (0, 0, 255)

LCD_INTERVAL = 0.25        # seconds between LCD refreshes (I2C writes are slow)

# ─── Detection zone (centre crop) ────────────────────────────────────────────
# The V2 model was trained on 416x416 centre crops of the 640x480 frame. Keep these
# equal to CROP_SIZE / CROP_OFFSET in capture.py. Only pulp inside this box is
# detected, so the belt must pass through it. Drawn in cyan with SHOW_PREVIEW=1.
CROP_W, CROP_H = 416, 470
CROP_OFFSET    = (0, -240)    # large negative dy = clamped to the top edge (y0 = 0)
# These are in BASE_RESOLUTION pixels (640x480). At a higher capture resolution
# the box, offset and trigger line are scaled up (width / BASE_W), so the same
# view of the belt is used; the crop is resized to the model's 416x416 input.
# The tracker, PROXIMITY_PX and TRIGGER_LINE_OFFSET all stay in base units.
BASE_W, BASE_H = 640, 480   # the resolution the model's 416x416 box was defined at

# ─── Reject trigger line ─────────────────────────────────────────────────────
# A confirmed reject triggers the kicker once its box touches this horizontal
# line. 0 = top edge of the zone; raise to move it down (pixels). Drawn white.
TRIGGER_LINE_OFFSET = 465

# ─── Batch settings ──────────────────────────────────────────────────────────
DISPENSER_SEC  = 120.0     # SORTING stage 1: dispenser + conveyor run this long
BELT_SEC       = 160.0     # SORTING stage 2 fallback ONLY when there is no camera/model
EMPTY_WINDOW_SEC = 20.0    # SORTING stage 2: no new confirmed pulp this long -> belt stops, IDLE
KICK_DELAY_SEC = 0.0       # TODO: camera-to-kicker distance / belt speed
# Belt speed in BASE pixels per second (640x480 units), +y = pulp moves DOWN the image,
# negative = up. Measure: time one pulp across the cyan zone, speed = CROP_H / seconds.
# Override without editing: BELT_SPEED=120 python main.py. 0 = no lag compensation.
BELT_SPEED_PX_S = float(os.environ.get("BELT_SPEED", "0"))
MAX_LAG_SEC     = 1.0      # never extrapolate further than this (stale detections)

# ─── Camera failure handling (same as coffee) ────────────────────────────────
CAM_PAUSE_SEC  = 0.5       # no frame this long -> stop the belt
CAM_REOPEN_SEC = 2.0       # then close/reopen the webcam (again every 4 s)
CAM_ABORT_SEC  = 15.0      # give up, back to IDLE with "Camera Error"
CAM_BY_ID = "/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._Webcam_Webcam-video-index0"


# ─── Self-check registry and small system probes ─────────────────────────────
checks = []                 # (status, name, detail); status: OK WARN FAIL SKIP INFO
_TAG = {"OK": " OK ", "WARN": "WARN", "FAIL": "FAIL", "SKIP": "SKIP", "INFO": "INFO"}
_LVL = {"OK": logging.INFO, "INFO": logging.INFO, "SKIP": logging.INFO,
        "WARN": logging.WARNING, "FAIL": logging.ERROR}


def check(status, name, detail=""):
    checks.append((status, name, detail))


def selfcheck_counts():
    return (sum(1 for c in checks if c[0] == "OK"),
            sum(1 for c in checks if c[0] == "WARN"),
            sum(1 for c in checks if c[0] == "FAIL"))


def print_selfcheck():
    syslog.info("=" * 70)
    syslog.info("SYSTEM SELF-CHECK")
    syslog.info("-" * 70)
    for status, name, detail in checks:
        syslog.log(_LVL[status], "[%s] %-16s %s", _TAG[status], name, detail)
    n_ok, n_warn, n_fail = selfcheck_counts()
    syslog.info("-" * 70)
    syslog.info("RESULT: %d OK, %d WARN, %d FAIL", n_ok, n_warn, n_fail)
    syslog.info("=" * 70)


def init_component(name, fn, detail_ok):
    """Run a setup function; record OK, or FAIL and re-raise (same as before:
    a hardware init failure still stops start-up with 'Init Failed')."""
    try:
        fn()
        check("OK", name, detail_ok)
    except Exception as e:
        check("FAIL", name, f"init error: {e!r}")
        raise


def read_pin(pin):
    try:
        import RPi.GPIO as GPIO
        return int(GPIO.input(pin))
    except Exception:
        return None


def i2c_probe(addr):
    """True/False if i2cdetect sees the address, None if it cannot be probed."""
    try:
        r = subprocess.run(["i2cdetect", "-y", "1", hex(addr), hex(addr)],
                           capture_output=True, text=True, timeout=3)
    except Exception:
        return None
    if r.returncode != 0:
        return None
    want = f"{addr:02x}"
    for line in r.stdout.splitlines():
        toks = line.split()
        if toks and toks[0].endswith(":"):
            if any(t == want or t == "UU" for t in toks[1:]):
                return True
    return False


def cpu_temp_c():
    try:
        with open("/sys/class/thermal/thermal_zone0/temp") as f:
            return int(f.read().strip()) / 1000.0
    except Exception:
        return None


def throttle_flags():
    """(active_now, happened_since_boot) as lists of names, or None if unavailable."""
    try:
        r = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True,
                           text=True, timeout=2)
        val = int(r.stdout.strip().split("=")[1], 16)
    except Exception:
        return None
    names = {0: "under-voltage", 1: "freq-capped", 2: "throttled", 3: "temp-limit"}
    now = [n for b, n in names.items() if val & (1 << b)]
    past = [n for b, n in names.items() if val & (1 << (b + 16))]
    return now, past


def gpio_shutdown_overlay_present():
    for p in ("/boot/firmware/config.txt", "/boot/config.txt"):
        if os.path.exists(p):
            try:
                with open(p) as f:
                    for line in f:
                        if line.strip().startswith("dtoverlay=gpio-shutdown"):
                            return True
            except Exception:
                return None
            return False
    return None


def shutdown_permission():
    """True/False/None: can this process run 'sudo -n shutdown'? (not executed)"""
    try:
        if os.geteuid() == 0:
            return True
        r = subprocess.run(["sudo", "-n", "-l"], capture_output=True, text=True, timeout=3)
        if r.returncode != 0:
            return False
        return "shutdown" in r.stdout or "NOPASSWD: ALL" in r.stdout
    except Exception:
        return None


# ─── Init ────────────────────────────────────────────────────────────────────
stop_event = threading.Event()


def _handle_shutdown_signal(signum, frame):
    # systemd sends SIGTERM; make the main loop exit so cleanup actually runs.
    syslog.warning("[SIGNAL] Received signal %s - requesting clean shutdown", signum)
    stop_event.set()


signal.signal(signal.SIGTERM, _handle_shutdown_signal)
signal.signal(signal.SIGINT, _handle_shutdown_signal)

lcd_ok = False
lcd_err = None
lcd_errors = 0              # consecutive LCD write errors
interpreter = None          # None = no-model fallback
cap = None
img_w = img_h = 416
channels_first = False
selftest_frame = None       # a real camera frame kept for the start-up inference test
t_boot = time.time()


def lcd_show(*args):
    """LCD write that can never crash the sorter (I2C errors are logged instead)."""
    global lcd_errors
    if not lcd_ok:
        return
    try:
        _lcd_show(*args)
        lcd_errors = 0
    except Exception as e:
        lcd_errors += 1
        warn_limited("lcd", f"[LCD] write failed ({e!r}) - display may be disconnected; "
                            f"the sorter keeps running", 60.0)


def lcd_clear():
    global lcd_errors
    if not lcd_ok:
        return
    try:
        _lcd_clear()
        lcd_errors = 0
    except Exception as e:
        lcd_errors += 1
        warn_limited("lcd", f"[LCD] clear failed ({e!r})", 60.0)


syslog.info("=" * 70)
syslog.info("Cacao pulp sorter starting (pid %d, user %s)", os.getpid(), os.environ.get("USER", "?"))
syslog.info("Model %s | crop %dx%d | conf %.2f nms %.2f | confirm %d frames agree %.2f",
            MODEL_PATH, CROP_W, CROP_H, CONF_THRESHOLD, NMS_THRESHOLD, CONFIRM_FRAMES, CLASS_AGREE)
syslog.info("Dispenser %.0f s | empty window %.0f s | kick delay %.2f s | belt %.0f px/s | log %s",
            DISPENSER_SEC, EMPTY_WINDOW_SEC, KICK_DELAY_SEC, BELT_SPEED_PX_S, SYSTEM_LOG)

try:
    try:
        setup_lcd()
        lcd_ok = True
        lcd_show("Booting...")
    except Exception as e:
        lcd_err = repr(e)
        log_error(f"[WARN] LCD init failed: {e!r}", logging.WARNING)

    init_component("Buttons", setup_buttons,
                   f"Start GPIO{START_BUTTON_PIN} and Shutdown GPIO{SHUTDOWN_BUTTON_PIN} configured")
    init_component("Stop inputs", setup_estop,
                   f"e-stop button GPIO{ESTOP_PIN} and enable switch GPIO{ENABLE_PIN} configured")

    def _init_relays():
        setup_motors()
        all_off()
    init_component("Relays", _init_relays,
                   "3 relays commanded OFF (GPIO23/24/25, active-LOW); no feedback - "
                   "confirm with the relay LEDs")
    init_component("Servo kicker", setup_rejector,
                   "initialized on GPIO12; no position feedback - confirm movement by eye")

    if not os.path.exists(MODEL_PATH):
        log_error(f"[WARN] Model not found: {MODEL_PATH} - running without detection",
                  logging.WARNING)
        check("FAIL", "Model", f"file not found: {MODEL_PATH} - NO DETECTION, no rejects will be kicked")
    else:
        size_mb = os.path.getsize(MODEL_PATH) / 1e6
        try:
            from ai_edge_litert.interpreter import Interpreter
            interpreter = Interpreter(model_path=MODEL_PATH, num_threads=NUM_THREADS)
            interpreter.allocate_tensors()
            in_det = interpreter.get_input_details()[0]
            out_det = interpreter.get_output_details()[0]
            # [1,H,W,3] (channels-last) on older exports, [1,3,H,W] on newer ones.
            _s = [int(v) for v in in_det["shape"]]
            channels_first = _s[1] == 3 and _s[3] != 3
            img_h, img_w = (_s[2], _s[3]) if channels_first else (_s[1], _s[2])
            _n_rows = int(out_det["shape"][1])
            syslog.info("Model output shape: %s (%d classes; CLASSES has %d)",
                        [int(v) for v in out_det["shape"]], _n_rows - 4, len(CLASSES))
            if _n_rows != 4 + len(CLASSES):
                log_error(f"[WARN] Model has {_n_rows - 4} classes but CLASSES has "
                          f"{len(CLASSES)} - this may be the wrong model file", logging.WARNING)
                check("WARN", "Model", f"{os.path.basename(MODEL_PATH)} has {_n_rows - 4} classes, "
                                       f"CLASSES expects {len(CLASSES)} - wrong model file?")
            else:
                check("OK", "Model", f"{os.path.basename(MODEL_PATH)} ({size_mb:.1f} MB) loaded, "
                                     f"input {img_w}x{img_h} "
                                     f"{'channels-first' if channels_first else 'channels-last'}, "
                                     f"{_n_rows - 4} classes, {NUM_THREADS} threads")
        except Exception as e:
            interpreter = None
            log_error(f"[WARN] Model failed to load: {e!r} - running without detection",
                      logging.WARNING)
            check("FAIL", "Model", f"{os.path.basename(MODEL_PATH)} failed to load: {e!r} - NO DETECTION")

    if interpreter is not None:
        if not os.path.exists(DEVICE_INDEX):
            syslog.warning("Camera device path does not exist: %s", DEVICE_INDEX)
        cap = cv2.VideoCapture(DEVICE_INDEX, cv2.CAP_V4L2)
        if not cap.isOpened():
            check("FAIL", "Camera", f"could not open {DEVICE_INDEX}")
            raise RuntimeError(f"Could not open webcam at {DEVICE_INDEX}")
        # MJPG must be requested BEFORE width/height/fps (YUYV caps at 25 fps).
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH,  RESOLUTION[0])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, RESOLUTION[1])
        cap.set(cv2.CAP_PROP_FPS,          FRAMERATE)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)   # newest frame only
        syslog.info("Webcam opened at %s - requested %dx%d @ %dfps",
                    DEVICE_INDEX, RESOLUTION[0], RESOLUTION[1], FRAMERATE)
        syslog.info("Settling... waiting %ss", INITIAL_WAIT)
        time.sleep(INITIAL_WAIT)

        # Applied in dict order: auto modes are switched to manual first.
        ctrl_bad = []
        for ctrl, value in CAMERA_CONTROLS.items():
            try:
                r = subprocess.run(
                    ["v4l2-ctl", "-d", DEVICE_INDEX, f"--set-ctrl={ctrl}={value}"],
                    capture_output=True, text=True, timeout=5)
                if r.returncode != 0:
                    ctrl_bad.append(ctrl)
                    syslog.warning("Failed to set %s=%s: %s", ctrl, value, r.stderr.strip())
                else:
                    syslog.debug("Set %s = %s", ctrl, value)
            except Exception as e:
                ctrl_bad.append(ctrl)
                syslog.warning("Failed to set %s=%s: %r", ctrl, value, e)
        if ctrl_bad:
            check("WARN", "Camera controls", f"{len(ctrl_bad)} of {len(CAMERA_CONTROLS)} not applied: "
                                             f"{', '.join(ctrl_bad)} (exposure/white balance may drift)")
        else:
            check("OK", "Camera controls", f"all {len(CAMERA_CONTROLS)} v4l2 controls applied")
        syslog.info("Waiting %ss for settings to take effect...", LOCK_WAIT)
        time.sleep(LOCK_WAIT)

        # Read a burst of frames: proves the camera delivers, and measures its rate.
        _t0 = time.time()
        _good = 0
        for _ in range(15):
            _r, _f = cap.read()
            if _r:
                _good += 1
                selftest_frame = _f
        _dt = max(time.time() - _t0, 1e-6)
        if _good == 0:
            check("FAIL", "Camera", "opened but delivered no frames - check cable / USB port "
                                    "(detection cannot run)")
        else:
            _h, _w = selftest_frame.shape[:2]
            _fps = _good / _dt
            _bright = float(selftest_frame.mean())
            _notes = []
            if (_w, _h) != tuple(RESOLUTION):
                _notes.append(f"resolution is {_w}x{_h}, requested {RESOLUTION[0]}x{RESOLUTION[1]}")
            if _fps < 0.6 * FRAMERATE:
                _notes.append(f"low read rate (requested {FRAMERATE} fps)")
            if _bright < 8:
                _notes.append("image almost black (lens covered / no light?)")
            elif _bright > 247:
                _notes.append("image almost white (overexposed?)")
            check("WARN" if _notes else "OK", "Camera",
                  f"{_w}x{_h} MJPG, {_fps:.1f} fps read rate, brightness {_bright:.0f}/255"
                  + (("; " + "; ".join(_notes)) if _notes else ""))
        syslog.info("Camera ready")
    else:
        check("SKIP", "Camera", "not opened (no model loaded, so detection is off)")

    if lcd_ok:
        lcd_show("System Ready", "Press Start")
    time.sleep(1)

except Exception as e:
    log_error(f"[INIT FAILED] {e!r}")
    if lcd_ok:
        lcd_show("Init Failed", "See error.log")
    try:
        motors_off()
    except Exception:
        pass
    try:
        print_selfcheck()
    except Exception:
        pass
    raise

# ─── Tracker ─────────────────────────────────────────────────────────────────
kick_count = 0              # kicks this batch (log / health only)
batch_start_t = 0.0


def trigger_actuator():
    """Queue one servo kick (non-blocking; rejector worker fires it in order)."""
    global kick_count
    kick_count += 1
    syslog.info("[ACTUATOR] Kicker triggered - rejecting pulp (kick #%d this batch)", kick_count)
    schedule_kick(KICK_DELAY_SEC)


class PulpTracker:
    def __init__(self, confirm_frames, proximity_px, max_missed,
                 confirmed_max_missed=CONFIRMED_MAX_MISSED):
        self.confirm_frames = confirm_frames
        self.proximity_px   = proximity_px
        self.max_missed     = max_missed
        self.confirmed_max_missed = confirmed_max_missed
        self.pool = []
        self.counts = {0: 0, 1: 0}      # per-batch totals, counted once at confirm

    def reset(self):
        self.pool = []
        self.counts = {0: 0, 1: 0}

    def advance(self, dy):
        """Move every track by dy base-pixels (belt motion since the last detection)."""
        if not dy:
            return
        for e in self.pool:
            x1, y1, x2, y2 = e["box"]
            e["box"] = [x1, y1 + dy, x2, y2 + dy]

    @staticmethod
    def _center(box):
        x1, y1, x2, y2 = box
        return ((x1 + x2) / 2, (y1 + y2) / 2)

    @staticmethod
    def _iou(a, b):
        ix1, iy1 = max(a[0], b[0]), max(a[1], b[1])
        ix2, iy2 = min(a[2], b[2]), min(a[3], b[3])
        inter = max(0, ix2 - ix1) * max(0, iy2 - iy1)
        if inter == 0:
            return 0.0
        ua = ((a[2] - a[0]) * (a[3] - a[1]) +
              (b[2] - b[0]) * (b[3] - b[1]) - inter)
        return inter / ua if ua > 0 else 0.0

    def _match(self, det):
        """Best free track by centre distance OR box overlap; confirmed tracks win ties."""
        cx, cy = self._center(det["box"])
        best, best_score = None, float("inf")
        for e in self.pool:
            if e["seen_this_frame"]:
                continue                # two pulp can't share a track
            ex, ey = self._center(e["box"])
            d = ((cx - ex) ** 2 + (cy - ey) ** 2) ** 0.5
            iou = self._iou(det["box"], e["box"])
            gate = self.proximity_px * (1.5 if e["confirmed"] else 1.0)
            if d < gate or iou > 0.2:
                score = d - (30 if e["confirmed"] else 0) - 100 * iou
                if score < best_score:
                    best, best_score = e, score
        return best

    def _is_ghost(self, det):
        """Unmatched detection sitting on a confirmed pulp = duplicate box, ignore it."""
        cx, cy = self._center(det["box"])
        for e in self.pool:
            if not e["confirmed"]:
                continue
            x1, y1, x2, y2 = e["box"]
            if ((x1 <= cx <= x2 and y1 <= cy <= y2)
                    or self._iou(det["box"], e["box"]) > GHOST_IOU):
                return True
        return False

    @staticmethod
    def _touches(box, line_y):
        return box[1] <= line_y <= box[3]

    def _evaluate(self, e, line_y):
        if not e["confirmed"] and e["hits"] >= self.confirm_frames:
            v = e["votes"]
            winner = 0 if v[0] >= v[1] else 1
            total = v[0] + v[1]
            # Confirm only when one class clearly wins the vote; otherwise stay
            # pending and keep collecting frames.
            if total > 0 and v[winner] / total >= CLASS_AGREE:
                e["class_id"] = winner
                e["class_name"] = CLASSES.get(winner, "unknown")
                e["confirmed"] = True
                self.counts[winner] += 1
                syslog.info("[CONFIRMED] %s (votes good=%.2f reject=%.2f) after %d frames "
                            "| totals G:%d R:%d", e["class_name"], v[0], v[1], e["hits"],
                            self.counts[0], self.counts[1])

        if (line_y is not None and e["class_id"] == REJECT_CLASS
                and self._touches(e["box"], line_y)):
            if not e["touched_line"]:
                syslog.info("[LINE] reject touched the trigger line")
            e["touched_line"] = True

        # Kick only once: confirmed AND touched the line.
        if (e["confirmed"] and e["class_id"] == REJECT_CLASS
                and e["touched_line"] and not e["actuator_fired"]):
            e["actuator_fired"] = True
            trigger_actuator()

    def update(self, detections, line_y=None):
        for e in self.pool:
            e["seen_this_frame"] = False

        for det in detections:
            e = self._match(det)
            if e is not None:
                e["box"] = det["box"]
                e["confidence"] = det["confidence"]
                e["seen_this_frame"] = True
                e["missed"] = 0
                # Once confirmed the class is fully locked. Before that it is
                # the running vote winner, not just the latest frame.
                if not e["confirmed"]:
                    e["votes"][det["class_id"]] += det["confidence"]
                    e["hits"] += 1
                    e["class_id"] = 0 if e["votes"][0] >= e["votes"][1] else 1
                    e["class_name"] = CLASSES.get(e["class_id"], "unknown")
            else:
                if self._is_ghost(det):
                    continue            # duplicate box on an already-confirmed pulp
                votes = {0: 0.0, 1: 0.0}
                votes[det["class_id"]] = det["confidence"]
                e = {"box": det["box"], "class_id": det["class_id"],
                     "class_name": det["class_name"],
                     "confidence": det["confidence"], "hits": 1, "votes": votes,
                     "confirmed": False, "actuator_fired": False,
                     "touched_line": False, "missed": 0,
                     "seen_this_frame": True}
                self.pool.append(e)
            self._evaluate(e, line_y)

        for e in self.pool:
            if not e["seen_this_frame"]:
                e["missed"] += 1
        self.pool = [e for e in self.pool
                     if e["missed"] <= (self.confirmed_max_missed if e["confirmed"]
                                        else self.max_missed)]
        return self.pool


tracker = PulpTracker(CONFIRM_FRAMES, PROXIMITY_PX, MAX_MISSED)


def log_batch_end(reason):
    dur = time.time() - batch_start_t if batch_start_t else 0.0
    syslog.info("[BATCH] ended (%s) after %.0f s: good=%d reject=%d kicks=%d",
                reason, dur, tracker.counts[0], tracker.counts[1], kick_count)


# ─── Inference ───────────────────────────────────────────────────────────────
def get_crop_box(frame_w, frame_h):
    """Detection zone (x0, y0, w, h) in full-frame pixels. Same rule as capture.py."""
    s = frame_w / BASE_W
    cw = min(round(CROP_W * s), frame_w)
    ch = min(round(CROP_H * s), frame_h)
    x0 = (frame_w - cw) // 2 + round(CROP_OFFSET[0] * s)
    y0 = (frame_h - ch) // 2 + round(CROP_OFFSET[1] * s)
    x0 = max(0, min(x0, frame_w - cw))
    y0 = max(0, min(y0, frame_h - ch))
    return x0, y0, cw, ch


_last_score_print = 0.0
_last_crop_save = 0.0


def _debug_save_crop(rgb):
    """DEBUG_SCORES=1: save the exact image fed to the model (debug_crop.jpg, every 5 s)."""
    global _last_crop_save
    t = time.time()
    if t - _last_crop_save >= 5.0:
        _last_crop_save = t
        cv2.imwrite(os.path.join(HERE, "debug_crop.jpg"),
                    cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))


def _debug_scores(confs, class_ids):
    global _last_score_print
    t = time.time()
    if t - _last_score_print >= 1.0:
        _last_score_print = t
        k = int(np.argmax(confs))
        syslog.info("[SCORE] best raw conf %.3f (%s), threshold %s",
                    confs[k], CLASSES.get(int(class_ids[k]), "?"), CONF_THRESHOLD)


def run_inference(frame_bgr):
    orig_h, orig_w = frame_bgr.shape[:2]
    cx0, cy0, cw, ch = get_crop_box(orig_w, orig_h)
    crop = frame_bgr[cy0:cy0 + ch, cx0:cx0 + cw]       # same view as training

    rgb = cv2.cvtColor(crop, cv2.COLOR_BGR2RGB)
    if (cw, ch) != (img_w, img_h):
        rgb = cv2.resize(rgb, (img_w, img_h), interpolation=cv2.INTER_LINEAR)
    if DEBUG_SCORES:
        _debug_save_crop(rgb)
    x = rgb.astype(np.float32) / 255.0
    if channels_first:
        x = np.transpose(x, (2, 0, 1))
    interpreter.set_tensor(in_det["index"], np.expand_dims(np.ascontiguousarray(x), 0))
    interpreter.invoke()
    output = interpreter.get_tensor(out_det["index"])[0]

    scores_all = output[4:, :]
    class_ids = np.argmax(scores_all, axis=0)
    confs = scores_all[class_ids, np.arange(scores_all.shape[1])]
    if DEBUG_SCORES:
        _debug_scores(confs, class_ids)
    keep_mask = confs >= CONF_THRESHOLD
    if not np.any(keep_mask):
        return []

    xc, yc = output[0, keep_mask], output[1, keep_mask]
    w, h = output[2, keep_mask], output[3, keep_mask]
    confs, class_ids = confs[keep_mask], class_ids[keep_mask]

    # Boxes are normalised to the crop: scale by crop size, add crop position,
    # then divide by s so they are in base-resolution (640x480) units. The
    # tracker, proximity and trigger line all work in those units.
    s = orig_w / BASE_W
    x1 = ((xc - w / 2) * cw + cx0) / s
    y1 = ((yc - h / 2) * ch + cy0) / s
    bw, bh = (w * cw) / s, (h * ch) / s
    boxes = np.stack([x1, y1, bw, bh], axis=1).astype(int).tolist()

    # Class-agnostic NMS: one box per pulp even if the model is torn between classes.
    keep = cv2.dnn.NMSBoxes(boxes, confs.tolist(), CONF_THRESHOLD, NMS_THRESHOLD)
    dets = []
    for k in np.array(keep).flatten():
        cid = int(class_ids[k])
        bx, by, bwk, bhk = boxes[k]
        dets.append({"class_id": cid, "class_name": CLASSES.get(cid, "unknown"),
                     "confidence": round(float(confs[k]), 4),
                     "box": [bx, by, bx + bwk, by + bhk]})
    dets.sort(key=lambda d: d["confidence"], reverse=True)
    return dets


# ─── Start-up self-check (runs once, before the inference thread starts) ─────
def _pin_check(pin):
    v = read_pin(pin)
    if v is None:
        return ("WARN", f"GPIO{pin}: could not read the pin")
    if v == 1:
        return ("OK", f"GPIO{pin} idle HIGH (not pressed)")
    return ("WARN", f"GPIO{pin} reads LOW at boot: held down, shorted or miswired")


def chk_lcd():
    if not lcd_ok:
        return ("FAIL", f"init failed ({lcd_err}); no display, but the sorter still runs")
    p = i2c_probe(LCD_ADDRESS)
    if p is True:
        return ("OK", f"16x2 init ok, 0x{LCD_ADDRESS:02X} responds on I2C bus 1")
    if p is False:
        return ("WARN", f"init ok but 0x{LCD_ADDRESS:02X} not seen by i2cdetect")
    return ("OK", "init ok (i2cdetect not available - bus not probed)")


def chk_estop_button():
    v = read_pin(ESTOP_PIN)
    if v is None:
        return ("WARN", f"GPIO{ESTOP_PIN}: could not read the pin")
    stop_level = 1 if ESTOP_NORMALLY_CLOSED else 0
    if v == stop_level:
        return ("WARN", f"GPIO{ESTOP_PIN} reads STOP at boot (button pressed or wiring fault)")
    note = "" if ESTOP_NORMALLY_CLOSED else "; NO contact: a broken wire is NOT detected"
    return ("OK", f"GPIO{ESTOP_PIN} released (run){note}")


def chk_enable_switch():
    v = read_pin(ENABLE_PIN)
    if v is None:
        return ("WARN", f"GPIO{ENABLE_PIN}: could not read the pin")
    if v == int(ENABLE_STOP_LEVEL):
        return ("WARN", f"GPIO{ENABLE_PIN} RELEASED or wire broken - system starts STOPPED; "
                        f"engage the enable switch to run")
    return ("OK", f"GPIO{ENABLE_PIN} engaged (run); a released switch or broken wire will stop")


def chk_stop_logic():
    active = estop_active()
    cause = estop_cause()
    b = read_pin(ESTOP_PIN)
    e = read_pin(ENABLE_PIN)
    if b is None or e is None:
        return ("INFO", f"stop active={active} cause={cause} (raw pins unreadable)")
    raw_stop = (b == (1 if ESTOP_NORMALLY_CLOSED else 0)) or (e == int(ENABLE_STOP_LEVEL))
    if raw_stop != bool(active):
        return ("WARN", f"estop module says stopped={active} but pin levels say {raw_stop}")
    return ("OK", f"stop logic agrees with pins: stopped={'yes (' + str(cause) + ')' if active else 'no'}")


def chk_inference():
    if interpreter is None:
        return ("SKIP", "no model loaded")
    frame = selftest_frame
    src = "live camera frame"
    if frame is None:
        frame = np.zeros((RESOLUTION[1], RESOLUTION[0], 3), np.uint8)
        src = "blank test frame"
    times = []
    n = 0
    for _ in range(4):                       # first run includes warm-up
        t0 = time.time()
        n = len(run_inference(frame))
        times.append((time.time() - t0) * 1000.0)
    ms = sorted(times[1:])[1]                # median of the last 3
    detail = (f"{ms:.0f} ms per frame (max ~{1000.0 / max(ms, 1e-3):.1f} inferences/s), "
              f"{n} detection(s) on {src}")
    if ms > INF_WARN_MS:
        return ("WARN", detail + " - slow; the sorter will see few frames per pulp")
    return ("OK", detail)


def chk_crop():
    if interpreter is None:
        return ("SKIP", "no model loaded")
    if (CROP_W, CROP_H) != (img_w, img_h):
        return ("WARN", f"crop {CROP_W}x{CROP_H} is resized to the model's {img_w}x{img_h} "
                        f"(slightly stretched vs training; capture/training use {img_w}x{img_h})")
    return ("OK", f"crop {CROP_W}x{CROP_H} matches the model input")


def chk_trigger():
    if TRIGGER_LINE_OFFSET > CROP_H or TRIGGER_LINE_OFFSET < 0:
        return ("WARN", f"trigger line {TRIGGER_LINE_OFFSET}px is outside the {CROP_H}px crop - "
                        f"rejects would never trigger")
    return ("OK", f"trigger line {TRIGGER_LINE_OFFSET}px from crop top (crop height {CROP_H}px)")


def chk_kick():
    if KICK_DELAY_SEC == 0.0:
        return ("INFO", "KICK_DELAY_SEC = 0.0: not yet set from camera-to-kicker distance / belt speed")
    return ("OK", f"KICK_DELAY_SEC = {KICK_DELAY_SEC:.2f} s")


def chk_belt_speed():
    if BELT_SPEED_PX_S == 0.0:
        return ("INFO", "BELT_SPEED_PX_S = 0: lag compensation OFF (boxes trail the pulp by the "
                        "inference time). Measure the belt speed and set it.")
    return ("OK", f"BELT_SPEED_PX_S = {BELT_SPEED_PX_S:.0f} base-px/s (lag compensation on)")


def chk_power():
    temp = cpu_temp_c()
    flags = throttle_flags()
    parts, bad = [], False
    if temp is not None:
        parts.append(f"CPU {temp:.1f} C")
        bad = bad or temp >= TEMP_WARN_C
    if flags is None:
        parts.append("throttle flags unavailable")
    else:
        now_f, past_f = flags
        if now_f:
            parts.append("NOW: " + ", ".join(now_f))
            bad = True
        if past_f:
            parts.append("since boot: " + ", ".join(past_f))
            bad = True
        if not now_f and not past_f:
            parts.append("no throttling / under-voltage")
    if temp is None and flags is None:
        return ("SKIP", "not a Raspberry Pi or sensors unavailable")
    return ("WARN" if bad else "OK", "; ".join(parts))


def chk_disk():
    u = shutil.disk_usage(HERE)
    free_gb = u.free / 1e9
    return ("WARN" if free_gb < 0.5 else "OK", f"{free_gb:.1f} GB free")


def chk_overlay():
    p = gpio_shutdown_overlay_present()
    if p is None:
        return ("SKIP", "config.txt not found / not readable")
    if p:
        return ("WARN", "dtoverlay=gpio-shutdown is enabled in config.txt - it conflicts with the "
                        "Python-managed Shutdown button (remove it and reboot)")
    return ("OK", "kernel gpio-shutdown overlay not enabled")


def chk_shutdown_perm():
    p = shutdown_permission()
    if p is True:
        return ("OK", "this user can run 'sudo -n shutdown' (not executed)")
    if p is False:
        return ("WARN", "cannot confirm passwordless 'sudo -n shutdown'; the Shutdown button may "
                        "stop the program but not power the Pi off")
    return ("SKIP", "could not check sudo")


def chk_software():
    return ("INFO", f"Python {sys.version.split()[0]}, OpenCV {cv2.__version__}, NumPy {np.__version__}")


def run_selftest():
    # Let the stop-input debounce settle so the logic check reads real values.
    try:
        for _ in range(6):
            estop_active()
            time.sleep(0.03)
    except Exception:
        pass
    for name, fn in (("LCD", chk_lcd), ("Start button", lambda: _pin_check(START_BUTTON_PIN)),
                     ("Shutdown button", lambda: _pin_check(SHUTDOWN_BUTTON_PIN)),
                     ("E-stop button", chk_estop_button), ("Enable switch", chk_enable_switch),
                     ("Stop logic", chk_stop_logic), ("Inference", chk_inference),
                     ("Crop vs model", chk_crop), ("Trigger line", chk_trigger),
                     ("Kick delay", chk_kick), ("Belt speed", chk_belt_speed),
                     ("Power / thermal", chk_power),
                     ("Disk", chk_disk), ("Shutdown overlay", chk_overlay),
                     ("Shutdown perm", chk_shutdown_perm), ("Software", chk_software)):
        try:
            r = fn()
            if r:
                check(r[0], name, r[1])
        except Exception as e:
            check("WARN", name, f"self-check itself failed: {e!r}")
    print_selfcheck()
    if interpreter is None:
        syslog.error("DETECTION IS OFF: relays, buttons and LCD work, but no pulp will be "
                     "detected and NO rejects will be kicked. See the Model/Camera lines above.")
    n_ok, n_warn, n_fail = selfcheck_counts()
    syslog.info("Boot took %.1f s", time.time() - t_boot)
    if lcd_ok:
        if n_warn or n_fail:
            lcd_show("Self-check", f"{n_warn}W {n_fail}F see log")
            time.sleep(1.5)
        else:
            lcd_show("Self-check", "all OK")
            time.sleep(0.8)


run_selftest()

# ─── Worker thread, queues, runtime health ───────────────────────────────────
frame_queue = queue.Queue(maxsize=1)
detection_queue = queue.Queue(maxsize=1)
inf_stats = {"count": 0, "errors": 0, "ms_avg": 0.0, "last_ms": 0.0, "last_t": 0.0}


def inference_worker():
    while not stop_event.is_set():
        try:
            frame, t_cap = frame_queue.get(timeout=1.0)
        except queue.Empty:
            continue
        t0 = time.time()
        try:
            dets = run_inference(frame)
        except Exception as e:
            inf_stats["errors"] += 1
            if inf_stats["errors"] <= 3 or inf_stats["errors"] % 100 == 0:
                syslog.error("[MODEL] inference error #%d: %r", inf_stats["errors"], e,
                             exc_info=True)
            time.sleep(0.1)
            continue                         # keep the thread alive
        inf_ms = (time.time() - t0) * 1000
        inf_stats["count"] += 1
        inf_stats["last_ms"] = inf_ms
        inf_stats["ms_avg"] = inf_ms if inf_stats["count"] == 1 else 0.9 * inf_stats["ms_avg"] + 0.1 * inf_ms
        inf_stats["last_t"] = time.time()
        if not detection_queue.empty():
            try:
                detection_queue.get_nowait()
            except queue.Empty:
                pass
        detection_queue.put((dets, t_cap))
        if dets:
            syslog.debug("[DETECTIONS] %d raw found (inference %.0f ms): %s", len(dets), inf_ms,
                         ", ".join(f"{d['class_name']} {d['confidence']:.2f}" for d in dets))


inference_thread = None
if interpreter is not None:
    inference_thread = threading.Thread(target=inference_worker, daemon=True,
                                        name="inference")
    inference_thread.start()


def _drain(q):
    try:
        q.get_nowait()
    except queue.Empty:
        pass


def reopen_camera():
    """Release and reopen the webcam, re-apply locked controls. True if a frame reads."""
    global cap
    syslog.info("[CAMERA] reopening webcam")
    try:
        cap.release()
    except Exception:
        pass
    time.sleep(1.0)
    dev = os.path.realpath(CAM_BY_ID) if os.path.exists(CAM_BY_ID) else DEVICE_INDEX
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    if not cap.isOpened():
        syslog.warning("[CAMERA] reopen failed: %s did not open", dev)
        return False
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH,  RESOLUTION[0])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, RESOLUTION[1])
    cap.set(cv2.CAP_PROP_FPS,          FRAMERATE)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    for ctrl, value in CAMERA_CONTROLS.items():
        try:
            subprocess.run(["v4l2-ctl", "-d", dev, f"--set-ctrl={ctrl}={value}"],
                           capture_output=True, text=True, timeout=5)
        except Exception as e:
            syslog.warning("[CAMERA] could not set %s: %r", ctrl, e)
    time.sleep(LOCK_WAIT)
    ok, _ = cap.read()
    syslog.info("[CAMERA] reopened %s, first read %s", dev, "ok" if ok else "FAILED")
    return ok


# ─── State machine ───────────────────────────────────────────────────────────
#   IDLE      relays off, waiting for Start
#   FEEDING   cracker + dispenser + conveyor on, detection active.
#             Start switches to SORTING.
#   SORTING   phase "DISPENSE": dispenser + conveyor on for DISPENSER_SEC
#             phase "BELT":     conveyor alone on until EMPTY_WINDOW_SEC passes
#                               with no new confirmed pulp, then back to IDLE.
#             Start switches back to FEEDING and resets the SORTING timers.
#   Shutdown button press (on release) during FEEDING/SORTING aborts to IDLE.
state = "IDLE"
phase = ""                  # "DISPENSE" or "BELT" while state == "SORTING"
idle_title = ""             # only used for the "Camera Error" overlay on the Idle screen
dispenser_end = 0.0
belt_end = 0.0
last_confirm_t = 0.0        # last time a new pulp was confirmed (BELT stage)
last_total = 0              # tracker good+reject total at that time
tracked = []
last_cap_t = 0.0            # capture time of the newest detection result (0 = none yet)
fps_counter, fps_timer, current_fps = 0, time.time(), 0.0
last_lcd = 0.0
cam_fail_since = None
cam_next_reopen = 0.0
cam_paused = False
cam_paused_at = 0.0
last_frame_t = 0.0          # time of the last good camera frame
shutdown_requested = False
estop_paused = False        # True while the button is pressed OR the enable switch is released
estop_last = 0.0
estop_since = 0.0
_hb_last_t = time.time()
_hb_last_inf = 0


def _onoff(v):
    return "?" if v is None else ("on" if v else "off")


def health_report():
    """One [HEALTH] line with the status of every component, plus rate-limited warnings."""
    global _hb_last_t, _hb_last_inf
    now = time.time()
    dt = max(now - _hb_last_t, 1e-6)
    inf_fps = (inf_stats["count"] - _hb_last_inf) / dt
    _hb_last_t, _hb_last_inf = now, inf_stats["count"]
    active = state in ("FEEDING", "SORTING")
    st = state + (f"/{phase}" if state == "SORTING" and phase else "")
    try:
        stop = f"YES({estop_cause()})" if estop_paused else "no"
    except Exception:
        stop = "YES" if estop_paused else "no"

    if cap is None:
        cam = "n/a"
    elif not active:
        cam = "idle"
    elif cam_paused or cam_fail_since is not None:
        cam = f"FAIL({now - cam_fail_since:.0f}s)" if cam_fail_since else "FAIL"
    else:
        cam = f"ok(last frame {now - last_frame_t:.2f}s ago)"

    alive = inference_thread is not None and inference_thread.is_alive()
    if interpreter is None:
        mdl = "none"
    else:
        mdl = (f"{'ok' if alive else 'THREAD DEAD'} {inf_stats['ms_avg']:.0f}ms "
               f"{inf_fps:.1f}/s err={inf_stats['errors']}")

    lcd = "off" if not lcd_ok else ("ok" if lcd_errors == 0 else f"ERR x{lcd_errors}")
    temp = cpu_temp_c()
    flags = throttle_flags()
    pw = "?"
    if flags is not None:
        pw = "ok" if not flags[0] else ",".join(flags[0])
        if flags[1] and not flags[0]:
            pw = "ok(past: " + ",".join(flags[1]) + ")"
    syslog.info("[HEALTH] state=%s stop=%s | cam=%s loop=%.1ffps | model=%s | lcd=%s | "
                "relays(cmd) C=%s K=%s D=%s | G:%d R:%d kicks=%d tracks=%d | cpu=%s power=%s",
                st, stop, cam, current_fps if active else 0.0, mdl, lcd,
                _onoff(relay_state["conveyor"]), _onoff(relay_state["cracker"]),
                _onoff(relay_state["dispenser"]), tracker.counts[0], tracker.counts[1],
                kick_count, len(tracker.pool),
                f"{temp:.1f}C" if temp is not None else "?", pw)

    if active and interpreter is not None:
        if not alive:
            warn_limited("thread", "[HEALTH] inference thread is NOT running - no detection!",
                         60.0, logging.ERROR)
        elif (not cam_paused and inf_stats["last_t"]
              and now - inf_stats["last_t"] > INF_STALE_SEC):
            warn_limited("inf_stale", f"[HEALTH] no finished inference for "
                                      f"{now - inf_stats['last_t']:.0f} s while running", 60.0)
        if not cam_paused and 0 < current_fps < LOW_FPS_WARN:
            warn_limited("fps", f"[HEALTH] main loop only {current_fps:.1f} fps", 120.0)
    if temp is not None and temp >= TEMP_WARN_C:
        warn_limited("temp", f"[HEALTH] CPU at {temp:.1f} C - close to throttling", 120.0)
    if flags and flags[0]:
        warn_limited("throttle", f"[HEALTH] Pi reports: {', '.join(flags[0])} "
                                 f"(check the power supply / cooling)", 120.0)
    if lcd_ok and lcd_errors >= 3:
        warn_limited("lcd_down", f"[HEALTH] LCD failed {lcd_errors} writes in a row", 120.0)


def apply_outputs():
    """Set the relays for the current state (used after a camera pause or e-stop release)."""
    if estop_paused and state in ("FEEDING", "SORTING"):
        cracker_off()            # stop active: dispenser + cracker stay off,
        dispenser_off()          # the conveyor keeps running
        motors_on()
    elif state == "FEEDING":
        all_on()
    elif state == "SORTING":
        if phase == "DISPENSE":
            cracker_off()
            dispenser_on()
            motors_on()          # conveyor
        else:                    # BELT: conveyor only
            all_off()
            motors_on()
    else:
        all_off()


def begin_sorting():
    """Feeding stopped: cracker off, dispenser + conveyor keep running."""
    global state, phase, dispenser_end
    cracker_off()
    phase = "DISPENSE"
    dispenser_end = time.time() + DISPENSER_SEC
    state = "SORTING"


def abort_to_idle():
    """Shutdown button pressed during a batch: same as a normal batch end
    (all relays off, back to IDLE) plus pending kicks cleared and the timers,
    tracker and G/R counts reset."""
    global state, phase, idle_title, dispenser_end, belt_end, tracked
    global cam_fail_since, cam_paused, last_lcd, last_cap_t
    syslog.warning("[STATE] Shutdown button pressed during %s - batch aborted, back to Idle", state)
    log_batch_end("aborted by Shutdown button")
    all_off()
    clear_pending()
    tracker.reset()                      # clears tracks and G/R counts
    tracked = []
    last_cap_t = 0.0
    _drain(frame_queue)
    _drain(detection_queue)
    phase = ""
    dispenser_end = 0.0
    belt_end = 0.0
    cam_fail_since, cam_paused = None, False
    idle_title = ""
    last_lcd = 0.0
    state = "IDLE"


syslog.info("[STATE] Idle - ready for Start")
if lcd_ok:
    lcd_clear()

while not stop_event.is_set():

    # ── Periodic health report (every pass is cheap; the report runs rarely) ─
    if time.time() - _hb_last_t >= (HEALTH_INTERVAL_SEC if state != "IDLE"
                                    else HEALTH_IDLE_INTERVAL_SEC):
        try:
            health_report()
        except Exception as e:
            warn_limited("hb", f"[HEALTH] report failed: {e!r}", 300.0)
            _hb_last_t = time.time()

    # ── STOP INPUTS: dispenser + cracker only (conveyor keeps running) ──────
    # Active = emergency button pressed OR enable switch released.
    if estop_active():
        t_e = time.time()
        if not estop_paused:
            estop_paused = True
            estop_last = t_e
            estop_since = t_e
            syslog.warning("[ESTOP] Active (%s) - dispenser and cracker off, "
                           "conveyor keeps running", estop_cause())
            if state != "IDLE" and not cam_paused:
                cracker_off()
                dispenser_off()
        elif state != "IDLE" and not cam_paused:
            cracker_off()                    # re-assert every pass
            dispenser_off()
        if state == "SORTING" and phase == "DISPENSE":
            dispenser_end += t_e - estop_last    # freeze the dispenser countdown
        estop_last = t_e
    elif estop_paused:
        estop_paused = False
        syslog.info("[ESTOP] Cleared after %.1f s - resuming (%s)",
                    time.time() - estop_since, state)
        if state != "IDLE" and not cam_paused:
            apply_outputs()                  # camera recovery restores them otherwise
        last_lcd = 0.0                       # redraw the status line immediately

    # ── IDLE ────────────────────────────────────────────────────────────────
    if state == "IDLE":
        if estop_paused:
            lcd_show("Emergency Stop", "Release to Start")
        else:
            lcd_show(idle_title or "System Ready", "Press Start")

        if shutdown_event(in_idle=True) == "hold":
            syslog.warning("[STATE] Shutdown button held - shutting down")
            shutdown_requested = True
            # Immediately replace the idle message; leave this on the LCD
            # while the motors, camera, and GPIO are being cleaned up.
            if lcd_ok:
                lcd_show("Shutting Down", "Please wait...")
            break

        pressed = start_pressed()
        if pressed and estop_paused:
            syslog.warning("[BUTTON] Start pressed but ignored - stop input active (%s)",
                           estop_cause())
            pressed = False
        if pressed and not stop_event.is_set():
            syslog.info("[STATE] Start pressed - Feeding")
            tracker.reset()
            tracked = []
            last_cap_t = 0.0
            kick_count = 0
            batch_start_t = time.time()
            inf_stats["last_t"] = time.time()    # restart the stalled-inference timer
            clear_pending()
            _drain(frame_queue)
            _drain(detection_queue)
            if cap is not None:
                for _ in range(5):          # drop stale buffered frames
                    cap.grab()
            cam_fail_since, cam_paused = None, False
            idle_title = ""
            state = "FEEDING"
            all_on()
        else:
            time.sleep(0.05)
        continue

    # ── Shutdown button during FEEDING / SORTING = abort the batch ──────────
    # Fires when the press is released. Works in every non-IDLE state: either
    # SORTING stage, camera dropout, and while a stop input is active.
    if shutdown_event(in_idle=False) == "abort":
        abort_to_idle()
        continue

    # ── Start button during FEEDING = switch to SORTING ─────────────────────
    if state == "FEEDING" and start_pressed():
        syslog.info("[STATE] Start pressed - switching to Sorting: dispenser "
                    "%.0f s, then belt %.0f s", DISPENSER_SEC, BELT_SEC)
        begin_sorting()
        continue

    # ── Start button during SORTING = return to FEEDING + SORTING ────────────
    if state == "SORTING" and start_pressed():
        syslog.info("[STATE] Start pressed during Sorting - returning to Feeding+Sorting")
        # Reset both SORTING timers. The next Start press will begin a fresh
        # DISPENSE phase followed by a fresh BELT phase.
        phase = ""
        dispenser_end = 0.0
        belt_end = 0.0
        state = "FEEDING"
        # If the camera is paused, keep all relays off. apply_outputs() will
        # restore the correct FEEDING outputs after the camera recovers.
        if not cam_paused:
            apply_outputs()      # all on, except dispenser/cracker if a stop is active
        continue

    # ── SORTING timers (frozen while the camera is paused) ──────────────────
    if state == "SORTING" and not cam_paused:
        t_now = time.time()
        if phase == "DISPENSE" and t_now >= dispenser_end:
            syslog.info("[STATE] Dispenser stopped - belt runs on its own")
            dispenser_off()
            phase = "BELT"
            belt_end = t_now + BELT_SEC          # only used if there is no camera
            last_confirm_t = t_now               # empty window starts only now
            last_total = tracker.counts[0] + tracker.counts[1]
        elif phase == "BELT":
            total = tracker.counts[0] + tracker.counts[1]
            if total > last_total:               # a new pulp was confirmed
                last_total = total
                last_confirm_t = t_now
            if cap is not None:
                finished = t_now - last_confirm_t >= EMPTY_WINDOW_SEC
            else:
                finished = t_now >= belt_end     # no sensor: fixed timer
            if finished:
                syslog.info("[STATE] No confirmed pulp for %.0f s - belt stopped, back to Idle",
                            EMPTY_WINDOW_SEC)
                log_batch_end("belt empty")
                all_off()
                state = "IDLE"
                continue

    # ── Frame grab (FEEDING, SORTING) ───────────────────────────────────────
    frame = None
    if cap is not None:
        ret, frame = cap.read()
        if not ret:
            frame = None
            now_f = time.time()
            if cam_fail_since is None:
                cam_fail_since = now_f
                cam_next_reopen = CAM_REOPEN_SEC
                syslog.warning("[WARN] Frame grab failed - retrying")
            failed_for = now_f - cam_fail_since
            if failed_for >= CAM_PAUSE_SEC and not cam_paused:
                syslog.error("[CAMERA] no frame for %.1f s - belt paused", failed_for)
                motors_off()
                cam_paused, cam_paused_at = True, now_f
                lcd_show("Camera problem", "Belt paused")
            if failed_for >= cam_next_reopen:
                cam_next_reopen += 4.0
                reopen_camera()
            if failed_for >= CAM_ABORT_SEC:
                log_error("[CAMERA] still no frame - aborting batch")
                log_batch_end("camera abort")
                motors_off()
                tracker.pool, tracked = [], []
                last_cap_t = 0.0
                cam_fail_since, cam_paused = None, False
                clear_pending()
                idle_title = "Camera Error"
                state = "IDLE"
                continue
            time.sleep(0.05)
            continue

        last_frame_t = time.time()
        if cam_fail_since is not None:
            syslog.info("[CAMERA] recovered after %.1f s", time.time() - cam_fail_since)
            cam_fail_since = None
            if cam_paused:
                if state == "SORTING":
                    if phase == "DISPENSE":      # pause: don't lose dispenser time
                        dispenser_end += time.time() - cam_paused_at
                    else:                        # belt-only stage: restart the window
                        belt_end = time.time() + BELT_SEC
                        last_confirm_t = time.time()
                        last_total = tracker.counts[0] + tracker.counts[1]
                apply_outputs()
                cam_paused = False
                last_cap_t = 0.0                 # don't advance tracks across the pause

    # ── Detection ───────────────────────────────────────────────────────────
    if frame is not None:
        if frame_queue.empty():
            frame_queue.put((frame.copy(), time.time()))
        s = frame.shape[1] / BASE_W          # frame pixels per base pixel
        zx0, zy0, zw, zh = get_crop_box(frame.shape[1], frame.shape[0])
        line_y = zy0 / s + TRIGGER_LINE_OFFSET    # base units, like the boxes

        if not detection_queue.empty():
            dets, t_cap = detection_queue.get_nowait()
            if last_cap_t:
                # belt motion between the previous detection frame and this one
                tracker.advance(BELT_SPEED_PX_S * min(t_cap - last_cap_t, MAX_LAG_SEC))
            last_cap_t = t_cap
            lag = min(time.time() - t_cap, MAX_LAG_SEC)
            # boxes are as of t_cap: shifting the line up by v*lag is the same as
            # shifting the boxes down by v*lag, so the kick fires on time.
            tracked = tracker.update(dets, line_y - BELT_SPEED_PX_S * lag)

        # Draw boxes where the pulp is NOW, not where it was when the frame was captured.
        dy_draw = (BELT_SPEED_PX_S * min(time.time() - last_cap_t, MAX_LAG_SEC)
                   if last_cap_t else 0.0)
        for b in tracked:
            bx1, by1, bx2, by2 = b["box"]
            x1, y1, x2, y2 = (int(v * s) for v in (bx1, by1 + dy_draw, bx2, by2 + dy_draw))
            if not b["confirmed"]:
                color = COLOR_PENDING
                status = f"? {b['class_name']} {b['confidence']:.2f} ({b['hits']}/{CONFIRM_FRAMES})"
            elif b["class_id"] == REJECT_CLASS:
                color = COLOR_REJECT
                status = f"REJECT {b['confidence']:.2f}"
            else:
                color = COLOR_GOOD
                status = f"OK {b['class_name']} {b['confidence']:.2f}"
            cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
            cv2.putText(frame, status, (x1, max(y1 - 10, 10)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 2)

        fps_counter += 1
        if time.time() - fps_timer >= 1.0:
            current_fps = fps_counter / (time.time() - fps_timer)
            fps_counter, fps_timer = 0, time.time()
            syslog.debug("[FPS] %.1f", current_fps)

    good_n, rej_n = tracker.counts[0], tracker.counts[1]

    # ── LCD: FEEDING / SORTING status (camera errors overlay it) ────────────
    # 16 columns max.
    now = time.time()
    if not cam_paused and now - last_lcd >= LCD_INTERVAL:
        last_lcd = now
        if state == "FEEDING":
            lcd_show("Emergency Stop" if estop_paused else "Feeding",
                     f"G:{good_n} R:{rej_n}")
        else:                                   # SORTING (both stages)
            lcd_show("Emergency Stop" if estop_paused else "Sorting",
                     f"G:{good_n} R:{rej_n}")

    if SHOW_PREVIEW and frame is not None:
        pending_n = sum(1 for b in tracked if not b["confirmed"])
        cv2.putText(frame, f"Confirmed G:{good_n} R:{rej_n}  Pending: {pending_n}",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)
        cv2.rectangle(frame, (zx0, zy0), (zx0 + zw, zy0 + zh), (255, 255, 0), 1)
        line_px = int(line_y * s)
        cv2.line(frame, (zx0, line_px), (zx0 + zw, line_px), (255, 255, 255), 2)
        view = frame
        if frame.shape[1] > PREVIEW_WIDTH:      # display only; detection uses the full frame
            sc = PREVIEW_WIDTH / frame.shape[1]
            view = cv2.resize(frame, None, fx=sc, fy=sc, interpolation=cv2.INTER_AREA)
        cv2.imshow("Cacao Pulp Detection", view)
        if cv2.waitKey(1) == ord("q"):
            break

    if cap is None:
        time.sleep(0.02)    # no-model mode: nothing to read, don't spin

# ─── Cleanup (GPIO.cleanup must be last) ─────────────────────────────────────
syslog.info("[STOP] Main loop ended (%s) - cleaning up",
            "Shutdown button" if shutdown_requested else "signal / quit key")
if state != "IDLE":
    log_batch_end("program stopped")
stop_event.set()
if inference_thread is not None:
    inference_thread.join(timeout=3.0)
motors_off()
cleanup_motors()
cleanup_rejector()
if cap is not None:
    cap.release()
if SHOW_PREVIEW:
    cv2.destroyAllWindows()
if lcd_ok:
    if shutdown_requested:
        # Do not clear the LCD: keep the shutdown message visible until the
        # Raspberry Pi powers off.
        lcd_show("Shutting Down", "Please wait...")
    else:
        lcd_clear()
        lcd_show("Power Off")
cleanup_buttons()
syslog.info("[STOP] Cleanup complete - relays off, GPIO released. Stopped.")

if shutdown_requested:
    # Needs root (service running as root) or a passwordless sudo rule.
    syslog.warning("[SHUTDOWN] running: sudo -n shutdown -h now")
    r = subprocess.run(["sudo", "-n", "shutdown", "-h", "now"],
                       capture_output=True, text=True)
    if r.returncode != 0:
        log_error(f"[SHUTDOWN] failed: {r.stderr.strip()}")
