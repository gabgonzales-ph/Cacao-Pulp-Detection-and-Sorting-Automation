# components/rejector.py
# Reject servo on GPIO12 (hardware PWM0).
# Primary: kernel hardware PWM via /sys/class/pwm (jitter-free, no daemon).
#   One-time setup: add this line to /boot/firmware/config.txt and reboot:
#       dtoverlay=pwm,pin=12,func=4
# Fallback: RPi.GPIO software PWM (50 Hz) if hardware PWM is not available.
# Rejects are queued with an optional delay (camera-to-kicker travel time) and
# fired one at a time by a single worker thread, so kicks can never overlap.
#
# TUNE on the mounted arm: REST_ANGLE, KICK_ANGLE, MOVE_SEC, HOLD_SEC, REST_SEC.

import glob
import os
import threading
import time
import RPi.GPIO as GPIO

SERVO_PIN = 12
REST_ANGLE = 180     # arm clear of the belt
KICK_ANGLE = 50    # arm pushed across the belt (mirrored: was 0)
MOVE_SEC = 0.20     # time allowed for the arm to reach the kick position
HOLD_SEC = 0.15     # time held at the kick position
REST_SEC = 0.30     # time allowed to return to rest (longer so it always arrives)

PWM_PERIOD_NS = 20_000_000      # 50 Hz
PWM_CHANNEL = 0                 # GPIO12 = PWM0

_hw = None                  # _SysfsPWM instance (None = software fallback)
_pwm = None                 # RPi.GPIO PWM object (fallback only)
_queue = []                 # due times (time.monotonic())
_lock = threading.Lock()
_stop = threading.Event()
_worker = None


def _pulse_us(angle):
    return 500 + angle / 180.0 * 2000        # 0 deg = 500 us, 90 = 1500, 180 = 2500


def _duty(angle):
    return 2.5 + angle / 18.0                # 0 deg = 2.5, 90 deg = 7.5, 180 deg = 12.5


class _SysfsPWM:
    """Kernel hardware PWM channel via /sys/class/pwm."""

    def __init__(self, channel=PWM_CHANNEL):
        chips = sorted(glob.glob("/sys/class/pwm/pwmchip*"))
        if not chips:
            raise RuntimeError("no /sys/class/pwm/pwmchip* - is the pwm overlay "
                               "in config.txt and the Pi rebooted?")
        self.chip = chips[0]
        self.path = f"{self.chip}/pwm{channel}"
        if not os.path.isdir(self.path):
            self._write(f"{self.chip}/export", channel)
        # udev can take a moment to make the new files writable.
        for _ in range(50):
            if os.access(f"{self.path}/enable", os.W_OK):
                break
            time.sleep(0.1)
        self._write(f"{self.path}/duty_cycle", 0)     # safe order if left over
        self._write(f"{self.path}/period", PWM_PERIOD_NS)
        self._write(f"{self.path}/enable", 1)

    @staticmethod
    def _write(path, value):
        with open(path, "w") as f:
            f.write(str(int(value)))

    def set_pulse_us(self, us):
        self._write(f"{self.path}/duty_cycle", us * 1000)

    def disable(self):
        try:
            self._write(f"{self.path}/duty_cycle", 0)
            self._write(f"{self.path}/enable", 0)
        except Exception:
            pass


def _drive(angle):
    if _hw is not None:
        _hw.set_pulse_us(_pulse_us(angle))
    else:
        _pwm.ChangeDutyCycle(_duty(angle))


def _release():
    # Software PWM is stopped between moves to avoid jitter. Hardware PWM is
    # clean, so it keeps holding the position (arm stays firmly at rest).
    if _hw is None:
        _pwm.ChangeDutyCycle(0)


def _move(angle, sec=MOVE_SEC):
    _drive(angle)
    time.sleep(sec)
    _release()


def _kick():
    _move(KICK_ANGLE, MOVE_SEC)
    time.sleep(HOLD_SEC)
    _move(REST_ANGLE, REST_SEC)


def _run():
    while not _stop.is_set():
        due = False
        with _lock:
            now = time.monotonic()
            for t in _queue:
                if t <= now:
                    _queue.remove(t)
                    due = True
                    break
        if due:
            _kick()
        else:
            time.sleep(0.01)


def setup_rejector():
    global _hw, _pwm, _worker
    try:
        _hw = _SysfsPWM()
        print(f"[REJECTOR] using hardware PWM ({_hw.path})")
    except Exception as e:
        _hw = None
        print(f"[REJECTOR] hardware PWM unavailable ({e}) - using software PWM "
              f"(less reliable under load)")
        GPIO.setwarnings(False)
        GPIO.setmode(GPIO.BCM)
        GPIO.setup(SERVO_PIN, GPIO.OUT)
        _pwm = GPIO.PWM(SERVO_PIN, 50)
        _pwm.start(0)
    _move(REST_ANGLE, REST_SEC)
    _stop.clear()
    _worker = threading.Thread(target=_run, daemon=True)
    _worker.start()


def schedule_kick(delay_sec=0.0):
    """Queue one kick to fire after delay_sec. Returns immediately."""
    with _lock:
        _queue.append(time.monotonic() + max(0.0, delay_sec))


def pending_kicks():
    with _lock:
        return len(_queue)


def clear_pending():
    with _lock:
        _queue.clear()


def kick_reject():
    """Immediate blocking kick (used by test_rejector.py)."""
    _kick()


def cleanup_rejector():
    """Stop the worker, return to rest, stop PWM. Does NOT call GPIO.cleanup()."""
    global _hw, _pwm
    _stop.set()
    clear_pending()
    if _worker is not None:
        _worker.join(timeout=2.0)
    try:
        if _hw is not None:
            _move(REST_ANGLE, REST_SEC)
            _hw.disable()
            _hw = None
        elif _pwm is not None:
            _move(REST_ANGLE, REST_SEC)
            _pwm.stop()
            _pwm = None
    except Exception:
        pass
