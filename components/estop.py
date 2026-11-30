# components/estop.py: emergency stop inputs. Two independent inputs, OR-combined.
# Each input has its OWN contact-type setting and its OWN timing.
#
# 1) Emergency stop BUTTON on GPIO5 (pin 29, GND at pin 30), internal pull-up.
#    ESTOP_NORMALLY_CLOSED = True (current): NC contact.
#        Not pressed -> contact closed -> pin LOW  -> run
#        Pressed     -> contact open   -> pin HIGH -> STOP
#        Wire broken -> pin HIGH                   -> STOP (fail-safe)
#    ESTOP_NORMALLY_CLOSED = False: plain NO push button (broken wire NOT detected).
#
# 2) ENABLE SWITCH on GPIO6 (pin 31, GND at pin 30 or 34), internal pull-up.
#    ENABLE_NORMALLY_CLOSED = True (current): NC contact.
#        Closed to GND -> pin LOW  -> run allowed
#        Opened        -> pin HIGH -> STOP
#        Wire broken / unplugged -> pin HIGH -> STOP (fail-safe)
#
# estop_active() is True if EITHER input asks for a stop. estop_cause() says
# which one (the button wins if both).
#
# FILTER (per input): a time-based integrator, not a plain debounce.
#   score rises with real time while the pin reads the STOP level and falls
#   while it reads the RUN level, clamped to 0..max(RELEASE, STOP).
#   - STOP counts when the score reaches *_STOP_SEC while reading stop level.
#       0.0 = the first stop-level sample stops. A short value (0.05) ignores
#       isolated noise blips at rest but still stops on a real press, even if
#       the contact flutters during the press.
#   - STOP clears when the score has drained to 0, i.e. after about
#       *_RELEASE_SEC of net run-level readings. Flutter while pressed cannot
#       clear it early.
# Both inputs must be clear before normal relay behavior resumes.
# This module does not call GPIO.cleanup(); cleanup_buttons() does that last.

import time

import RPi.GPIO as GPIO

# ─── TEMPORARY TEST SWITCHES ─────────────────────────────────────────────────
# True = the e-stop BUTTON is ignored (the enable switch still works).
# Set back to False after testing, otherwise the button does nothing!
ESTOP_BUTTON_DISABLED = False
# True = print every stop/clear transition with the input name (console/journal).
ESTOP_DEBUG = False

# Emergency stop BUTTON (GPIO5): NC contact
ESTOP_PIN = 5
ESTOP_NORMALLY_CLOSED = True
ESTOP_STOP_SEC = 0.5               # ignore isolated blips; real press still stops fast
ESTOP_RELEASE_SEC = 0.5             # drain time before the stop clears (try 0.2-0.5)

# ENABLE switch (GPIO6): NC contact
ENABLE_PIN = 6                      # BCM 6 = physical pin 31
ENABLE_NORMALLY_CLOSED = True
ENABLE_STOP_SEC = 0.0               # immediate
ENABLE_RELEASE_SEC = 0.05

# Longest time credited to one poll, so a stalled main loop (slow inference)
# can't turn a single sample into a big jump in the score.
MAX_DT_SEC = 0.05

_BUTTON_STOP_LEVEL = GPIO.HIGH if ESTOP_NORMALLY_CLOSED else GPIO.LOW
ENABLE_STOP_LEVEL = GPIO.HIGH if ENABLE_NORMALLY_CLOSED else GPIO.LOW


class _Input:
    def __init__(self, name, pin, stop_level, stop_sec=0.0, release_sec=0.05):
        self.name = name
        self.pin = pin
        self.stop_level = stop_level
        self.stop_sec = stop_sec
        self.release_sec = release_sec
        self.limit = max(release_sec, stop_sec)
        self.active = True          # assume stopped until the pin proves healthy
        self.score = self.limit
        self.last = None

    def setup(self):
        GPIO.setup(self.pin, GPIO.IN, pull_up_down=GPIO.PUD_UP)
        self.active = GPIO.input(self.pin) == self.stop_level
        self.score = self.limit if self.active else 0.0
        self.last = time.time()

    def poll(self):
        now = time.time()
        dt = min(max(now - self.last, 0.0), MAX_DT_SEC)
        self.last = now
        was = self.active
        if GPIO.input(self.pin) == self.stop_level:
            self.score = min(self.score + dt, self.limit)
            if self.score >= self.stop_sec:
                self.active = True
        else:
            self.score = max(self.score - dt, 0.0)
            if self.score <= 0.0:
                self.active = False
        if ESTOP_DEBUG and self.active != was:
            print(f"[ESTOP] {self.name}: {'STOP' if self.active else 'clear'}")
        return self.active


_button = _Input("button", ESTOP_PIN, _BUTTON_STOP_LEVEL, ESTOP_STOP_SEC, ESTOP_RELEASE_SEC)
_enable = _Input("enable", ENABLE_PIN, ENABLE_STOP_LEVEL, ENABLE_STOP_SEC, ENABLE_RELEASE_SEC)


def setup_estop():
    if GPIO.getmode() is None:
        GPIO.setmode(GPIO.BCM)
    _button.setup()
    _enable.setup()
    if ESTOP_BUTTON_DISABLED:
        print("[ESTOP] WARNING: e-stop BUTTON is DISABLED for testing "
              "(ESTOP_BUTTON_DISABLED = True in components/estop.py)")


def estop_active():
    """True while the emergency stop button is pressed OR the enable switch is
    in its stop state. Non-blocking: call it every loop pass."""
    b = _button.poll()          # poll both, no short-circuit
    e = _enable.poll()
    if ESTOP_BUTTON_DISABLED:
        b = False
    return b or e


def estop_cause():
    """Why the system is stopped, as of the last estop_active() call:
    "button" (emergency stop pressed), "enable" (enable switch open),
    or None. If both are active the button is reported."""
    if _button.active and not ESTOP_BUTTON_DISABLED:
        return "button"
    if _enable.active:
        return "enable"
    return None
