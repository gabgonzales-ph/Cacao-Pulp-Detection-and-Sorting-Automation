# components/estop.py: emergency stop inputs. Two independent inputs, OR-combined.
#
# 1) Emergency stop BUTTON on GPIO5 (pin 29, GND at pin 30), internal pull-up.
#    Set ESTOP_NORMALLY_CLOSED to match the contact you actually wired:
#
#    False (current): plain push button / NO contact.
#        Not pressed -> pin HIGH -> run
#        Pressed     -> pin LOW  -> STOP
#        NOTE: a broken or unplugged wire is NOT detected (it reads as "run").
#
#    True: NC contact between the same pins.
#        Not pressed -> contact closed -> pin LOW  -> run
#        Pressed     -> contact open   -> pin HIGH -> STOP
#        Wire broken -> pin HIGH                   -> STOP (fail-safe)
#
# 2) ENABLE SWITCH on GPIO6 (pin 31, GND at pin 30 or 34), internal pull-up.
#    Normally-open LATCHING switch, inverted logic:
#        Engaged (closed to GND) -> pin LOW  -> run allowed
#        Released (open)         -> pin HIGH -> STOP
#        Wire broken / unplugged -> pin HIGH -> STOP (fail-safe)
#    With the switch released at boot the system starts in the stopped state.
#
# estop_active() is True if EITHER input asks for a stop. estop_cause() says
# which one (the button wins if both). A stop is immediate (no debounce). A
# cleared input must read its run level for ESTOP_RELEASE_SEC before it counts,
# so contact bounce can't restart the motors. Both inputs must be clear.
# This module does not call GPIO.cleanup(); cleanup_buttons() does that last.

import time

import RPi.GPIO as GPIO

ESTOP_PIN = 5
ESTOP_NORMALLY_CLOSED = False
ESTOP_RELEASE_SEC = 0.05

ENABLE_PIN = 6                      # BCM 6 = physical pin 31
ENABLE_STOP_LEVEL = GPIO.HIGH       # switch released / wire broken = stop

_BUTTON_STOP_LEVEL = GPIO.HIGH if ESTOP_NORMALLY_CLOSED else GPIO.LOW


class _Input:
    def __init__(self, pin, stop_level):
        self.pin = pin
        self.stop_level = stop_level
        self.active = True          # assume stopped until the pin proves healthy
        self.clear_since = None

    def setup(self):
        GPIO.setup(self.pin, GPIO.IN, pull_up_down=GPIO.PUD_UP)
        self.active = GPIO.input(self.pin) == self.stop_level
        self.clear_since = None if self.active else time.time()

    def poll(self):
        if GPIO.input(self.pin) == self.stop_level:
            self.active = True
            self.clear_since = None
        elif self.active:
            now = time.time()
            if self.clear_since is None:
                self.clear_since = now
            elif now - self.clear_since >= ESTOP_RELEASE_SEC:
                self.active = False
                self.clear_since = None
        return self.active


_button = _Input(ESTOP_PIN, _BUTTON_STOP_LEVEL)
_enable = _Input(ENABLE_PIN, ENABLE_STOP_LEVEL)


def setup_estop():
    if GPIO.getmode() is None:
        GPIO.setmode(GPIO.BCM)
    _button.setup()
    _enable.setup()


def estop_active():
    """True while the emergency stop button is pressed OR the enable switch is
    released. Non-blocking: call it every loop pass."""
    b = _button.poll()          # poll both, no short-circuit
    e = _enable.poll()
    return b or e


def estop_cause():
    """Why the system is stopped, as of the last estop_active() call:
    "button" (emergency stop pressed), "enable" (enable switch released),
    or None. If both are active the button is reported."""
    if _button.active:
        return "button"
    if _enable.active:
        return "enable"
    return None