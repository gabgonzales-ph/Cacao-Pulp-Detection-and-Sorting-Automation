# components/buttons.py
# Start button    : GPIO27 (one leg to the pin, one leg to GND, internal pull-up).
# Shutdown button : GPIO17 (same wiring). Read HERE, so the kernel gpio-shutdown
#                   overlay must be removed from /boot/firmware/config.txt,
#                   otherwise any press powers the Pi off.
#
# Both buttons are polled and never block. Call start_pressed() and
# shutdown_event() on every pass of the main loop.
#
# Shutdown button behaviour (see shutdown_event):
#   during FEEDING / SORTING : a plain press, acted on at RELEASE, = "abort"
#   during IDLE              : hold SHUTDOWN_HOLD_SEC = "hold" (safe shutdown)

import time
import RPi.GPIO as GPIO

START_BUTTON_PIN = 27
SHUTDOWN_BUTTON_PIN = 17
DEBOUNCE_SEC = 0.05
SHUTDOWN_HOLD_SEC = 2.0

# Start-button state
_start_pending_since = None   # when the pin first read LOW (debounce timer)
_start_latched = False        # press already reported; wait for release

# Shutdown-button state
_sd_latched = False           # held at boot: ignore until released
_sd_pending_since = None      # when the pin first read LOW (press debounce)
_sd_down = False              # a debounced press is in progress
_sd_down_since = 0.0          # when that press began
_sd_began_idle = False        # the press began while IDLE
_sd_hold_reported = False
_sd_release_since = None      # when the pin first read HIGH (release debounce)


def setup_buttons():
    global _start_latched, _sd_latched
    GPIO.setwarnings(False)
    GPIO.setmode(GPIO.BCM)
    GPIO.setup(START_BUTTON_PIN, GPIO.IN, pull_up_down=GPIO.PUD_UP)
    GPIO.setup(SHUTDOWN_BUTTON_PIN, GPIO.IN, pull_up_down=GPIO.PUD_UP)
    # If a button is already held (or shorted) at boot, require a release first.
    _start_latched = GPIO.input(START_BUTTON_PIN) == GPIO.LOW
    _sd_latched = GPIO.input(SHUTDOWN_BUTTON_PIN) == GPIO.LOW


def start_pressed():
    """Non-blocking. True once per physical press, when a debounced press begins.
    The button must be released before it can fire again."""
    global _start_pending_since, _start_latched
    now = time.time()

    if GPIO.input(START_BUTTON_PIN) != GPIO.LOW:           # released
        _start_pending_since = None
        _start_latched = False
        return False

    if _start_latched:                                     # still held, already reported
        return False

    if _start_pending_since is None:
        _start_pending_since = now
        return False
    if now - _start_pending_since >= DEBOUNCE_SEC:
        _start_latched = True
        _start_pending_since = None
        return True
    return False


def shutdown_event(in_idle):
    """Poll the shutdown button. Never blocks. Call it on EVERY loop pass,
    with in_idle=True while IDLE and in_idle=False otherwise. Returns:
         "abort" - once, when a press that BEGAN during a batch is released
                   while still in a batch (FEEDING / SORTING, any sub-state)
         "hold"  - once, after SHUTDOWN_HOLD_SEC of holding, but only if the
                   press began in IDLE and the system is still in IDLE
         None    - nothing new
    A press that began during a batch never becomes a shutdown (it is ignored
    if the batch ends while it is still held, and nothing fires on its
    release). A short press in IDLE does nothing."""
    global _sd_latched, _sd_pending_since, _sd_down, _sd_down_since
    global _sd_began_idle, _sd_hold_reported, _sd_release_since
    now = time.time()
    low = GPIO.input(SHUTDOWN_BUTTON_PIN) == GPIO.LOW

    if _sd_latched:                                        # held at boot
        if not low:
            _sd_latched = False
        return None

    if not _sd_down:                                       # waiting for a press
        if not low:
            _sd_pending_since = None
            return None
        if _sd_pending_since is None:
            _sd_pending_since = now
            return None
        if now - _sd_pending_since >= DEBOUNCE_SEC:        # debounced press begins
            _sd_down = True
            _sd_down_since = now
            _sd_began_idle = in_idle
            _sd_hold_reported = False
            _sd_release_since = None
            _sd_pending_since = None
        return None

    if low:                                                # press in progress
        _sd_release_since = None
        if (in_idle and _sd_began_idle and not _sd_hold_reported
                and now - _sd_down_since >= SHUTDOWN_HOLD_SEC):
            _sd_hold_reported = True
            return "hold"
        return None

    # Pin is HIGH while a press was in progress: debounce the release.
    if _sd_release_since is None:
        _sd_release_since = now
        return None
    if now - _sd_release_since < DEBOUNCE_SEC:
        return None

    began_idle = _sd_began_idle
    _sd_down = False
    _sd_release_since = None
    _sd_hold_reported = False
    if not began_idle and not in_idle:
        return "abort"
    return None


def cleanup_buttons():
    """Calls GPIO.cleanup(). Must be the LAST thing in the cleanup sequence."""
    GPIO.cleanup()