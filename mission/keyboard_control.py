"""Keyboard input and short motion pulses for manual robot control."""

import os
import sys
import time

try:
    import termios
    import tty
except ImportError:  # pragma: no cover - only used on the Linux robot
    termios = None
    tty = None

try:
    import msvcrt
except ImportError:  # pragma: no cover - only used on Windows
    msvcrt = None


class KeyboardInputError(RuntimeError):
    pass


class ManualMotionState:
    """Turn repeated terminal WASD bytes into bounded motion pulses."""

    MOTION_KEYS = frozenset("wasd")

    def __init__(self, pulse_timeout_s):
        pulse_timeout_s = float(pulse_timeout_s)
        if pulse_timeout_s <= 0.0:
            raise ValueError("pulse_timeout_s must be positive")
        self.pulse_timeout_s = pulse_timeout_s
        self._deadlines = {key: 0.0 for key in self.MOTION_KEYS}

    def press(self, key, now):
        key = key.lower()
        if key in self.MOTION_KEYS:
            self._deadlines[key] = float(now) + self.pulse_timeout_s
            return True
        if key == " ":
            self.clear()
            return True
        return False

    def clear(self):
        for key in self._deadlines:
            self._deadlines[key] = 0.0

    def velocity(self, now, forward_speed, lateral_speed):
        now = float(now)
        active = {
            key
            for key, deadline in self._deadlines.items()
            if deadline > now
        }
        forward = (1 if "w" in active else 0) - (1 if "s" in active else 0)
        left = (1 if "a" in active else 0) - (1 if "d" in active else 0)
        return (
            forward * float(forward_speed),
            left * float(lateral_speed),
        )


class KeyboardInput:
    """Read single key presses without requiring Enter.

    Linux uses cbreak mode so Ctrl-C still raises KeyboardInterrupt while
    ordinary keys are returned immediately. Windows uses msvcrt for local
    development and tests.
    """

    def __init__(self):
        self._fd = None
        self._saved_settings = None

    def __enter__(self):
        if os.name == "nt":
            if msvcrt is None:
                raise KeyboardInputError("msvcrt is unavailable")
            return self
        if termios is None or tty is None:
            raise KeyboardInputError("terminal keyboard support is unavailable")
        try:
            self._fd = sys.stdin.fileno()
            if not os.isatty(self._fd):
                raise KeyboardInputError(
                    "manual mode requires an interactive terminal (TTY)"
                )
            self._saved_settings = termios.tcgetattr(self._fd)
            tty.setcbreak(self._fd)
        except KeyboardInputError:
            raise
        except Exception as exc:
            raise KeyboardInputError(
                "cannot configure terminal keyboard input: %s" % exc
            )
        return self

    def __exit__(self, exc_type, exc, traceback):
        if self._fd is not None and self._saved_settings is not None:
            termios.tcsetattr(
                self._fd, termios.TCSADRAIN, self._saved_settings
            )
        self._fd = None
        self._saved_settings = None
        return False

    def read(self, timeout):
        timeout = max(0.0, float(timeout))
        if os.name == "nt":
            return self._read_windows(timeout)
        return self._read_posix(timeout)

    def drain(self):
        while self.read(0.0):
            pass

    def _read_posix(self, timeout):
        import select

        if self._fd is None:
            raise KeyboardInputError("keyboard input is not open")
        try:
            readable, _, _ = select.select([self._fd], [], [], timeout)
            if not readable:
                return ""
            data = os.read(self._fd, 64)
        except OSError as exc:
            raise KeyboardInputError("cannot read keyboard input: %s" % exc)
        return data.decode("utf-8", errors="ignore")

    def _read_windows(self, timeout):
        deadline = time.monotonic() + timeout
        while True:
            chars = []
            while msvcrt.kbhit():
                char = msvcrt.getwch()
                if char in ("\x00", "\xe0"):
                    if msvcrt.kbhit():
                        msvcrt.getwch()
                    continue
                if char == "\x03":
                    raise KeyboardInterrupt
                chars.append(char)
            if chars or time.monotonic() >= deadline:
                return "".join(chars)
            time.sleep(min(0.01, max(0.0, deadline - time.monotonic())))
