#!/usr/bin/env python3
"""Standalone MC02 arm test and mode-10 axis tool over its USB CDC serial port.

This tool does not use ROS. It never retries a motion command automatically.
"""

import argparse
import sys
import time


STM32_VID = 0x0483
STM32_PID = 0x5740
BAUDRATE = 115200


def _require_serial():
    try:
        import serial
        from serial.tools import list_ports
    except ImportError as exc:
        raise RuntimeError("pyserial is not installed") from exc
    return serial, list_ports


def find_port(explicit_port):
    _, list_ports = _require_serial()
    matches = [
        port.device
        for port in list_ports.comports()
        if port.vid == STM32_VID and port.pid == STM32_PID
    ]
    if explicit_port:
        if matches and explicit_port not in matches:
            print("Warning: %s is not the detected STM32 CDC port %s" % (explicit_port, matches))
        return explicit_port
    if not matches:
        raise RuntimeError(
            "No STM32 USB CDC port found. Check the USB-C data cable and MCU power."
        )
    if len(matches) > 1:
        raise RuntimeError(
            "Multiple STM32 CDC ports found: %s. Use --port." % ", ".join(matches)
        )
    return matches[0]


class ArmLink:
    def __init__(self, port_name, timeout=90.0):
        serial, _ = _require_serial()
        self.port_name = port_name
        self.timeout = timeout
        self.rx = bytearray()
        self.port = serial.Serial(port_name, BAUDRATE, timeout=0.05)
        self.port.rts = False
        self.port.dtr = False
        time.sleep(0.1)
        self.port.dtr = True

    def close(self):
        self.port.close()

    def read_line(self, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            chunk = self.port.read(1)
            if not chunk:
                continue
            self.rx.extend(chunk)
            if chunk == b"\n":
                line = bytes(self.rx).decode("ascii", errors="ignore").strip()
                self.rx.clear()
                return line
        return None

    def wait_ready(self, timeout=5.0, prefix=False):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            line = self.read_line(min(0.25, max(0.0, deadline - time.monotonic())))
            if not line:
                continue
            print("arm:", line)
            if (line.startswith("READY") if prefix else line == "READY"):
                # Consume a possible duplicate READY produced by line-state events.
                time.sleep(0.15)
                while self.read_line(0.03) is not None:
                    pass
                return line
            if line.startswith("ERROR"):
                raise RuntimeError("arm returned %s before READY" % line)
        raise RuntimeError("timeout waiting for READY")

    def exchange(self, command, timeout=None):
        timeout = self.timeout if timeout is None else timeout
        print("host:", command)
        self.port.write((command + "\r\n").encode("ascii"))
        deadline = time.monotonic() + timeout
        started = False
        while time.monotonic() < deadline:
            line = self.read_line(min(0.25, max(0.0, deadline - time.monotonic())))
            if not line:
                continue
            print("arm:", line)
            if line == "READY":
                continue
            if line == "START":
                started = True
                continue
            if line == "DONE":
                if not started:
                    raise RuntimeError("DONE arrived without START")
                return
            if line == "ABORT" or line.startswith("ERROR"):
                raise RuntimeError("command stopped: %s" % line)
        raise RuntimeError("timeout waiting for command completion")

    def clear_state(self, timeout=3.0):
        print("host: CLEAR")
        self.port.write(b"CLEAR\r\n")
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            line = self.read_line(min(0.25, max(0.0, deadline - time.monotonic())))
            if not line:
                continue
            print("arm:", line)
            if line == "CLEARED":
                return
            if line.startswith("ERROR"):
                raise RuntimeError("clear failed: %s" % line)
        raise RuntimeError("timeout waiting for CLEARED")


def open_and_ready(args, prefix=False):
    port_name = find_port(args.port)
    print("serial:", port_name)
    link = ArmLink(port_name, args.timeout)
    link.wait_ready(prefix=prefix)
    return link


def command_status(args):
    link = open_and_ready(args)
    try:
        # PING is intentionally unsupported and must not initiate motion.
        try:
            link.exchange("PING", timeout=3.0)
        except RuntimeError as exc:
            if "ERROR COMMAND" not in str(exc):
                raise
            print("result: bidirectional communication OK; PING was rejected without motion")
    finally:
        link.close()


def command_pick(args):
    if not args.confirm:
        raise RuntimeError(
            "Refusing to move: confirm the cube position and clear arm area, then add --confirm."
        )
    link = open_and_ready(args)
    try:
        link.exchange("PICK %.1f %.1f %.1f" % (args.x, args.y, args.z))
        print("PICK finished. The gripper is kept closed; inspect the grasp visually.")
    finally:
        link.close()


def command_clear(args):
    link = open_and_ready(args)
    try:
        link.clear_state()
        print("CLEAR finished: holding and abort state were cleared without moving servos.")
    finally:
        link.close()


def command_place(args):
    if not args.confirm:
        raise RuntimeError("Refusing to move: add --confirm after checking the place area.")
    link = open_and_ready(args)
    try:
        link.exchange("PLACE %.1f %.1f %.1f" % (args.x, args.y, args.z))
        print("PLACE finished. The gripper has released the cube.")
    finally:
        link.close()


def command_reset(args):
    if not args.confirm:
        raise RuntimeError("Refusing to move: clear the arm area, then add --confirm.")
    link = open_and_ready(args)
    try:
        link.exchange("RESET")
        print("RESET finished. The arm has returned to its home pose.")
    finally:
        link.close()


def command_axis(args):
    axis = args.axis.upper()
    if not args.confirm:
        raise RuntimeError(
            "Refusing to move: clear the arm area, check servo power, then add --confirm."
        )
    link = open_and_ready(args, prefix=True)
    try:
        print("host: %s (single byte)" % axis)
        link.port.write(axis.encode("ascii"))
        deadline = time.monotonic() + args.timeout
        started = False
        while time.monotonic() < deadline:
            line = link.read_line(min(0.25, max(0.0, deadline - time.monotonic())))
            if not line:
                continue
            print("arm:", line)
            if line == "START %s" % axis:
                started = True
            elif line == "DONE":
                if not started:
                    raise RuntimeError("DONE arrived without START %s" % axis)
                print("Axis %s test finished. Inspect physical motion visually." % axis)
                return
            elif line.startswith("ERROR"):
                raise RuntimeError("firmware reported %s" % line)
        raise RuntimeError("timeout waiting for axis %s test completion" % axis)
    finally:
        link.close()


def add_coordinates(parser):
    parser.add_argument("--x", type=float, default=-230.0, help="arm X in mm")
    parser.add_argument("--y", type=float, default=72.5, help="arm Y in mm")
    parser.add_argument("--z", type=float, default=0.0, help="arm Z in mm")
    parser.add_argument("--confirm", action="store_true")


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="COM port or /dev/ttyACM0; auto-detects USB CDC")
    parser.add_argument("--timeout", type=float, default=90.0)
    subparsers = parser.add_subparsers(dest="command", required=True)

    status = subparsers.add_parser("status", help="read READY and test RX/TX without motion")
    status.set_defaults(func=command_status)

    clear = subparsers.add_parser(
        "clear", help="clear holding/abort state without moving servos"
    )
    clear.set_defaults(func=command_clear)

    pick = subparsers.add_parser("pick", help="execute one PICK command")
    add_coordinates(pick)
    pick.set_defaults(func=command_pick)

    place = subparsers.add_parser("place", help="execute one PLACE command")
    add_coordinates(place)
    place.set_defaults(func=command_place)

    reset = subparsers.add_parser("reset", help="execute RESET to return arm to home pose")
    reset.add_argument("--confirm", action="store_true")
    reset.set_defaults(func=command_reset)

    axis = subparsers.add_parser(
        "axis", help="run firmware mode-10 single-axis test (A, B, C, or G)"
    )
    axis.add_argument("axis", choices=("A", "B", "C", "G", "a", "b", "c", "g"))
    axis.add_argument("--confirm", action="store_true")
    axis.set_defaults(func=command_axis)

    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        args.func(args)
    except Exception as exc:
        print("ERROR:", exc, file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
