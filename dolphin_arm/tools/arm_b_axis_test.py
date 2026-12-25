#!/usr/bin/env python3
"""Run the firmware mode-10 single-axis B (large arm) test exactly once."""

import argparse
import sys
import time

import serial

from arm_serial_test import ArmLink, find_port


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="COM port; STM32 CDC is auto-detected")
    parser.add_argument("--confirm", action="store_true")
    parser.add_argument("--timeout", type=float, default=150.0)
    args = parser.parse_args()
    if not args.confirm:
        print(
            "Refusing to move: clear the arm area and check servo power, then add --confirm.",
            file=sys.stderr,
        )
        return 2

    try:
        port_name = find_port(args.port)
        print("serial:", port_name)
        link = ArmLink(port_name, args.timeout)
        try:
            # Mode 10 announces: READY A/B/C/G
            deadline = time.monotonic() + 5.0
            ready = False
            while time.monotonic() < deadline:
                line = link.read_line(0.25)
                if not line:
                    continue
                print("arm:", line)
                if line.startswith("READY"):
                    ready = True
                    break
            if not ready:
                raise RuntimeError("timeout waiting for mode-10 READY")

            print("host: B (single byte)")
            link.port.write(b"B")
            deadline = time.monotonic() + args.timeout
            started = False
            while time.monotonic() < deadline:
                line = link.read_line(0.25)
                if not line:
                    continue
                print("arm:", line)
                if line == "START B":
                    started = True
                elif line == "DONE":
                    if not started:
                        raise RuntimeError("DONE arrived without START B")
                    print("B-axis test finished safely.")
                    return 0
                elif line.startswith("ERROR"):
                    raise RuntimeError("firmware reported %s" % line)
            raise RuntimeError("timeout waiting for B-axis test completion")
        finally:
            link.close()
    except Exception as exc:
        print("ERROR:", exc, file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
