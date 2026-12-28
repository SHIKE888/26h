"""Return to A if needed, ACK, optional SET, MODE F3 and wait READY=1.

Usage: python tools/prep_f3.py [--bias -50] [--set "KP 260"]
Assumes the car is stationary on track (HOLD F3/F1 or IDLE).
"""
import argparse
import re
import sys
import time
import serial

STATUS_RE = re.compile(r"^OK F(\d) (IDLE|RUN|HOLD|ESTOP|CAL|ZERO|SAMPLE) READY=(\d+) "
                       r"FAULT=(\d+) FAIL=(\d+) MS=(\d+) MM=(-?\d+) X=(\d+) AGE=(\d+) "
                       r"ANG=(-?\d+) MASK=(\d+) A=(-?\d+) B=(-?\d+)$")


def request(port, cmd, timeout=1.5):
    port.timeout = timeout
    port.write(cmd.encode("ascii") + b"\n")
    data = port.read_until(b"\n", 224)
    if not data.endswith(b"\n"):
        raise IOError(f"no reply to {cmd}")
    return data.decode("ascii", "replace").strip()


def status(port, tries=3):
    for _ in range(tries):
        try:
            line = request(port, "STATUS", 1.0)
            m = STATUS_RE.match(line)
            if m:
                keys = "mode state ready fault fail ms mm x age ang mask a b".split()
                d = {k: (m.group(i + 1) if k == "state" else int(m.group(i + 1)))
                     for i, k in enumerate(keys)}
                return d
        except (IOError, OSError):
            time.sleep(0.05)
    raise IOError("no STATUS")


def wait_until(port, predicate, timeout, desc):
    end = time.monotonic() + timeout
    last = None
    while time.monotonic() < end:
        try:
            st = status(port)
            last = st
            if predicate(st):
                return st
        except IOError:
            pass
        time.sleep(0.15)
    raise TimeoutError(f"timeout waiting {desc}: {last}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM8")
    ap.add_argument("--bias", type=int)
    ap.add_argument("--set", action="append", default=[])
    ap.add_argument("--timeout", type=float, default=12.0)
    args = ap.parse_args()

    with serial.Serial(args.port, 115200, timeout=1.5, write_timeout=1) as port:
        port.reset_input_buffer()
        st = status(port)
        print("start", st, flush=True)
        if st["state"] == "HOLD" and st["mode"] == 3:
            for _ in range(3):
                try:
                    request(port, "RETURN F3", 1.0)
                    break
                except (IOError, OSError):
                    pass
            st = wait_until(port, lambda s: s["mode"] == 1 and s["state"] in ("RUN", "HOLD"),
                            args.timeout, "return run")
            print("return", st, flush=True)
        # wait for F1 return to finish; already IDLE means nothing to do
        if st["mode"] == 1 and st["state"] == "RUN":
            st = wait_until(port, lambda s: s["state"] in ("HOLD", "ESTOP"), args.timeout, "return hold")
            st = wait_until(port, lambda s: s["a"] == 0 and s["b"] == 0, 3.0, "stop")
            print("parked", st, flush=True)
        # ACK to IDLE
        if st["state"] in ("HOLD", "ESTOP"):
            for _ in range(3):
                try:
                    request(port, "ACK", 1.0)
                except (IOError, OSError):
                    pass
                try:
                    st = wait_until(port, lambda s: s["state"] == "IDLE", 2.0, "idle")
                    break
                except TimeoutError:
                    pass
            print("idle", st, flush=True)
        if st["state"] != "IDLE":
            raise RuntimeError(f"not IDLE: {st}")
        # parameters
        if args.bias is not None:
            args.set.append(f"BIAS {args.bias}")
        for item in args.set:
            for _ in range(3):
                try:
                    reply = request(port, f"SET {item}", 1.0)
                    print("SET", item, "->", reply, flush=True)
                    if reply.startswith("OK "):
                        break
                except (IOError, OSError):
                    pass
                time.sleep(0.05)
        if args.set:
            for _ in range(3):
                try:
                    print("GET", request(port, "GET", 1.0), flush=True)
                    break
                except (IOError, OSError):
                    pass
        # Enter F3; log_run.py --wait-ready waits for READY and re-arms if stuck.
        for _ in range(3):
            try:
                request(port, "MODE F3", 1.0)
                break
            except (IOError, OSError):
                time.sleep(0.05)
        time.sleep(0.1)
        print("armed", status(port), flush=True)


if __name__ == "__main__":
    sys.exit(main())
