"""Find the rail level shaft angle via F3 recenter + F1 TILT breakaway tests.

Requires firmware with TILT <cdeg> and SHAFT commands in F1 IDLE.
Prints breakaway tilts in both directions; their midpoint estimates level.
"""
import re
import serial
import sys
import time

STATUS_RE = re.compile(
    r"^OK F(\d) (\w+) READY=(\d+) FAULT=(\d+) FAIL=(\d+) MS=(\d+) "
    r"MM=(-?\d+) X=(\d+) AGE=(\d+) ANG=(-?\d+) MASK=(\d+)"
)


def main():
    port = serial.Serial(sys.argv[1] if len(sys.argv) > 1 else "COM8", 115200, timeout=0.25)

    def send(cmd, timeout=0.45):
        for _ in range(4):
            port.reset_input_buffer()
            port.write((cmd + "\n").encode())
            end = time.monotonic() + timeout
            buf = b""
            while time.monotonic() < end:
                buf += port.read(256)
                if buf.endswith(b"\n"):
                    return buf.decode("ascii", "replace").strip()
            time.sleep(0.05)
        return ""

    def status():
        for _ in range(4):
            m = STATUS_RE.match(send("STATUS"))
            if m:
                return {
                    "mode": int(m.group(1)), "state": m.group(2),
                    "ready": int(m.group(3)), "fault": int(m.group(4)),
                    "fail": int(m.group(5)), "x": int(m.group(8)),
                    "age": int(m.group(9)), "ang": int(m.group(10)),
                }
            time.sleep(0.03)
        return None

    def recenter():
        st = status()
        if st and st["state"] != "IDLE":
            send("ACK")
            time.sleep(0.1)
        send("MODE F3")
        time.sleep(0.1)
        end = time.monotonic() + 30
        while time.monotonic() < end:
            st = status()
            if st and st["mode"] == 3 and st["state"] == "IDLE" and st["ready"] == 1 and st["fault"] == 0:
                return st
            if st and st["mode"] == 3 and st["fault"] != 0:
                send("MODE F3")
                time.sleep(0.2)
            time.sleep(0.08)
        raise RuntimeError(f"recenter timeout {st}")

    def trial(tilt):
        xr = recenter()["x"]
        send("MODE F1")
        time.sleep(0.02)
        reply = send(f"TILT {tilt}")
        time.sleep(0.4)
        st = status()
        xs = []
        if st:
            xs.append(st["x"])
        for _ in range(10):
            time.sleep(0.07)
            st = status()
            if st and st["x"] < 65535:
                xs.append(st["x"])
        shaft = send("SHAFT")
        base = xs[0]
        drift = xs[-1] - base
        sm = re.search(r"SHAFT=(-?\d+)", shaft)
        print(f"tilt {tilt:+5d} readyX={xr} reply={reply} shaft={sm.group(1) if sm else '?'} "
              f"x={base}..{xs[-1]} drift={drift:+d}", flush=True)
        return drift

    pos_lo, pos_hi = 100, 600
    dlo, dhi = trial(pos_lo), trial(pos_hi)
    if dhi < 6:
        pos_hi = 900
        dhi = trial(pos_hi)
    if dlo >= 6 or dhi < 6:
        print("unexpected positive bracket", dlo, dhi)
        return 1
    while pos_hi - pos_lo > 10:
        mid = (pos_lo + pos_hi) // 2
        d = trial(mid)
        if d >= 6:
            pos_hi = mid
        else:
            pos_lo = mid
    theta_pos = (pos_lo + pos_hi) / 2

    neg_lo, neg_hi = -450, -100
    dlo, dhi = trial(neg_lo), trial(neg_hi)
    if dlo > -6:
        neg_lo = -700
        dlo = trial(neg_lo)
    if dlo > -6 or dhi <= -6:
        print("unexpected negative bracket", dlo, dhi)
        return 1
    while neg_hi - neg_lo > 10:
        mid = (neg_lo + neg_hi) // 2
        d = trial(mid)
        if d <= -6:
            neg_lo = mid
        else:
            neg_hi = mid
    theta_neg = (neg_lo + neg_hi) / 2

    print(f"breakaway positive {theta_pos:+.1f} cdeg, negative {theta_neg:+.1f} cdeg, "
          f"level midpoint {(theta_pos + theta_neg) / 2:+.1f} cdeg", flush=True)
    trial(int(round((theta_pos + theta_neg) / 2)))
    port.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
