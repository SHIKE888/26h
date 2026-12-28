"""Find rail level with slow TILT ramps from a centered ball.

Requires firmware with TILT <cdeg> and SHAFT commands in F1 IDLE.
Each ramp recenters with F3, switches to F1, then steps the commanded shaft
angle until the ball starts rolling. Midpoint of positive/negative breakaway
angles cancels symmetric dry friction.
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
        end = time.monotonic() + 40
        next_rearm = time.monotonic()
        while time.monotonic() < end:
            if time.monotonic() >= next_rearm:
                send("MODE F3")
                next_rearm = time.monotonic() + 8
                time.sleep(0.15)
            st = status()
            if st and st["mode"] == 3 and st["state"] == "IDLE" and st["ready"] == 1 and st["fault"] == 0:
                return st
            if st and st["mode"] == 3 and st["fault"] != 0:
                send("MODE F3")
                time.sleep(0.15)
            time.sleep(0.08)
        raise RuntimeError(f"recenter timeout {st}")

    def ramp(start, step, limit):
        st = recenter()
        xr = st["x"]
        send("MODE F1")
        time.sleep(0.02)
        send(f"TILT {start}")
        time.sleep(0.6)
        st = status()
        if not st:
            raise RuntimeError("no status after tilt")
        x0 = st["x"]
        theta = start
        moved = 0
        while True:
            theta += step
            if (step > 0 and theta > limit) or (step < 0 and theta < limit):
                print(f"ramp start={start} step={step}: no roll up to {limit}", flush=True)
                return None
            reply = send(f"TILT {theta}")
            time.sleep(0.45)
            st = status()
            if st and st["x"] < 65535:
                d = (st["x"] - x0) * (1 if step > 0 else -1)
                if d >= 6:
                    moved += 1
                    if moved >= 2:
                        shaft = send("SHAFT")
                        sm = re.search(r"SHAFT=(-?\d+)", shaft)
                        print(f"ramp start={start} step={step}: roll at tilt {theta:+d} "
                              f"readyX={xr} x0={x0} x={st['x']} reply={reply} "
                              f"shaft={sm.group(1) if sm else '?'}", flush=True)
                        return theta, int(sm.group(1)) if sm else None
                else:
                    moved = 0
            else:
                moved = 0

    pos_results, neg_results = [], []
    for _ in range(2):
        r = ramp(-250, 10, 900)
        if r:
            pos_results.append(r)
    for _ in range(2):
        r = ramp(-150, -10, -900)
        if r:
            neg_results.append(r)
    if not pos_results or not neg_results:
        print("incomplete")
        return 1
    p = sum(t for t, _ in pos_results) / len(pos_results)
    n = sum(t for t, _ in neg_results) / len(neg_results)
    print(f"positive {p:+.1f} cdeg {pos_results}")
    print(f"negative {n:+.1f} cdeg {neg_results}")
    print(f"level midpoint {(p + n) / 2:+.1f} cdeg")
    port.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
