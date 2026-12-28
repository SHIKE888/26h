"""Capture 100 Hz binary state frames from the car during one command.

Usage: python tools/log_run.py --out build/f3-run.csv --timeout 12 START F3
Frames are one per 10 ms TIM1 control cycle (LOG ON/OFF, 51-byte binary).
Does not retry START/RETURN.
"""
import argparse
import csv
import re
import struct
import sys
import time
from pathlib import Path
import serial

FIELDS = ("seq t_ms state mode ready fault fail mm_mm fwd_mm yaw_mrad curve x_mm "
          "v_mm target_mm ang_cdeg feed_mdeg rawx age mask ta tb sa sb turn_x10 "
          "kp kv ff slew bias").split()


def crc16(data):
    c = 0xFFFF
    for byte in data:
        c ^= byte << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c


FRAME_LEN = 41


def decode_frame(frame):
    if frame[0] != 0xA5 or frame[1] != 0x5A:
        return None
    if crc16(frame[2:39]) != struct.unpack_from("<H", frame, 39)[0]:
        return None
    seq, = struct.unpack_from("<H", frame, 2)
    flags, fault = frame[4], frame[5]
    ms, mm = struct.unpack_from("<H H", frame, 6)
    fwd, yaw = struct.unpack_from("<h h", frame, 10)
    curve = frame[14]
    x, v, tgt, ang, feed = struct.unpack_from("<h h h h h", frame, 15)
    rawx, = struct.unpack_from("<H", frame, 25)
    age, mask = frame[27], frame[28]
    ta, tb, sa, sb, turn = struct.unpack_from("<h h h h h", frame, 29)
    return {
        "seq": seq, "t_ms": ms, "state": flags & 7, "mode": (flags >> 3) & 7,
        "ready": (flags >> 6) & 1, "fault": fault, "fail": (flags >> 7) & 1,
        "mm_mm": mm / 10.0, "fwd_mm": fwd / 10.0, "yaw_mrad": yaw, "curve": curve,
        "x_mm": x / 10.0, "v_mm": v / 10.0, "target_mm": tgt / 10.0,
        "ang_cdeg": ang, "feed_mdeg": feed, "rawx": rawx, "age": age, "mask": mask,
        "ta": ta, "tb": tb, "sa": sa, "sb": sb, "turn_x10": turn,
    }


class Decoder:
    def __init__(self):
        self.buf = bytearray()

    def feed(self, chunk):
        self.buf.extend(chunk)
        events = []
        while True:
            b = self.buf
            if not b:
                break
            s = b.find(b"\xA5\x5A")
            a = -1
            for marker in (b"OK ", b"ERR "):
                p = b.find(marker)
                if p >= 0 and (a < 0 or p < a):
                    a = p
            if a >= 0 and (s < 0 or a < s):
                end = b.find(b"\n", a)
                if end < 0:
                    break
                line = bytes(b[a:end]).rstrip(b"\r").decode("ascii", "replace")
                del b[:end + 1]
                events.append(("reply", line))
                continue
            if s < 0:
                del b[:-1]
                break
            if s > 0:
                del b[:s]
                continue
            if len(b) < FRAME_LEN:
                break
            frame = bytes(b[:FRAME_LEN])
            row = decode_frame(frame)
            if row is None:
                del b[:1]
                continue
            del b[:FRAME_LEN]
            events.append(("frame", row))
        return events


def send(port, cmd):
    port.write(cmd.encode("ascii") + b"\n")


def wait_events(port, decoder, deadline, raw, timeout=0.02):
    events = []
    while time.monotonic() < deadline:
        port.timeout = min(timeout, max(0.001, deadline - time.monotonic()))
        chunk = port.read(256)
        if chunk:
            ev = decoder.feed(chunk)
            raw.extend(ev)
            events.extend(ev)
            if ev:
                return events
        elif events:
            return events
    return events


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM8")
    ap.add_argument("--out", required=True)
    ap.add_argument("--timeout", type=float, default=12.0)
    ap.add_argument("--tail", type=float, default=0.8)
    ap.add_argument("--max-recover", type=int, default=600)
    ap.add_argument("--wait-ready", action="store_true", help="wait for F3 READY near center before LOG ON")
    ap.add_argument("--ready-timeout", type=float, default=40.0)
    ap.add_argument("--prep-f2", action="store_true", help="stop/ACK, SET, F3 recenter into +/-27 mm, MODE F2")
    ap.add_argument("--set", action="append", default=[], help="SET parameter before --prep-f2, e.g. --set 'KV 70'")
    ap.add_argument("--raw", help="optional path for decoded event log")
    ap.add_argument("command", nargs=argparse.REMAINDER)
    args = ap.parse_args()
    command = " ".join(args.command).strip().upper()
    if not command:
        ap.error("command required, e.g. START F3")

    rows, events_log = [], []
    started = False
    params = {"kp": 0, "kv": 0, "ff": 0, "slew": 0, "bias": 0}
    with serial.Serial(args.port, 115200, timeout=0.05, write_timeout=1) as port:
        if args.prep_f2:
            def get_status():
                for _ in range(5):
                    port.reset_input_buffer()
                    send(port, "STATUS")
                    port.timeout = 0.15
                    line = port.read_until(b"\n", 160).decode("ascii", "replace").strip()
                    if line.startswith("OK F"):
                        return line
                    time.sleep(0.03)
                return ""

            def wait_idle(timeout=6.0):
                end = time.monotonic() + timeout
                line = ""
                while time.monotonic() < end:
                    line = get_status()
                    if " IDLE " in line:
                        return line
                    if " HOLD " in line or " ESTOP " in line:
                        send(port, "ACK")
                        time.sleep(0.15)
                    else:
                        time.sleep(0.05)
                return line

            line = get_status()
            if " RUN " in line:
                send(port, "STOP")
                time.sleep(0.5)
            line = wait_idle()
            print("prep start:", line, flush=True)
            for item in args.set:
                for _ in range(3):
                    port.reset_input_buffer()
                    send(port, f"SET {item}")
                    port.timeout = 0.15
                    r = port.read_until(b"\n", 160).decode("ascii", "replace").strip()
                    if r.startswith("OK ") or r.startswith("ERR "):
                        print("SET", item, "->", r, flush=True)
                        break
                    time.sleep(0.05)
            send(port, "MODE F3")
            time.sleep(0.15)
            line = ""
            end = time.monotonic() + 25
            while time.monotonic() < end:
                m = re.match(r"^OK F3 IDLE .*FAULT=(\d+).*X=(\d+) AGE=(\d+)", line)
                if m:
                    fault = int(m.group(1))
                    x = int(m.group(2))
                    if fault == 0 and 340 <= x <= 500:
                        break
                    if fault != 0:
                        send(port, "MODE F3")
                        time.sleep(0.15)
                line = get_status()
                time.sleep(0.07)
            else:
                print("F2 prep recenter timeout:", line, file=sys.stderr)
                return 2
            print("prep centered:", line, flush=True)
            port.reset_input_buffer()
            send(port, "MODE F2")
            port.timeout = 0.3
            r = port.read_until(b"\n", 160).decode("ascii", "replace").strip()
            print("reply:", r, flush=True)
        for _ in range(5):
            port.reset_input_buffer()
            send(port, "GET")
            end = time.monotonic() + 0.3
            line = ""
            while time.monotonic() < end:
                port.timeout = max(0.001, end - time.monotonic())
                line = port.read_until(b"\n", 128).decode("ascii", "replace").strip()
                if line.startswith("OK KP="):
                    for kv in line[3:].split():
                        k, _, v = kv.partition("=")
                        k = k.lower()
                        if k in params:
                            params[k] = int(v)
                    print("params", params, flush=True)
                    break
            if line.startswith("OK KP="):
                break
        dec = Decoder()
        if args.wait_ready:
            overall = time.monotonic() + args.ready_timeout
            while time.monotonic() < overall:
                port.reset_input_buffer()
                send(port, "STATUS")
                port.timeout = 0.05
                line = port.read_until(b"\n", 160).decode("ascii", "replace").strip()
                if line.startswith("OK F3"):
                    if "READY=1" in line and "FAULT=0" in line:
                        print("ready", line, flush=True)
                        break
                    if "IDLE" in line and "FAULT=0" not in line:
                        send(port, "MODE F3")
                        time.sleep(0.1)
                else:
                    time.sleep(0.05)
            else:
                print("F3 READY timeout", file=sys.stderr)
                return 2
            send(port, "LOG ON")
            end = time.monotonic() + 0.25
            on = False
            while time.monotonic() < end and not on:
                for kind, val in wait_events(port, dec, min(end, time.monotonic() + 0.05), events_log):
                    if kind == "reply":
                        print("reply:", val, flush=True)
                        if val.startswith("OK LOG ON"):
                            on = True
                    elif kind == "frame":
                        rows.append(val)
                        on = True
            if not on:
                print("warning: LOG ON not confirmed", file=sys.stderr)
            send(port, command)
        else:
            got = False
            for _ in range(3):
                send(port, "LOG ON")
                end = time.monotonic() + 0.6
                while time.monotonic() < end:
                    for kind, val in wait_events(port, dec, min(end, time.monotonic() + 0.1), events_log):
                        if kind == "reply":
                            print("reply:", val, flush=True)
                            if val.startswith("OK LOG ON"):
                                got = True
                        elif kind == "frame":
                            rows.append(val)
                            got = True
                    if got:
                        break
                if got:
                    break
            if not got:
                print("no OK LOG ON / frames", file=sys.stderr)
                return 2
            send(port, command)
        deadline = time.monotonic() + args.timeout
        stop_seen = None
        while time.monotonic() < deadline:
            got_events = wait_events(port, dec, min(deadline, time.monotonic() + 0.1), events_log)
            for kind, val in got_events:
                if kind == "reply":
                    print("reply:", val, flush=True)
                    if val.startswith("ERR "):
                        print("command rejected:", val, file=sys.stderr)
                        deadline = 0
                else:
                    rows.append(val)
                    if val["state"] == 1:
                        started = True
                    if val["state"] in (2, 3):
                        if stop_seen is None:
                            stop_seen = time.monotonic()
                        elif time.monotonic() - stop_seen >= args.tail:
                            deadline = min(deadline, time.monotonic() + 0.01)
                    else:
                        stop_seen = None
        # Turn logging off and wait briefly for its reply.
        for _ in range(3):
            send(port, "LOG OFF")
            end = time.monotonic() + 0.5
            ok = False
            while time.monotonic() < end:
                for kind, val in wait_events(port, dec, min(end, time.monotonic() + 0.1), events_log):
                    if kind == "reply":
                        print("reply:", val, flush=True)
                        if val.startswith("OK LOG OFF"):
                            ok = True
                    elif kind == "frame":
                        rows.append(val)
                if ok:
                    break
            if ok:
                break
        # Fill wireless-link gaps from the car's 2048-frame history ring.
        seqs = {r["seq"] for r in rows}
        if seqs and args.max_recover > 0:
            lo, hi = min(seqs), max(seqs)
            missing = [s for s in range(lo, hi + 1) if s not in seqs]
            recovered = 0
            for s in missing[:args.max_recover]:
                for _ in range(4):
                    send(port, f"LOG GET {s}")
                    end = time.monotonic() + 0.25
                    got = False
                    while time.monotonic() < end:
                        events = wait_events(port, dec, min(end, time.monotonic() + 0.05), events_log)
                        for kind, val in events:
                            if kind == "frame" and val["seq"] == s:
                                rows.append(val)
                                recovered += 1
                                got = True
                            elif kind == "reply" and val.startswith("ERR"):
                                got = True
                        if got:
                            break
                    if got:
                        break
            print(f"recovered {recovered}/{len(missing)} missing frames", flush=True)
        uniq = {}
        for r in rows:
            uniq[r["seq"]] = r
        rows = sorted(uniq.values(), key=lambda r: r["seq"])

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    for row in rows:
        row.update(params)
    with out.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)
    if args.raw:
        with Path(args.raw).open("w") as f:
            for kind, val in events_log:
                f.write(f"{kind}\t{val}\n")
    print("frames", len(rows), "log", out)
    if len(rows) > 1:
        seqs = [r["seq"] for r in rows]
        gaps = sum(1 for i in range(1, len(seqs)) if (seqs[i] - seqs[i - 1]) & 0xFFFF != 1)
        span_s = (seqs[-1] - seqs[0]) & 0xFFFF
        print(f"seq {seqs[0]}..{seqs[-1]} gaps={gaps} span_ticks={span_s}")
    run = [r for r in rows if r["state"] == 1]
    if not started:
        print("warning: no RUN frames captured", file=sys.stderr)
    if run:
        err = [abs(r["x_mm"] - r["target_mm"]) for r in run]
        peak_v = max(abs(r["v_mm"]) for r in run)
        max_fwd = max(r["fwd_mm"] for r in run)
        min_yaw = min(r["yaw_mrad"] for r in run)
        max_yaw = max(r["yaw_mrad"] for r in run)
        print(f"run_ms={run[-1]['t_ms'] - run[0]['t_ms']} mm={run[-1]['mm_mm']} "
              f"peak_err={max(err):.1f}mm mean_err={sum(err) / len(err):.1f}mm "
              f"peak_v={peak_v:.1f}mm/s fwd_max={max_fwd:.1f} "
              f"yaw=[{min_yaw},{max_yaw}]mrad curve_max={max(r['curve'] for r in run)}")
    if rows:
        last = rows[-1]
        print("final", {k: last[k] for k in ("seq", "t_ms", "state", "mode", "mm_mm",
                                              "x_mm", "target_mm", "fault", "fail", "ready")})
    return 0


if __name__ == "__main__":
    sys.exit(main())
