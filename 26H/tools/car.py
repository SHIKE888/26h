"""One command per reply. No retries, background telemetry or implicit starts."""
import argparse
import sys
import serial


def request(port, command):
    cmd = command.strip().upper()
    if not cmd or len(cmd) > 47 or not all(32 <= ord(c) <= 126 for c in cmd):
        raise ValueError("Expected one ASCII command, 1..47 characters")
    wire = cmd.encode("ascii") + b"\n"
    if port.write(wire) != len(wire):
        raise IOError("Short write")
    data = port.read_until(b"\n", 224)
    if not data.endswith(b"\n") or not data.startswith((b"OK ", b"ERR ")):
        raise IOError(f"No valid response ({data!r}). Check STATUS before retrying.")
    return data.decode("ascii").strip()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM8")
    parser.add_argument("command", nargs="*", help="e.g. STATUS, MODE F3, SET FF 700")
    args = parser.parse_args()
    with serial.Serial(args.port, 115200, timeout=2, write_timeout=1) as port:
        port.reset_input_buffer()
        if args.command:
            reply = request(port, " ".join(args.command))
            print(reply)
            return int(reply.startswith("ERR "))
        print("PING | STATUS | MODE F1..F5 | START F1..F5 | STOP | ACK | RETURN F3")
        print("LOG ON/OFF | GET | SET KP/KV/FF/SLEW/BIAS integer | DEFAULT | QUIT")
        while True:
            line = input("car> ").strip()
            if line.upper() in ("QUIT", "EXIT"):
                return 0
            if line:
                print(request(port, line))


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, OSError, EOFError, KeyboardInterrupt) as exc:
        sys.exit(str(exc) or "Console closed; closing the port does not stop the car.")
