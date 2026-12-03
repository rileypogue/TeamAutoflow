"""Serial monitor that also saves everything to a log file.

Use it in place of the Arduino Serial Monitor (close that first: only one program can hold the port).
Shows what the board prints, sends what you type (Enter = newline), and writes both to
logs/serial_<time>.log so the session can be looked at later. Your commands are logged as "> cmd".

    uv run python scripts/serial_log.py              # finds the board's port on its own
    uv run python scripts/serial_log.py COM5         # or name it (Windows COMx, Linux /dev/ttyUSB0)
    uv run python scripts/serial_log.py --no-reset   # don't restart the ESP32 on connect

By default the ESP32 is restarted on connect so the log starts with its startup status.
Ctrl+C (or typing 'quit') exits. The board keeps running; type 'x' first if you want it off.
"""

import argparse
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import serial
from serial.tools import list_ports

LOG_DIR = Path(__file__).resolve().parent.parent / "logs"


def find_port() -> str:
    ports = [p for p in list_ports.comports() if p.vid is not None]  # USB serial adapters only
    if not ports:
        sys.exit("No USB serial port found. Is the ESP32 plugged in? Or pass the port name.")
    if len(ports) > 1:
        print("Several ports found, using the first. Pass one by name to pick another:")
        for p in ports:
            print(f"  {p.device}  {p.description}")
    return ports[0].device


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", help="serial port, e.g. COM5 or /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--no-reset", action="store_true", help="don't restart the board on connect")
    args = ap.parse_args()

    port = args.port or find_port()
    LOG_DIR.mkdir(exist_ok=True)
    log_path = LOG_DIR / f"serial_{datetime.now():%Y%m%d_%H%M%S}.log"

    # Set DTR/RTS before opening so the ESP32 isn't held in reset or put in flash mode.
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = port, args.baud, 0.1
    ser.dtr = ser.rts = False
    ser.open()
    if not args.no_reset:
        ser.rts = True   # EN low = reset
        time.sleep(0.1)
        ser.rts = False

    log = open(log_path, "w", encoding="utf-8", buffering=1)  # line-buffered: survives a crash
    t0 = time.monotonic()
    lock = threading.Lock()

    def write_log(text: str) -> None:
        with lock:
            log.write(f"[{time.monotonic() - t0:8.3f}] {text}\n")

    print(f"Connected to {port} at {args.baud}. Logging to {log_path}")
    print("Type commands and press Enter. Ctrl+C or 'quit' to exit.\n")
    write_log(f"=== {port} @ {args.baud}, started {datetime.now():%Y-%m-%d %H:%M:%S} ===")

    stop = threading.Event()

    def reader() -> None:
        buf = b""
        while not stop.is_set():
            try:
                chunk = ser.read(256)
            except serial.SerialException as e:
                print(f"\n!! serial error: {e}")
                write_log(f"!! serial error: {e}")
                stop.set()
                return
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode("utf-8", errors="replace").rstrip("\r")
                print(text)
                write_log(text)

    th = threading.Thread(target=reader, daemon=True)
    th.start()

    try:
        while not stop.is_set():
            cmd = input()
            if cmd.strip().lower() == "quit":
                break
            write_log(f"> {cmd}")
            ser.write((cmd + "\n").encode())
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        stop.set()
        th.join(timeout=1)
        write_log("=== closed ===")
        log.close()
        ser.close()
        print(f"\nSaved {log_path}")


if __name__ == "__main__":
    main()
