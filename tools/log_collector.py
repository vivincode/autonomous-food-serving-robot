#!/usr/bin/env python3
"""Laptop-side JSONL log collector (standard library only for WiFi SSE).

Connects to http://192.168.4.1/logs (SSE) or --serial COMx, stamps laptop UTC time,
writes logs/<date>_<session>.jsonl, reconnects on WiFi drop, and accepts live MARK notes.
Never sends robot drive commands or uploads firmware.
"""

import argparse
import datetime
import json
import os
import sys
import threading
import time
import urllib.error
import urllib.request


def build_output_path(logs_dir: str, session: str) -> str:
    os.makedirs(logs_dir, exist_ok=True)
    date_str = datetime.datetime.now().strftime("%Y-%m-%d_%H%M%S")
    safe_session = "".join(c if c.isalnum() or c in "-_" else "_" for c in session)
    return os.path.join(logs_dir, f"{date_str}_{safe_session}.jsonl")


def stamp_and_format_line(raw_json: str) -> str:
    laptop_ts = datetime.datetime.now(datetime.timezone.utc).isoformat()
    try:
        obj = json.loads(raw_json)
        if isinstance(obj, dict):
            obj["laptop_ts"] = laptop_ts
            return json.dumps(obj, separators=(",", ":"))
    except json.JSONDecodeError:
        pass
    return json.dumps({"laptop_ts": laptop_ts, "type": "raw_text", "text": raw_json})


def collect_sse(url: str, out_file, stop_event: threading.Event) -> None:
    while not stop_event.is_set():
        try:
            req = urllib.request.Request(url, headers={"Accept": "text/event-stream"})
            with urllib.request.urlopen(req, timeout=10) as resp:
                for raw in resp:
                    if stop_event.is_set():
                        break
                    line = raw.decode("utf-8", errors="replace").strip()
                    if line.startswith("data:"):
                        payload = line[5:].strip()
                        if payload:
                            out_file.write(stamp_and_format_line(payload) + "\n")
                            out_file.flush()
        except (urllib.error.URLError, TimeoutError, OSError) as exc:
            gap_evt = {
                "laptop_ts": datetime.datetime.now(datetime.timezone.utc).isoformat(),
                "lvl": "WARN",
                "type": "event",
                "msg": "collector_reconnect",
                "detail": str(exc),
            }
            out_file.write(json.dumps(gap_evt) + "\n")
            out_file.flush()
            time.sleep(1.5)


def collect_serial(port: str, baud: int, out_file, stop_event: threading.Event) -> None:
    try:
        import serial  # type: ignore
    except ImportError:
        print("pyserial not installed. Run: py -m pip install pyserial", file=sys.stderr)
        sys.exit(2)

    with serial.Serial(port, baudrate=baud, timeout=1.0) as ser:
        while not stop_event.is_set():
            raw = ser.readline().decode("utf-8", errors="replace").strip()
            if raw:
                out_file.write(stamp_and_format_line(raw) + "\n")
                out_file.flush()


def main() -> int:
    parser = argparse.ArgumentParser(description="Collect robot JSONL logs over WiFi SSE or USB serial.")
    parser.add_argument("--url", default="http://192.168.4.1/logs", help="Robot SSE log endpoint")
    parser.add_argument("--serial", default=None, help="Optional COM port for bench USB logging (e.g. COM5)")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate")
    parser.add_argument("--session", default="session", help="Session label")
    parser.add_argument("--logs-dir", default="logs", help="Output directory")
    args = parser.parse_args()

    out_path = build_output_path(args.logs_dir, args.session)
    print(f"Writing logs to {out_path}. Type a note and press Enter to insert a MARK event; Ctrl+C to stop.")
    stop_event = threading.Event()

    with open(out_path, "a", encoding="utf-8") as f:
        worker = threading.Thread(
            target=collect_serial if args.serial else collect_sse,
            args=(args.serial, args.baud, f, stop_event) if args.serial else (args.url, f, stop_event),
            daemon=True,
        )
        worker.start()
        try:
            while worker.is_alive():
                note = sys.stdin.readline()
                if not note:
                    time.sleep(0.2)
                    continue
                note = note.strip()
                if note:
                    mark = {
                        "laptop_ts": datetime.datetime.now(datetime.timezone.utc).isoformat(),
                        "lvl": "INFO",
                        "type": "event",
                        "mark": note,
                    }
                    f.write(json.dumps(mark) + "\n")
                    f.flush()
        except KeyboardInterrupt:
            stop_event.set()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
