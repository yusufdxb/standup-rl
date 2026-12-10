"""USB serial console client: provisioning and recovery without Wi-Fi.

    python -m standup_robot.usb status
    python -m standup_robot.usb provision-wifi        # prompts for SSID/password locally
    python -m standup_robot.usb token --save          # stores API token in ~/.config/standup/token
    python -m standup_robot.usb raw 'config-set {"imu_backend":"mock"}'
"""
from __future__ import annotations

import argparse
import getpass
import glob
import json
import os
import sys
import time
from pathlib import Path

import serial  # pyserial

TOKEN_PATH = Path(os.environ.get("STANDUP_TOKEN_FILE", Path.home() / ".config" / "standup" / "token"))
ESPRESSIF_VID = 0x303A


def find_port() -> str:
    try:
        from serial.tools import list_ports
        for p in list_ports.comports():
            if p.vid == ESPRESSIF_VID:
                return p.device
    except Exception:
        pass
    ports = sorted(glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/ttyACM*"))
    if not ports:
        raise SystemExit("no ESP32-C3 USB serial port found")
    return ports[0]


class Console:
    def __init__(self, port: str | None = None, baud: int = 115200):
        self.port = port or find_port()
        self.s = serial.Serial(self.port, baud, timeout=0.1)
        self.log: list[str] = []

    def close(self):
        self.s.close()

    def lines(self, seconds: float):
        end, buf = time.time() + seconds, b""
        while time.time() < end:
            buf += self.s.read(4096)
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                yield line.decode(errors="replace").rstrip("\r")

    def cmd(self, line: str, timeout: float = 5.0) -> dict:
        self.s.reset_input_buffer()
        self.s.write(line.encode() + b"\n")
        for l in self.lines(timeout):
            if l.startswith("@"):
                return json.loads(l[1:])
            self.log.append(l)
        raise TimeoutError(f"no reply to {line.split(' ')[0]!r}")


def save_token(token: str):
    TOKEN_PATH.parent.mkdir(parents=True, exist_ok=True)
    TOKEN_PATH.write_text(token + "\n")
    TOKEN_PATH.chmod(0o600)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status")
    sub.add_parser("net")
    t = sub.add_parser("token")
    t.add_argument("--save", action="store_true", help=f"write to {TOKEN_PATH} (mode 600)")
    sub.add_parser("ap-password")
    w = sub.add_parser("provision-wifi", help="store 2.4 GHz Wi-Fi credentials over USB")
    w.add_argument("--ssid")
    sub.add_parser("wifi-clear")
    r = sub.add_parser("raw")
    r.add_argument("line")
    r.add_argument("--timeout", type=float, default=30)
    m = sub.add_parser("monitor")
    m.add_argument("seconds", type=float, nargs="?", default=10)
    a = ap.parse_args(argv)
    c = Console(a.port)
    try:
        if a.cmd == "status":
            print(json.dumps(c.cmd("status"), indent=2))
        elif a.cmd == "net":
            print(json.dumps(c.cmd("net"), indent=2))
        elif a.cmd == "token":
            tok = c.cmd("token")["token"]
            if a.save:
                save_token(tok)
                print(f"token saved to {TOKEN_PATH}")
            else:
                print(tok)
        elif a.cmd == "ap-password":
            print(c.cmd("ap")["ap_password"])
        elif a.cmd == "provision-wifi":
            ssid = a.ssid or input("Wi-Fi SSID (2.4 GHz): ").strip()
            pw = getpass.getpass("Wi-Fi password (not echoed): ")
            print(c.cmd(json.dumps({"cmd": "wifi", "ssid": ssid, "pass": pw})))
            for l in c.lines(25):
                if "[net]" in l:
                    print(l)
                if "[net] connected" in l:
                    break
        elif a.cmd == "wifi-clear":
            print(c.cmd("wifi-clear"))
        elif a.cmd == "raw":
            print(json.dumps(c.cmd(a.line, a.timeout), indent=2))
        elif a.cmd == "monitor":
            for l in c.lines(a.seconds):
                print(l)
    finally:
        c.close()


if __name__ == "__main__":
    sys.exit(main())
