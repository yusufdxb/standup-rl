"""HTTP/WebSocket client for the Standup robot (stdlib HTTP + websocket-client).

    from standup_robot.client import Robot
    r = Robot()                     # standup.local, token from STANDUP_TOKEN or ~/.config/standup/token
    r.status(); r.upload_policy(open("p.spol","rb").read())
"""
from __future__ import annotations

import hashlib
import json
import os
import socket
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid
from pathlib import Path

import numpy as np

TOKEN_PATH = Path(os.environ.get("STANDUP_TOKEN_FILE", Path.home() / ".config" / "standup" / "token"))

LOG_DTYPE = np.dtype([
    ("t_us", "<u4"), ("state", "u1"), ("flags", "u1"), ("exec_us", "<u2"), ("infer_us", "<u2"), ("faults", "<u2"),
    ("acc", "<f4", 3), ("gyro", "<f4", 3), ("roll", "<f4"), ("pitch", "<f4"), ("act", "<f4", 2), ("q_cmd", "<f4", 2),
    ("replay_idx", "<i4"),  # IMU replay sample index, -1 if none (firmware with SHADOW/replay; 60-byte logs before)
])
assert LOG_DTYPE.itemsize == 64
STATES = ["DISARMED", "ARMED_HOLD", "RUNNING", "CALIB", "SHADOW"]


class RobotError(RuntimeError):
    pass


def load_token() -> str | None:
    if os.environ.get("STANDUP_TOKEN"):
        return os.environ["STANDUP_TOKEN"]
    return TOKEN_PATH.read_text().strip() if TOKEN_PATH.exists() else None


def discover(hostname: str = "standup.local", timeout: float = 3.0) -> str:
    """Resolve the robot via mDNS (macOS resolver / nss-mdns on Linux)."""
    socket.setdefaulttimeout(timeout)
    try:
        return socket.getaddrinfo(hostname, 80, socket.AF_INET)[0][4][0]
    except OSError as e:
        raise RobotError(f"cannot resolve {hostname}: {e}. Pass --host <ip> or set STANDUP_HOST") from e
    finally:
        socket.setdefaulttimeout(None)


def decode_log(blob: bytes) -> np.ndarray:
    n = len(blob) // LOG_DTYPE.itemsize
    return np.frombuffer(blob[: n * LOG_DTYPE.itemsize], LOG_DTYPE)


class Robot:
    def __init__(self, host: str | None = None, token: str | None = None, timeout: float = 10.0):
        host = host or os.environ.get("STANDUP_HOST") or "standup.local"
        self.host = discover(host) if host.endswith(".local") else host
        self.token = token or load_token()
        self.timeout = timeout
        self._hb_stop = None

    # ---------------------------------------------------------------- HTTP
    def _req(self, method, path, data=None, headers=None, params=None, auth=True, raw=False, timeout=None):
        url = f"http://{self.host}{path}"
        if params:
            url += "?" + urllib.parse.urlencode(params)
        h = dict(headers or {})
        if auth and self.token:
            h["X-Auth-Token"] = self.token
        if isinstance(data, dict):
            data = urllib.parse.urlencode(data).encode()
            h.setdefault("Content-Type", "application/x-www-form-urlencoded")
        req = urllib.request.Request(url, data=data, method=method, headers=h)
        try:
            with urllib.request.urlopen(req, timeout=timeout or self.timeout) as r:
                body = r.read()
        except urllib.error.HTTPError as e:
            body = e.read()
            try:
                msg = json.loads(body)
            except Exception:
                msg = body.decode(errors="replace")
            raise RobotError(f"{method} {path}: HTTP {e.code}: {msg}") from None
        return body if raw else json.loads(body)

    def _post(self, path, data=None, **kw):
        return self._req("POST", path, data if data is not None else b"", **kw)

    def _multipart(self, path, name, filename, blob, extra_headers=None, timeout=120):
        b = uuid.uuid4().hex
        body = (f"--{b}\r\nContent-Disposition: form-data; name=\"{name}\"; filename=\"{filename}\"\r\n"
                f"Content-Type: application/octet-stream\r\n\r\n").encode() + blob + f"\r\n--{b}--\r\n".encode()
        h = {"Content-Type": f"multipart/form-data; boundary={b}", **(extra_headers or {})}
        return self._post(path, body, headers=h, timeout=timeout)

    def status(self):
        return self._req("GET", "/api/status", auth=False)

    def telemetry(self):
        return self._req("GET", "/api/telemetry", auth=False)

    def config(self):
        return self._req("GET", "/api/config", auth=False)

    def set_config(self, patch: dict):
        return self._post("/api/config", json.dumps(patch).encode(), headers={"Content-Type": "application/json"})

    def heartbeat(self):
        return self._post("/api/heartbeat")

    def arm(self, calib: bool = False):
        """Two-step arming: request a nonce, then confirm it."""
        r = self._post("/api/arm_calib" if calib else "/api/arm")
        return self._post("/api/arm/confirm", {"nonce": r["nonce"]})

    def disarm(self):
        return self._post("/api/disarm", auth=False)

    def start(self):
        return self._post("/api/start")

    def stop(self):
        return self._post("/api/stop")

    def upload_replay(self, blob: bytes):
        """Upload a T x 6 float32 IMU stream for the mock IMU (DISARMED, imu_backend=mock)."""
        return self._multipart("/api/sim/replay", "replay", "replay.f32", blob)

    def clear_replay(self):
        return self._req("DELETE", "/api/sim/replay")

    def shadow(self):
        """Start SHADOW inference from DISARMED (full pipeline, servo outputs never driven)."""
        return self._post("/api/shadow")

    def clear_faults(self):
        return self._post("/api/faults/clear")

    def reset_stats(self):
        return self._post("/api/stats/reset")

    def jog(self, servo: int, us: float):
        return self._post("/api/servo/jog", {"servo": servo, "us": us})

    def calibrate_imu(self, samples: int = 200):
        return self._post("/api/calib/imu", {"samples": samples}, timeout=30)

    def policy(self):
        return self._req("GET", "/api/policy", auth=False)

    def upload_policy(self, blob: bytes):
        return self._multipart("/api/policy", "policy", "policy.spol", blob)

    def rollback_policy(self):
        return self._post("/api/policy/rollback")

    def validate_policy(self, sha256: str):
        return self._post("/api/policy/validate", {"sha256": sha256})

    def ota(self, firmware_bin: bytes):
        md5 = hashlib.md5(firmware_bin).hexdigest()
        return self._multipart("/api/ota", "firmware", "firmware.bin", firmware_bin, {"X-MD5": md5}, timeout=300)

    def ota_rollback(self):
        return self._post("/api/ota/rollback")

    def reboot(self):
        return self._post("/api/reboot")

    def record_start(self):
        return self._post("/api/record/start")

    def record_stop(self):
        return self._post("/api/record/stop")

    def logs(self):
        return self._req("GET", "/api/logs", auth=False)

    def download_log(self, name: str, fmt: str = "bin") -> bytes:
        return self._req("GET", "/api/log", params={"name": name, "fmt": fmt}, auth=False, raw=True, timeout=120)

    def delete_log(self, name: str):
        return self._req("DELETE", "/api/log", params={"name": name})

    def bench(self, iters: int = 200):
        return self._post("/api/bench", {"iters": iters}, timeout=120)

    def inject(self, fault: str):
        """Mock IMU fault injection: none|freeze|nan|dropout|saturate (mock backend only)."""
        return self._post("/api/sim/inject", {"fault": fault})

    def wait_rebooted(self, old_uptime: float | None = None, timeout: float = 40):
        end = time.time() + timeout
        time.sleep(2)
        while time.time() < end:
            try:
                s = self.status()
                if old_uptime is None or s["sys"]["uptime_s"] < old_uptime:
                    return s
            except Exception:
                pass
            time.sleep(1)
        raise RobotError("robot did not come back")

    # ------------------------------------------------------------ heartbeat
    def start_heartbeat(self, period: float = 0.25):
        """Keeps the comm-loss watchdog satisfied while armed (background thread)."""
        self.stop_heartbeat()
        stop = threading.Event()

        def run():
            while not stop.wait(period):
                try:
                    self.heartbeat()
                except Exception:
                    pass
        threading.Thread(target=run, daemon=True).start()
        self._hb_stop = stop

    def stop_heartbeat(self):
        if self._hb_stop:
            self._hb_stop.set()
            self._hb_stop = None

    # ------------------------------------------------------------ streaming
    def stream(self, seconds: float, on_msg=None, heartbeat: bool = False) -> list[dict]:
        """Collect WebSocket telemetry frames for `seconds` (optionally sending heartbeats)."""
        import websocket  # websocket-client

        ws = websocket.create_connection(f"ws://{self.host}:81/", timeout=5)
        out, end, last_hb = [], time.time() + seconds, 0.0
        try:
            if heartbeat and self.token:
                ws.send(json.dumps({"auth": self.token}))
            while time.time() < end:
                if heartbeat and time.time() - last_hb > 0.25:
                    ws.send("hb")
                    last_hb = time.time()
                try:
                    m = json.loads(ws.recv())
                except websocket.WebSocketTimeoutException:
                    continue
                if m.get("type") == "t":
                    m["_rx"] = time.time()
                    out.append(m)
                    if on_msg:
                        on_msg(m)
        finally:
            ws.close()
        return out
