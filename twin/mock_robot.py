"""Mock Standup robot for testing the twin offline.

Serves GET /api/status, /api/config on --http-port and the telemetry WebSocket on --ws-port, with the firmware
frame layout (firmware/src/net.cpp tele_json). The motion comes from its own MuJoCo instance driven by a scripted
command sweep, with the firmware complementary filter on its simulated IMU. Fault injection: --silence-at/--silence-for
(socket stays open, frames stop) and --close-at (server closes the socket). It also counts every message a client
sends; the twin must send none (read-only check).
"""
import argparse
import asyncio
import json
import math
import random
import time

from aiohttp import web, WSMsgType

from core import Sim


def build_frame(seq, t_ms, st, act, q_cmd, hz):
    return {
        "type": "t", "seq": seq, "t_ms": t_ms, "state": "DISARMED", "faults": "", "sim": False, "imu_ok": True,
        "imu_reason": "ok", "obs_ok": True, "acc": [round(x, 4) for x in st["acc"]],
        "gyro": [round(x, 4) for x in st["gyro"]], "roll": round(st["roll_est"], 4), "pitch": round(st["pitch_est"], 4),
        "act": [round(a, 4) for a in act], "q_cmd": [round(q, 4) for q in q_cmd],
        "us_cmd": [round(1500 + q / math.radians(90) * 1000, 1) for q in q_cmd], "q_meas": None,
        "loop_hz": round(50.0 + random.gauss(0, 0.05), 2), "jit_rms": 40.0, "jit_max": 120, "exec_avg": 900,
        "exec_max": 1400, "overruns": 0, "iter": seq * 50 // hz, "inf_us": 600, "inf_max": 700,
        "heap": 180000 + random.randint(-500, 500), "heap_min": 170000, "rssi": -55 + random.randint(-2, 2),
        "comm_age": 999, "imu_err": 0, "cal": 100, "rec": False, "rec_n": 0, "mode": "DISARMED", "holding": False,
        "pwm_on": False, "fault_response": "hold", "acc_raw": [round(x, 4) for x in st["acc"]],
        "gyro_raw": [round(x, 4) for x in st["gyro"]], "inf_mean": 600,
        "sr": {"standing": False, "attempt": 0, "failures": 0, "max": 3, "t_state": 0.0, "last": "none"},
        "shadow_refused": 0, "shadow_nominal": True, "pol_id": "mock", "pol_name": "mock", "replay_idx": -1,
        "replay_n": 0, "replay_done": False,
    }


def script(t):
    """Scripted joint command (rad): slow sweeps that roll the mock robot around, then hold."""
    ph = t % 12.0
    if ph < 8.0:
        return [math.radians(80) * math.sin(2 * math.pi * 0.25 * ph), math.radians(70) * math.sin(2 * math.pi * 0.4 * ph)]
    return [0.0, 0.0]


async def main(a):
    sim = Sim()
    sim.reset(1.2, 0.2, [0.0, 0.0], 0.0)
    t0 = time.time()
    clients, stats = set(), {"client_msgs": 0, "frames": 0}
    status = {"state": "DISARMED", "mode": "DISARMED", "mock": True, "fw": {"version": "mock"}}

    async def api_status(_):
        return web.json_response(status)

    async def api_config(_):
        return web.json_response({"telemetry_hz": a.hz, "mock": True})

    async def ws_handler(req):
        ws = web.WebSocketResponse(autoping=True)
        await ws.prepare(req)
        clients.add(ws)
        await ws.send_str(json.dumps(status))
        try:
            async for msg in ws:
                if msg.type in (WSMsgType.TEXT, WSMsgType.BINARY):
                    stats["client_msgs"] += 1
                    print(f"MOCK VIOLATION: client sent {msg.data!r}", flush=True)
        finally:
            clients.discard(ws)
        return ws

    http = web.Application()
    http.add_routes([web.get("/api/status", api_status), web.get("/api/config", api_config)])
    wsapp = web.Application()
    wsapp.add_routes([web.get("/", ws_handler)])
    for app, port in ((http, a.http_port), (wsapp, a.ws_port)):
        r = web.AppRunner(app)
        await r.setup()
        await web.TCPSite(r, "127.0.0.1", port).start()
    print(f"mock robot: http 127.0.0.1:{a.http_port} ws :{a.ws_port} {a.hz} Hz", flush=True)

    seq, closed = 0, False
    period = 1.0 / a.hz
    while a.duration <= 0 or time.time() - t0 < a.duration:
        t = seq * period
        await asyncio.sleep(max(0.0, t0 + t - time.time()))
        q = script(t)
        sim.command(t, q)     # acts LATENCY_S later, the same servo model the twin sim assumes
        sim.advance_to(t)
        st = sim.state()
        frame = build_frame(seq, int(t * 1000) + 123456, st, [x / math.radians(90) for x in q], q, a.hz)
        seq += 1
        if a.close_at and t >= a.close_at and not closed:
            closed = True
            for ws in list(clients):
                await ws.close()
            print(f"mock: closed sockets at t={t:.1f}", flush=True)
        if a.silence_at and a.silence_at <= t < a.silence_at + a.silence_for:
            continue
        if clients:
            await asyncio.sleep(random.uniform(0, a.jitter_ms / 1000))
            msg = json.dumps(frame)
            for ws in list(clients):
                try:
                    await ws.send_str(msg)
                    stats["frames"] += 1
                except ConnectionResetError:
                    pass
    print(f"mock done: frames_sent={stats['frames']} client_msgs={stats['client_msgs']}", flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--http-port", type=int, default=18080)
    p.add_argument("--ws-port", type=int, default=18081)
    p.add_argument("--hz", type=int, default=20)
    p.add_argument("--duration", type=float, default=0, help="seconds, 0 = forever")
    p.add_argument("--jitter-ms", type=float, default=15)
    p.add_argument("--silence-at", type=float, default=0)
    p.add_argument("--silence-for", type=float, default=0)
    p.add_argument("--close-at", type=float, default=0)
    asyncio.run(main(p.parse_args()))
