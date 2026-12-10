"""Standup C3 R3d live digital twin (read-only).

Toward the robot this process only issues HTTP GET /api/status and /api/config and holds one telemetry WebSocket
subscription on port 81. It never sends a WebSocket message (no auth, no heartbeat, no commands); the only frames
it emits on that socket are protocol-level pong and close frames.

Usage:
  twin/.venv/bin/python twin/twin.py [--host standup.local]           live robot (fallback standup.local)
  twin/.venv/bin/python twin/twin.py --replay twin/records/X.jsonl     replay a recording
  twin/.venv/bin/python twin/twin.py --replay-trial C2                 replay an experiment (label or records/trials dir)
Then open http://127.0.0.1:8790
"""
import argparse
import asyncio
import bisect
import gzip
import json
import math
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import aiohttp
import mujoco
from aiohttp import web, WSMsgType

from core import ROOT, MESH_DIR, MODEL_XML, ClockMap, Sim, TwinKinematics, UpFilter, rp_tilt_deg, swing_quat, tilt_deg, unit

HERE = Path(__file__).resolve().parent
LOST_S = 0.5          # no frame for this long: telemetry LOST (shown immediately)
RECONNECT_S = 1.5     # no frame for this long on an open socket: drop it and reconnect
TELE_KEYS = ("seq", "t_ms", "state", "mode", "faults", "sim", "imu_ok", "imu_reason", "obs_ok", "acc", "gyro", "act",
             "q_cmd", "us_cmd", "loop_hz", "jit_rms", "exec_avg", "exec_max", "overruns", "inf_us", "heap", "rssi",
             "comm_age", "imu_err", "rec", "pwm_on", "holding", "pol_name")


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Twin:
    def __init__(self, a):
        self.a = a
        self.kin = TwinKinematics()
        self.sim = Sim()
        self.sim_kin = TwinKinematics()   # only for recorded-sim playback
        self.clock = ClockMap()
        self.upf = UpFilter()             # host-side tilt from MEASURED acc + gyro (replaces firmware roll/pitch)
        self.frames = deque(maxlen=4000)  # (tm, rx, frame, filtered body-frame up)
        self.rx_hist = deque(maxlen=100)
        self.tms_d = deque(maxlen=50)   # recent t_ms steps between frames
        self.conn = dict(state="STARTING", host=a.host, detail="", reconnects=0, socket=False, source="live")
        self.robot_status, self.robot_config = None, None
        self.last_rx, self.last_tms, self.drops, self.nframes = None, None, 0, 0
        self.sim_init = False
        self.sim_track = None             # replay of a recorded sim trajectory: (times, qpos list)
        self.browsers = set()
        self.rec = None
        if a.record and not a.replay and not a.replay_trial:
            d = Path(a.record_dir)
            d.mkdir(parents=True, exist_ok=True)
            self.rec_path = d / f"twin_{datetime.now():%Y%m%d_%H%M%S}.jsonl"
            self.rec = open(self.rec_path, "w")
            self.write(dict(k="meta", started=time.time(), host=a.host, model=str(MODEL_XML.relative_to(ROOT)),
                            delay_s=a.delay, note="f: telemetry frame (rx host epoch, tm mapped robot time); "
                            "s: display-clock snapshot of twin (firmware ESTIMATED roll/pitch, COMMANDED q, twin_up = host "
                            "acc+gyro filtered body-frame up used for the 3D pose) and sim"))
        else:
            self.rec_path = None

    def write(self, obj):
        if self.rec:
            self.rec.write(json.dumps(obj, separators=(",", ":")) + "\n")

    def set_conn(self, **kw):
        changed = any(self.conn.get(k) != v for k, v in kw.items())
        self.conn.update(kw)
        if changed:
            self.write(dict(k="c", t=time.time(), **self.conn))
            print(f"[{datetime.now():%H:%M:%S}] {self.conn['state']} {self.conn['host']} {self.conn['detail']}",
                  flush=True)

    # ------------------------------------------------------------------ telemetry in
    def on_frame(self, f, rx):
        if f.get("type") != "t" or "t_ms" not in f:
            return
        resets = self.clock.resets
        tm = self.clock.update(rx, f["t_ms"])
        if self.clock.resets != resets:   # robot rebooted (t_ms restarted): old timeline is not comparable
            self.frames.clear()
            self.sim_init, self.last_tms = False, None
            self.tms_d.clear()
            self.upf.reset()
        # seq counts control iterations, not frames; a gap is a t_ms step > 2.5x the recent median frame period
        if self.last_tms is not None:
            dt = f["t_ms"] - self.last_tms
            if len(self.tms_d) >= 10:
                med = sorted(self.tms_d)[len(self.tms_d) // 2]
                if dt > 2.5 * med:
                    self.drops += max(1, round(dt / med) - 1)
            self.tms_d.append(dt)
        self.last_tms, self.last_rx = f["t_ms"], rx
        self.nframes += 1
        self.rx_hist.append((rx, tm))
        acc = f.get("acc")
        if acc and None not in acc:
            gy = f.get("gyro")
            up = self.upf.update(acc, gy if gy and None not in gy else None, f["t_ms"] / 1000.0)
        else:
            up = self.upf.u if self.upf.u is not None else unit([0, 0, 1])
        self.frames.append((tm, rx, f, up))
        self.write(dict(k="f", rx=rx, tm=tm, f=f))
        q = f.get("q_cmd")
        if not self.sim_init and acc and None not in acc:
            self.sim.reset(0.0, 0.0, q if q and None not in q else [0.0, 0.0], tm, quat=swing_quat(up))
            self.sim_init = True
        self.sim.command(tm, q)

    def twin_at(self, t):
        """Twin state at display time t: body-frame up from the host UpFilter (MEASURED acc + gyro, normalized lerp),
        COMMANDED q, and the firmware ESTIMATED roll/pitch for comparison. Holds the last frame past the end."""
        fr = self.frames
        if not fr:
            return None
        i = bisect.bisect_right(fr, t, key=lambda x: x[0])
        if i == 0 or i >= len(fr):
            _, _, f, up = fr[0] if i == 0 else fr[-1]
            return dict(up=up, roll=f.get("roll") or 0.0, pitch=f.get("pitch") or 0.0, q=self._q(f), f=f,
                        hold=i > 0)
        (t0, _, f0, u0), (t1, _, f1, u1) = fr[i - 1], fr[i]
        u = min(1.0, max(0.0, (t - t0) / max(1e-6, t1 - t0)))
        r0, p0, r1, p1 = f0.get("roll") or 0.0, f0.get("pitch") or 0.0, f1.get("roll") or 0.0, f1.get("pitch") or 0.0
        q0, q1 = self._q(f0), self._q(f1)
        return dict(up=unit(u0 + u * (u1 - u0)), roll=wrap(r0 + u * wrap(r1 - r0)), pitch=p0 + u * (p1 - p0),
                    q=[a + u * (b - a) for a, b in zip(q0, q1)], f=f0, hold=False)

    @staticmethod
    def _q(f):
        q = f.get("q_cmd")
        return [float(v) if v is not None else 0.0 for v in q] if q else [0.0, 0.0]

    def stats(self, now):
        rx = [r for r, _ in self.rx_hist]
        recent = [(r, m) for r, m in self.rx_hist if r > now - 2.0]
        d = [b - a for a, b in zip(rx, rx[1:])][-50:]
        mean = sum(d) / len(d) if d else 0.0
        jit = math.sqrt(sum((x - mean) ** 2 for x in d) / len(d)) if d else None
        delays = [r - m for r, m in recent]
        return dict(rate=len(recent) / 2.0, jitter_ms=None if jit is None else jit * 1e3,
                    delay_ms=delays[-1] * 1e3 if delays else None, delay_max_ms=max(delays) * 1e3 if delays else None,
                    drops=self.drops, frames=self.nframes,
                    age_ms=None if self.last_rx is None else (now - self.last_rx) * 1e3,
                    clock_offset=self.clock.offset)

    # ------------------------------------------------------------------ snapshot out
    def snapshot(self, now):
        t = now - self.a.delay
        tw = self.twin_at(t)
        snap = dict(k="s", t=t, now=now, conn=dict(self.conn), stats=self.stats(now), twin=None, sim=None, tele=None)
        if tw:
            f = tw["f"]
            snap["twin"] = dict(bodies=self.kin.pose_quat(swing_quat(tw["up"]), tw["q"]), up=[float(x) for x in tw["up"]],
                                tilt=tilt_deg(tw["up"]), tilt_fw=rp_tilt_deg(tw["roll"], tw["pitch"]),
                                roll=tw["roll"], pitch=tw["pitch"], q=tw["q"], hold=tw["hold"])
            snap["tele"] = {k: f.get(k) for k in TELE_KEYS}
        if self.sim_track is not None:
            ts, qs = self.sim_track
            j = bisect.bisect_right(ts, t) - 1
            if j >= 0:
                qp = qs[j]
                d = self.sim_kin.d
                d.qpos[:] = qp["qpos"]
                mujoco.mj_kinematics(self.sim_kin.m, d)
                snap["sim"] = dict(qp, bodies=self.sim_kin.poses(), recorded=True)
        elif self.sim_init:
            self.sim.advance_to(t)
            st = self.sim.state()
            snap["sim"] = dict(st, bodies=self.sim.poses(), recorded=False)
        return snap

    async def render_loop(self):
        period = 1.0 / self.a.rate
        nxt = time.time()
        while True:
            nxt += period
            await asyncio.sleep(max(0.0, nxt - time.time()))
            now = time.time()
            if self.last_rx is not None and self.conn["source"] == "live" and self.conn["socket"]:
                if now - self.last_rx > LOST_S and self.conn["state"] == "LIVE":
                    self.set_conn(state="LOST", detail=f"no frame for > {LOST_S:.1f} s")
            snap = self.snapshot(now)
            if snap["twin"] or snap["sim"]:
                rec = {k: snap[k] for k in ("t",)}
                if snap["twin"]:
                    rec["twin"] = [snap["twin"][k] for k in ("roll", "pitch")] + snap["twin"]["q"]
                    rec["twin_up"] = snap["twin"]["up"]
                if snap["sim"] and not snap["sim"]["recorded"]:
                    s = snap["sim"]
                    rec["sim"] = dict(qpos=s["qpos"], roll=s["roll"], pitch=s["pitch"], yaw=s["yaw"], roll_est=s["roll_est"],
                                      pitch_est=s["pitch_est"], q=s["q"], target=s["target"], gyro=s["gyro"])
                self.write(dict(k="s", **rec))
            if self.browsers:
                msg = json.dumps(snap, separators=(",", ":"))
                for ws in list(self.browsers):
                    try:
                        await ws.send_str(msg)
                    except Exception:
                        self.browsers.discard(ws)
            if self.rec and int(now) % 2 == 0:
                self.rec.flush()

    # ------------------------------------------------------------------ sources
    async def robot_source(self):
        a = self.a
        hosts = [a.host] + ([a.fallback] if a.fallback and a.fallback != a.host else [])
        ws_timeout = aiohttp.ClientWSTimeout(ws_receive=None, ws_close=2.0)
        attempt = 0
        async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=None, sock_connect=3, connect=3)) as s:
            while True:
                host = hosts[attempt % len(hosts)]
                attempt += 1
                hp = host.split(":")[0]
                self.set_conn(state="RECONNECTING" if self.nframes else "CONNECTING", host=host, socket=False,
                              detail=f"attempt {attempt}")
                try:
                    to = aiohttp.ClientTimeout(total=3)
                    async with s.get(f"http://{host}/api/status", timeout=to) as r:
                        self.robot_status = await r.json(content_type=None)
                    async with s.get(f"http://{host}/api/config", timeout=to) as r:
                        self.robot_config = await r.json(content_type=None)
                    self.write(dict(k="robot", t=time.time(), host=host, status=self.robot_status,
                                    config=self.robot_config))
                    async with s.ws_connect(f"ws://{hp}:{a.ws_port}/", autoping=True, heartbeat=None,
                                            timeout=ws_timeout) as ws:
                        self.set_conn(state="CONNECTED", socket=True, detail="waiting for telemetry")
                        sock_t0 = time.time()
                        if self.nframes:
                            self.conn["reconnects"] += 1
                        attempt = 0 if host == hosts[0] else 1
                        while True:
                            try:
                                msg = await asyncio.wait_for(ws.receive(), timeout=0.1)
                            except asyncio.TimeoutError:
                                if time.time() - max(self.last_rx or 0.0, sock_t0) > RECONNECT_S:
                                    raise ConnectionError(f"no telemetry for > {RECONNECT_S} s")
                                continue
                            if msg.type == WSMsgType.TEXT:
                                rx = time.time()
                                j = json.loads(msg.data)
                                if j.get("type") == "t":
                                    self.on_frame(j, rx)
                                    if self.conn["state"] != "LIVE":
                                        self.set_conn(state="LIVE", detail="")
                                else:
                                    self.robot_status = j
                            elif msg.type in (WSMsgType.CLOSED, WSMsgType.CLOSING, WSMsgType.CLOSE, WSMsgType.ERROR):
                                raise ConnectionError(f"socket {msg.type.name.lower()}")
                except Exception as e:
                    self.set_conn(state="DISCONNECTED", socket=False, detail=f"{type(e).__name__}: {e}"[:160])
                await asyncio.sleep(0.5)

    async def replay_source(self):
        a = self.a
        op = gzip.open if str(a.replay).endswith(".gz") else open
        lines = [json.loads(x) for x in op(a.replay, "rt") if x.strip()]
        frames = [(x["rx"], x["f"]) for x in lines if x.get("k") == "f"]
        sims = [(x["t"], x["sim"]) for x in lines if x.get("k") == "s" and x.get("sim")]
        if not frames:
            self.set_conn(state="REPLAY_EMPTY", host=str(a.replay), detail="no frames in file")
            return
        while True:
            self.clock.reset()
            self.frames.clear()
            self.sim_init, self.last_rx, self.last_tms, self.drops, self.nframes = False, None, None, 0, 0
            self.tms_d.clear()
            shift = time.time() + 0.3 - frames[0][0]
            if sims and not a.resim:
                self.sim_track = ([t + shift for t, _ in sims], [s for _, s in sims])
            self.set_conn(state="REPLAY", host=Path(a.replay).name, socket=True, source="replay",
                          detail=f"{len(frames)} frames, {frames[-1][0] - frames[0][0]:.1f} s, sim "
                                 f"{'re-simulated' if self.sim_track is None else 'recorded'}")
            for rx, f in frames:
                await asyncio.sleep(max(0.0, rx + shift - time.time()))
                self.on_frame(f, rx + shift)
            await asyncio.sleep(a.delay + 0.5)
            if not a.loop:
                self.set_conn(state="REPLAY_END", detail="end of recording (holding last frame)")
                return

    # ------------------------------------------------------------------ browser side
    async def page(self, _):
        return web.FileResponse(HERE / "web" / "index.html")

    async def meta(self, _):
        src = "trial" if self.a.replay_trial else "replay" if self.a.replay else "live"
        return web.json_response(dict(geoms=self.kin.visual_geoms(), source=src,
                                      host=self.a.host, delay=self.a.delay, record=str(self.rec_path or "")))

    async def browser_ws(self, req):
        ws = web.WebSocketResponse()
        await ws.prepare(req)
        self.browsers.add(ws)
        async for msg in ws:   # local UI commands only; nothing is forwarded to the robot
            if msg.type == WSMsgType.TEXT and msg.data == "resync":
                tw = self.twin_at(time.time() - self.a.delay)
                if tw and self.sim_track is None:
                    self.sim.reset(0.0, 0.0, tw["q"], time.time() - self.a.delay, quat=swing_quat(tw["up"]))
                    self.sim_init = True
        self.browsers.discard(ws)
        return ws


def resolve_trial(arg):
    """records/trials directory from a path or a series.jsonl label (e.g. C2, J1)."""
    p = Path(arg)
    if p.is_dir():
        return p
    for line in (ROOT / "records" / "trials" / "series.jsonl").read_text().splitlines():
        if line.strip() and json.loads(line).get("label") == arg:
            return ROOT / json.loads(line)["dir"]
    raise SystemExit(f"trial not found: {arg}")


async def main(a):
    tw = Twin(a)
    app = web.Application()
    if a.replay_trial:   # offline experiment replay: no robot connection, the browser plays a precomputed track
        import trial
        body = json.dumps(trial.build(resolve_trial(a.replay_trial)), separators=(",", ":"))
        app.add_routes([web.get("/api/trial", lambda _: web.Response(text=body, content_type="application/json"))])
    app.add_routes([web.get("/", tw.page), web.get("/api/meta", tw.meta), web.get("/ws", tw.browser_ws),
                    web.get("/favicon.ico", lambda _: web.Response(status=204)),
                    web.static("/vendor", HERE / "web" / "vendor"), web.static("/meshes", MESH_DIR),
                    web.static("/static", HERE / "web")])
    runner = web.AppRunner(app)
    await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", a.port).start()
    src = f"trial {a.replay_trial}" if a.replay_trial else f"replay {a.replay}" if a.replay else f"robot {a.host}"
    print(f"twin UI: http://127.0.0.1:{a.port}  source: {src}  record: {tw.rec_path or 'off'}", flush=True)
    tasks = [] if a.replay_trial else [asyncio.create_task(tw.render_loop()),
                                       asyncio.create_task(tw.replay_source() if a.replay else tw.robot_source())]
    try:
        if a.duration:
            await asyncio.sleep(a.duration)
        else:
            await asyncio.gather(*tasks) if tasks else await asyncio.Event().wait()
    finally:
        for t in tasks:
            t.cancel()
        if tw.rec:
            tw.rec.close()
        await runner.cleanup()
        print(f"stopped: frames={tw.nframes} drops={tw.drops} reconnects={tw.conn['reconnects']} "
              f"record={tw.rec_path}", flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description="Standup read-only live digital twin")
    p.add_argument("--host", default="standup.local", help="robot host[:http_port]")
    p.add_argument("--fallback", default="standup.local", help="host tried when --host fails ('' to disable)")
    p.add_argument("--ws-port", type=int, default=81)
    p.add_argument("--port", type=int, default=8790, help="local UI port (bound to 127.0.0.1)")
    p.add_argument("--delay", type=float, default=0.2, help="display delay behind host clock (s) for interpolation")
    p.add_argument("--rate", type=float, default=60.0, help="snapshot rate to the UI and recorder (Hz)")
    p.add_argument("--replay", default="", help="replay a twin recording (.jsonl)")
    p.add_argument("--replay-trial", default="", help="replay an experiment: records/trials/<stamp> dir or series label")
    p.add_argument("--resim", action="store_true", help="replay: re-simulate instead of the recorded sim trajectory")
    p.add_argument("--loop", action="store_true", help="replay: loop")
    p.add_argument("--no-record", dest="record", action="store_false")
    p.add_argument("--record-dir", default=str(HERE / "records"))
    p.add_argument("--duration", type=float, default=0, help="exit after N seconds (tests)")
    asyncio.run(main(p.parse_args()))
