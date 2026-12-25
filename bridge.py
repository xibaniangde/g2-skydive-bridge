"""Desktop-controlled G2 simulation. No learned policy, reward or object state in the command loop."""

import os, sys, json, signal, time, base64, io, threading, traceback, math, secrets, argparse, fcntl, contextlib
from pathlib import Path
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit, parse_qs
import numpy as np, msgpack
from PIL import Image
from websockets.sync.server import serve
from websockets.exceptions import ConnectionClosed

ROOT = Path(__file__).resolve().parent
from g2_sim import run_native, NativeStartupError, container_info
from settings import CONTAINER, GENIE, CONTAINER_USER
from protocol import read_request, choose_prompt, PROMPTS, unpack, wire_result
from kinematics import G2Kinematics

try:
    from aim import HeadAim
except ImportError:
    HeadAim = None


def nativejson(o):
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, np.generic):
        return o.item()
    raise TypeError(type(o).__name__)


def dumps(x):
    return json.dumps(
        x, default=nativejson, ensure_ascii=False, allow_nan=False, separators=(",", ":")
    )


def save(path, x):
    t = path.with_suffix(".tmp")
    t.write_text(dumps(x) + "\n")
    os.replace(t, path)


def encode(a):
    b = io.BytesIO()
    im = Image.fromarray(a)
    im.save(b, format="JPEG", quality=92)
    return "data:image/jpeg;base64," + base64.b64encode(b.getvalue()).decode()


def parse(command):
    if not isinstance(command, str) or len(command) > 120:
        raise ValueError("Invalid command")
    words = command.strip().lower().replace(",", " ").split()
    if not words:
        raise ValueError("Empty command")
    op = words[0]
    counts = {
        "move": (3,),
        "goto": (3,),
        "turn": (3,),
        "joint": (2,),
        "down": (0, 1),
        "open": (0,),
        "close": (0,),
        "wait": (1,),
        "aim": (3,),
        "end": (0,),
    }
    if op not in counts or len(words) - 1 not in counts[op]:
        raise ValueError("Check command and number of arguments")
    vals = [float(x) for x in words[1:]]
    if not all(math.isfinite(x) and abs(x) <= 10000 for x in vals):
        raise ValueError("Invalid value")
    return op, vals


def plan(kin, q, g, side, end, target, cmd):
    op, v = parse(cmd)
    if op == "aim":
        raise ValueError("aim only reads a calibrated pixel")
    qi = 0 if side == "left" else 1
    target = target.copy()
    if op == "joint":
        if not v[0].is_integer() or not 1 <= v[0] <= 7:
            raise ValueError("Joint number must be 1 to 7")
        path = kin.joint(q, side, int(v[0]), v[1])
    elif op == "down":
        path = kin.down(q, side, yaw_deg=v[0] if v else None, end_pose=end)
    elif op == "turn":
        path = kin.move(q, side, rpy_deg=v, end_pose=end)
    elif op in ("move", "goto"):
        delta = np.array(v)
        if op == "goto":
            delta = delta - np.asarray(kin.pose(q, side, end_pose=end)["xyz_mm"])
        path = kin.move(q, side, xyz_mm=delta.tolist(), end_pose=end)
    else:
        if op in ("open", "close"):
            target[qi] = 0.785 if op == "open" else 0.0
            n = 22
        elif op == "wait":
            if not v[0].is_integer() or not 1 <= v[0] <= 60:
                raise ValueError("wait requires 1 to 60 steps")
            n = int(v[0])
        elif op == "end":
            n = 1
        else:
            raise ValueError(op)
        path = np.tile(q, (n, 1))
    path = np.asarray(path, float)
    if (
        path.ndim != 2
        or path.shape[1] != 14
        or not 1 <= len(path) <= 160
        or not np.isfinite(path).all()
    ):
        raise ValueError("Invalid path")
    if abs(np.diff(np.vstack([q, path]), axis=0)).max() > 0.06001:
        raise ValueError("Waypoint too large. Reduce distance.")
    if not np.allclose(path[:, 7 - 7 * qi : 14 - 7 * qi], q[7 - 7 * qi : 14 - 7 * qi]):
        raise ValueError("Unexpected inactive arm motion")
    gap = np.array(g, dtype=float)
    grips = []
    for _ in path:
        gap += np.clip(target - gap, -0.055, 0.055)
        grips.append(-gap.copy())
    r = wire_result(path, np.array(grips))
    if op == "end":
        r["episode_done"] = True
    return r, target, len(path)


class Console:
    def __init__(self, root, a):
        self.root, self.args = root, a
        self.kin = G2Kinematics()
        self.lock = threading.Condition()
        self.current = None
        self.key = secrets.token_urlsafe(32)
        self.sch = [int(x) for x in a.instances.split(",")]
        self.tokens = {}
        self.pending = None
        self.images = {}
        self.finished = threading.Event()
        self.hist = {}
        self.status = {
            "ok": True,
            "phase": "loading",
            "seq": secrets.randbelow(10**7) + 1,
            "note": "Waiting for GenieSim",
            "run": root.name,
            "pid": os.getpid(),
            "plan": self.sch,
            "mode": "link_test" if a.check_link else "desktop",
            "steps": 0,
            "commands": 0,
        }
        self.status["seed"] = a.seed
        if a.relaxed:
            from relaxed_mode import LIMITS

            self.status.update(relaxed=True, stage_limits=list(LIMITS))
        self.trace = root / "events.jsonl"
        self.trace.touch()
        self.write()

    def emit(self, event, **data):
        with self.trace.open("a") as f:
            f.write(dumps(dict(t=time.time(), event=event, **data)) + "\n")

    def write(self):
        save(self.root / "status.json", self.status)

    def set(self, **d):
        with self.lock:
            self.status.update(d)
            self.write()

    def state(self, since):
        with self.lock:
            return dict(self.status, images=self.images if since != self.status["seq"] else {})

    def sandbox(self):
        return Path((self.root / "block_sandbox.txt").read_text().strip())

    def watch_failure(self):
        # A timeout can interrupt a chunk before the next infer() is sent.
        while not self.finished.wait(0.25):
            try:
                held = json.loads((self.sandbox() / "sky_failed.json").read_text())
            except FileNotFoundError:
                continue
            with self.lock:
                if self.finished.is_set() or self.status.get("instance") != held["instance"]:
                    continue
                try:
                    rows = collect(self, partial=True)
                    note = "本场未成功，仿真已暂停。点击“重置本场”重试。"
                except Exception as exc:
                    self.emit("score_error", error=str(exc))
                    rows = []
                    note = "本场未成功，评分文件待核查。仿真已暂停，可重置本场。"
                self.emit("failed_wait", **held)
                self.set(
                    phase="failed_wait", results=rows, note=note, actual_steps=held["actual_steps"]
                )
                return

    def submit(self, z):
        with self.lock:
            if self.args.check_link:
                raise ValueError("Test session does not accept desktop actions")
            if (
                self.status["phase"] != "ready"
                or z.get("seq") != self.status["seq"]
                or self.pending is not None
            ):
                raise ValueError("Wait for the latest observation and submit once.")
            op, v = parse(z["cmd"])
            if op == "aim":
                if not self.status["calibration"].get("available"):
                    raise ValueError("No calibrated camera on this frame")
                pt = self.camera.project(*v)
                self.emit("pixel", seq=z["seq"], input=v, xyz_mm=pt)
                return dict(ok=True, xyz_mm=pt)
            return self.accept(z["cmd"], "desktop")

    def accept(self, c, source):
        q, g, end, side = self.context
        reply, target, n = plan(self.kin, q, g, side, end, self.target, c)
        self.target = target
        reply["need_depth"] = self.camera is not None and not self.status["calibration"].get(
            "available", False
        )
        seq = self.status["seq"]
        self.emit(
            "command",
            seq=seq,
            source=source,
            instance=self.status["instance"],
            cmd=c,
            wait_seconds=time.monotonic() - self.opened,
            steps=n,
            result=reply,
        )
        self.pending = reply
        self.hist[self.current].append(c)
        self.set(
            phase="running",
            note="Executing " + c,
            commands=self.status["commands"] + 1,
            last=c,
            steps=self.status["steps"] + n,
        )
        print("ACTION", self.status["instance"], seq, c, n, flush=True)
        self.lock.notify_all()
        return dict(ok=True, steps=n)

    def infer(self, p):
        done = bool(p.get("episode_done", False))
        obs, q, g, s = read_request(p, images=not done)
        key = choose_prompt(p["task_name"], p["prompt"]) if not done else None
        with self.lock:
            # Standard GenieSim sends no custom episode identifier. The CLI
            # permits a single scene, or two scenes with distinct arms.
            # A reset always starts a fresh process, so arm + run is unambiguous.
            token = p.get("v4_episode_token") or (
                self.current if done else ("left" if key == PROMPTS[0] else "right")
            )
            if done:
                if self.current == token and self.status["phase"] != "failed_wait":
                    self.emit("native_end", instance=self.status.get("instance"), token=token)
                    self.set(phase="switching", note="Native simulator ended the episode")
                return dict(wire_result(q[None], -g[None]), episode_done=True)
            if not token:
                raise ValueError("No native episode token")
            if token != self.current:
                if token in self.tokens or len(self.tokens) >= len(self.sch):
                    raise ValueError("Unexpected episode")
                i = self.sch[len(self.tokens)]
                if self.args.relaxed:
                    verified = json.loads((self.sandbox() / "sky_ready.json").read_text())
                    if verified != {"instance": i, "stage_limits": self.status["stage_limits"]}:
                        raise RuntimeError("Skydive scene limits not verified")
                    self.emit("limits_verified", **verified)
                self.tokens[token] = i
                self.current = token
                self.hist[token] = []
                self.camera = HeadAim() if HeadAim else None
                self.target = np.array(g)
                self.status.update(
                    instance=i, steps=0, commands=0, last="", ordinal=len(self.tokens)
                )
            i = self.tokens[token]
            side = "left" if i < 10 else "right"
            if key != PROMPTS[int(i >= 10)]:
                raise ValueError("Native arm mismatch")
            end = p["states"]
            cal = {"available": False, "reason": "No calibration"}
            if self.camera:
                try:
                    head = {
                        k: v
                        for k, v in p["images"]["head"].items()
                        if k in ("calibration", "snapshot_id", "width", "height")
                    }
                    cal = self.camera.update(
                        {
                            "images": {"head": head},
                            "states": p["states"],
                            "v4_episode_token": token,
                            "episode_idx": p.get("episode_idx"),
                        }
                    )
                except Exception as e:
                    cal = {"available": False, "reason": str(e)}
            pose = self.kin.pose(q, side, end_pose=end)
            self.context = (q, g, end, side)
            self.opened = time.monotonic()
            seq = self.status["seq"] + 1
            self.images = {k: encode(obs[k]) for k in ["top_head", "hand_left", "hand_right"]}
            self.pending = None
            self.emit(
                "observe",
                instance=i,
                seq=seq,
                episode=token,
                arm=side,
                state16=s,
                pose=pose,
                calibration=cal,
                prompt=key,
            )
            self.set(
                seq=seq,
                phase="ready",
                arm=side,
                note="Physics paused. Waiting for a command.",
                calibration=cal,
                pose=pose,
                joints_deg=np.degrees(q[:7] if side == "left" else q[7:]),
                gap_rad=g[int(side == "right")],
                state16=s,
                prompt=key,
            )
            print(
                "OBS",
                i,
                side,
                seq,
                self.status["steps"],
                "calibration",
                cal.get("available"),
                flush=True,
            )
            if self.args.check_link:
                idx = len(self.hist[token])
                if idx == 0:
                    for k, url in self.images.items():
                        (self.root / f"test_{i}_{k}.jpg").write_bytes(
                            base64.b64decode(url.split(",")[1])
                        )
                self.accept(
                    ["wait 2", "joint 7 1", "joint 7 -1", "end"][min(idx, 3)], "wiring_only"
                )
            while self.pending is None:
                if time.monotonic() - self.opened > self.args.idle:
                    self.emit("idle_timeout", instance=i)
                    os.kill(os.getpid(), signal.SIGTERM)
                    raise TimeoutError("Idle timeout")
                self.lock.wait(1)
            reply, self.pending = self.pending, None
            return reply

    def ws(self, conn):
        try:
            for message in conn:
                req = unpack(message)
                if req["method"] == "reset":
                    res = {"reset": True}
                elif req["method"] == "infer":
                    res = self.infer(req["params"])
                else:
                    raise ValueError("Unknown method")
                response = {"result": res}
                if "id" in req:
                    response["id"] = req["id"]
                conn.send(msgpack.packb(response, use_bin_type=True))
        except ConnectionClosed:
            pass
        except Exception as ex:
            traceback.print_exc()
            self.emit("error", error=str(ex))
            self.set(phase="error", note=str(ex))
            with contextlib.suppress(Exception):
                conn.send(
                    msgpack.packb(
                        {"error": {"code": -32000, "message": str(ex)}}, use_bin_type=True
                    )
                )


def make_http(h):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def out(self, status, x, html=False):
            b = x if html else dumps(x).encode()
            self.send_response(status)
            self.send_header(
                "Content-Type", ("text/html" if html else "application/json") + "; charset=utf-8"
            )
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Frame-Options", "DENY")
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            with contextlib.suppress(BrokenPipeError, ConnectionResetError):
                self.wfile.write(b)

        def handle_request(self, is_post):
            try:
                if self.headers.get("Host") not in ("127.0.0.1:18761", "localhost:18761"):
                    return self.out(403, {"ok": False})
                if self.headers.get("Origin") not in (
                    None,
                    "http://127.0.0.1:18761",
                    "http://localhost:18761",
                ):
                    return self.out(403, {"ok": False})
                addr = urlsplit(self.path)
                if not is_post and addr.path in ("/", "/index.html"):
                    return self.out(200, (ROOT / "index.html").read_bytes(), True)
                if not secrets.compare_digest(self.headers.get("X-G2-Key", ""), h.key):
                    return self.out(403, {"ok": False, "error": "Access key expired"})
                if addr.path == "/state" and not is_post:
                    return self.out(200, h.state(int(parse_qs(addr.query).get("since", ["-1"])[0])))
                if addr.path == "/cmd" and is_post:
                    n = int(self.headers.get("Content-Length", 0))
                    if not 1 <= n <= 1024 or self.headers.get_content_type() != "application/json":
                        raise ValueError("Invalid command body")
                    return self.out(200, h.submit(json.loads(self.rfile.read(n))))
                self.out(404, {"ok": False})
            except Exception as exc:
                self.out(400, {"ok": False, "error": str(exc)})

        def do_GET(self):
            self.handle_request(False)

        def do_POST(self):
            self.handle_request(True)

    return Handler


def collect(c, partial=False):
    sandbox = c.sandbox()
    paths = list(
        (sandbox / "output" / "benchmark" / "table_task_2_g2_op" / "place_block_into_box").glob(
            "evaluate_ret_*.json"
        )
    )
    if len(paths) != 1:
        raise RuntimeError("Check original score file")
    raw = json.loads(paths[0].read_text())
    save(c.root / "native_results.json", raw)
    rows = []
    for j, r in enumerate(raw["details"]):
        key = list(c.tokens)[j]
        i = c.tokens[key]
        cmd = c.hist[key]
        result = r["result"]
        scores = result.get("scores", {})
        steps = {x["name"]: x["score"] for x in scores.get("STEPS", [])}
        dispatch = r.get("policy_dispatch_count")
        legal = (
            result.get("code") in (0, 2)
            and r["sub_task_name"] == "place_block_into_box"
            and r["robot_type"] == "G2_omnipicker"
            and choose_prompt("place_block_into_box", r["task_instruction"])
            == PROMPTS[int(i >= 10)]
            and dispatch == len(cmd)
            and scores.get("E2E") in (0, 1)
        )
        rows.append(
            dict(
                instance=i,
                arm="left" if i < 10 else "right",
                source=c.status["mode"],
                actions=len(cmd),
                dispatch=dispatch,
                ended_by_command="end" in cmd,
                valid=legal and not c.args.check_link,
                follow=steps.get("Follow"),
                pickup=steps.get("PickUpOnGripper"),
                inside=steps.get("Inside"),
                e2e=scores.get("E2E"),
                code=result.get("code"),
            )
        )
    save(c.root / "results.json", rows)
    if len(rows) != (len(c.tokens) if partial else len(c.sch)):
        raise RuntimeError("Incomplete native benchmark")
    if partial and (not rows or rows[-1]["e2e"] != 0):
        raise RuntimeError("Expected a failed native score")
    if c.args.check_link:
        if not all(c.hist[t] == ["wait 2", "joint 7 1", "joint 7 -1", "end"] for t in c.tokens):
            raise RuntimeError("Test command sequence incomplete")
    elif not all(row["valid"] for row in rows):
        raise RuntimeError("Native validation failed. See results.json")
    return rows


def run(a):
    lock = (ROOT / ".instance.lock").open("a")
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    a.container = CONTAINER
    a.genie_root = str(GENIE)
    a.container_user = CONTAINER_USER
    a.python_bin = sys.executable
    a.port = 18762
    a.native_startup_timeout = 240
    a.episodes = 1
    container_info(a)
    root = (
        ROOT
        / "results"
        / (datetime.now().strftime("%Y%m%d_%H%M%S_%f") + ("_test" if a.check_link else "_desktop"))
    )
    root.mkdir(parents=True)
    save(root / "config.json", vars(a))
    c = Console(root, a)
    launch = contextlib.nullcontext()
    if a.relaxed:
        from relaxed_mode import private_launch

        launch = private_launch()
    with (
        ThreadingHTTPServer(("127.0.0.1", 18761), make_http(c)) as api,
        serve(
            c.ws,
            "127.0.0.1",
            a.port,
            origins=[None],
            max_size=32_000_000,
            compression=None,
            ping_interval=20,
            ping_timeout=90,
        ) as w,
    ):
        for server in (api, w):
            threading.Thread(target=server.serve_forever, daemon=True).start()
        (ROOT / ".access").write_text(c.key)
        current = ROOT / ".current_link"
        current.unlink(missing_ok=True)
        current.symlink_to(root, target_is_directory=True)
        current.replace(ROOT / "latest")
        print("Run directory", root, flush=True)

        def interrupt(*args):
            signal.signal(signal.SIGTERM, signal.SIG_IGN)
            signal.signal(signal.SIGINT, signal.SIG_IGN)
            raise KeyboardInterrupt()

        signal.signal(signal.SIGTERM, interrupt)
        signal.signal(signal.SIGINT, interrupt)
        try:
            if a.relaxed:
                threading.Thread(target=c.watch_failure, daemon=True).start()
            with launch:
                for attempt in range(1, 4):
                    try:
                        run_native(a, "block", root, c.trace, attempt)
                        break
                    except NativeStartupError:
                        if c.tokens or attempt >= 3:
                            raise
                        c.set(phase="loading", note="Retrying simulator startup")
                        time.sleep(3)
            rows = collect(c)
            if a.relaxed and rows[-1]["e2e"] == 0:
                c.set(
                    phase="failed_wait",
                    note="本场未成功，仿真进程已退出。点击“重置本场”重新加载。",
                    results=rows,
                )
                while True:
                    time.sleep(60)
            c.set(
                phase="done",
                note="Wiring test only" if a.check_link else "Complete. Native result saved.",
                results=rows,
            )
            print("FINISHED", dumps(rows), flush=True)
            if not a.check_link:
                time.sleep(60)
        except KeyboardInterrupt:
            if c.status["phase"] != "done":
                c.set(phase="stopped", note="Session stopped. No result claimed.")
            print("Stopped this run.", flush=True)
        except BaseException as e:
            c.set(phase="error", note=str(e))
            raise
        finally:
            c.finished.set()
            w.shutdown()
            api.shutdown()
            (ROOT / ".access").unlink(missing_ok=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=["run"])
    p.add_argument(
        "--instances",
        choices=["0,10", *map(str, range(20))],
        default="0,10",
        help="Single block scene 0-9 (left), 10-19 (right), or the default pair 0,10",
    )
    p.add_argument(
        "--seed", type=int, default=1, help="GenieSim benchmark seed, retained on scene reset"
    )
    g = p.add_mutually_exclusive_group()
    g.add_argument("--headless", action="store_true")
    g.add_argument("--view", dest="headless", action="store_false")
    p.set_defaults(headless=False)
    p.add_argument("--idle", type=int, default=1800, help="Max seconds waiting per command")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument(
        "--check-link", action="store_true", help="Separate simulation wiring test only"
    )
    mode.add_argument(
        "--relaxed",
        action="store_true",
        help="Skydive practice: 1000/3000/3000 stage limits, manual reset after failure",
    )
    args = p.parse_args()
    if args.idle < 1:
        p.error("idle must be positive")
    if not 0 <= args.seed <= 2147483647:
        p.error("Seed must be in 0..2147483647")
    run(args)
