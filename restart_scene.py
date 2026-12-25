"""Operator-only retry of one GenieSim scenario. Never send a policy action."""

from pathlib import Path
import fcntl
import json
import os
import re
import signal
import subprocess
import sys
import time
import traceback


BASE = Path(__file__).resolve().parent
LOCK = BASE / ".retry.lock"
ERROR = BASE / ".retry_error"


def locked(exclusive=True):
    lock = LOCK.open("a")
    try:
        fcntl.flock(lock, (fcntl.LOCK_EX if exclusive else fcntl.LOCK_SH) | fcntl.LOCK_NB)
    except BlockingIOError:
        lock.close()
        return None
    return lock


def can_retry(state):
    return state.get("mode") == "desktop" and (
        state.get("phase") == "ready"
        or (state.get("phase") == "failed_wait" and state.get("relaxed") is True)
    )


def valid_request(req, state):
    plan = state.get("plan")
    valid_plan = (
        isinstance(plan, list)
        and all(type(i) is int and i in range(20) for i in plan)
        and (len(plan) == 1 or plan == [0, 10])
    )
    if (
        not can_retry(state)
        or not re.fullmatch(r"[0-9]{8}_[0-9]{6}_[0-9]{6}_desktop", str(state.get("run")))
        or any(req.get(k) != state.get(k) for k in ("run", "seq", "instance"))
        or not valid_plan
        or type(req.get("instance")) is not int
        or state.get("instance") not in state["plan"]
    ):
        raise ValueError("场景或画面已更新，未重置。请核对最新画面。")
    return state["plan"][state["plan"].index(state["instance"]) :]


def checked_target(req):
    root = (BASE / "latest").resolve(strict=True)
    s = json.loads((root / "status.json").read_text())
    remaining = valid_request(req, s)
    if root != BASE / "results" / s["run"]:
        raise ValueError("Unexpected run directory")
    cfg = json.loads((root / "config.json").read_text())
    if (
        cfg["mode"] != "run"
        or cfg["check_link"]
        or type(cfg["seed"]) is not int
        or not 0 <= cfg["seed"] <= 2147483647
        or cfg["seed"] != s.get("seed", 1)
        or cfg.get("relaxed", False) != s.get("relaxed", False)
        or cfg["episodes"] != 1
        or cfg["instances"] != ",".join(map(str, s["plan"]))
    ):
        raise ValueError("Only the active G2 desktop run can be reset")
    pid = s["pid"]
    if type(pid) is not int or pid <= 1:
        raise ValueError("No active simulator")
    proc = Path("/proc") / str(pid)
    argv = (proc / "cmdline").read_bytes().split(b"\0")
    if (
        proc.stat().st_uid != os.getuid()
        or (proc / "cwd").resolve() != BASE
        or not any(a == b"bridge.py" and b == b"run" for a, b in zip(argv, argv[1:]))
    ):
        raise ValueError("The desktop process has changed")
    if not Path(cfg["python_bin"]).samefile(proc / "exe"):
        raise ValueError("Bridge interpreter changed, cannot reset")
    return root, pid, remaining, cfg


def request_retry(req, state, lock):
    valid_request(req, state)
    root, pid, remaining, cfg = checked_target(req)
    if state["pid"] != pid:
        raise ValueError("The desktop process has changed")
    ERROR.unlink(missing_ok=True)
    params = {k: req[k] for k in ("run", "seq", "instance")}
    with (root / "retry.log").open("ab") as log:
        subprocess.Popen(
            [sys.executable, "-B", "-u", str(Path(__file__).resolve()), json.dumps(params)],
            cwd=BASE,
            stdin=subprocess.DEVNULL,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            pass_fds=(lock.fileno(),),
        )
    return {"ok": True, "resetting": True, "remaining": remaining}


def restart(req):
    os.umask(0o077)
    root, pid, remaining, cfg = checked_target(req)
    # Retain every original artifact. Only terminate the identified, paused run.
    with (root / "retry_request.json").open("w") as f:
        json.dump({**req, "remaining": remaining, "at": time.time()}, f)
    print("Manual retry", req["run"], remaining)
    if hasattr(os, "pidfd_open") and hasattr(signal, "pidfd_send_signal"):
        fd = os.pidfd_open(pid)
        try:
            if checked_target(req)[1] != pid:
                raise ValueError("The desktop process has changed")
            signal.pidfd_send_signal(fd, signal.SIGTERM)
        finally:
            os.close(fd)
    else:
        if checked_target(req)[1] != pid:
            raise ValueError("The desktop process has changed")
        os.kill(pid, signal.SIGTERM)
    until = time.monotonic() + 50
    with (BASE / ".instance.lock").open("a") as gate:
        while True:
            try:
                fcntl.flock(gate, fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except BlockingIOError:
                if time.monotonic() > until:
                    raise TimeoutError("Prior simulation is still closing")
                time.sleep(0.25)
    if (BASE / "latest").resolve() != root:
        raise RuntimeError("Another simulator already started")
    env = dict(os.environ)
    env["GENIESIM_ROOT"] = cfg["genie_root"]
    env["GENIESIM_USER"] = cfg["container_user"]
    env["GENIESIM_CONTAINER"] = cfg["container"]
    env["G2_SKY_PYTHON"] = cfg["python_bin"]
    command = [
        str(BASE / "g2sky"),
        "run",
        "--headless" if cfg["headless"] else "--view",
        "--instances",
        ",".join(map(str, remaining)),
        "--seed",
        str(cfg["seed"]),
        "--idle",
        str(int(cfg["idle"])),
    ]
    if cfg.get("relaxed"):
        command.append("--relaxed")
    # close_fds releases the retry lock for the new simulator when this worker exits.
    with (BASE / ("desktop_retry_" + req["run"] + ".log")).open("ab") as log:
        child = subprocess.Popen(
            command,
            cwd=BASE,
            env=env,
            start_new_session=True,
            stdin=subprocess.DEVNULL,
            stdout=log,
            stderr=subprocess.STDOUT,
        )
    for _ in range(100):
        if child.poll() is not None:
            raise RuntimeError("New simulator exited on startup")
        new = (BASE / "latest").resolve()
        if new != root:
            s = json.loads((new / "status.json").read_text())
            if s["pid"] != child.pid:
                raise RuntimeError("A different simulation started")
            (new / "retry_of.json").write_text(json.dumps(req))
            print("New run", new.name)
            return
        time.sleep(0.2)
    raise TimeoutError("New simulator delayed; check the simulation host")


if __name__ == "__main__":
    try:
        restart(json.loads(sys.argv[1]))
    except Exception:
        traceback.print_exc()
        ERROR.write_text("重置未完成，请在仿真主机上 检查上一场的 retry.log。")
        raise
