"""Linux host launcher for the G2 block benchmark. Does not load a policy."""

import json
import os
from pathlib import Path
import queue
import shlex
import subprocess
import sys
import threading
import time

from settings import GENIE, TASK, CONTAINER_USER


class NativeStartupError(RuntimeError):
    """A timeout before the first request is safe to retry."""


def container_info(args, start=False):
    info = json.loads(subprocess.check_output(["docker", "inspect", args.container], text=True))[0]
    if info["HostConfig"]["NetworkMode"] != "host":
        raise RuntimeError("GenieSim needs host networking to reach the loopback bridge")
    mount = next(
        (
            m["Destination"]
            for m in info["Mounts"]
            if Path(m["Source"]).resolve() == GENIE and m.get("RW")
        ),
        None,
    )
    if not mount:
        raise RuntimeError(f"No writable project mount for {GENIE}. Check GENIESIM_ROOT.")
    if start and not info["State"]["Running"]:
        subprocess.run(["docker", "start", args.container], check=True)
        time.sleep(2)
    return mount


def native_command(args, task, run_dir, attempt=1):
    if task != "block":
        raise ValueError("This launcher only supports the G2 block benchmark")
    mount = container_info(args, start=True)
    tag = task if attempt == 1 else f"{task}_retry{attempt}"
    sandbox = GENIE / ".g2_skydive_runs" / run_dir.name / tag
    sandbox.mkdir(parents=True, exist_ok=False)
    (sandbox / "source").symlink_to(Path(mount) / "source", target_is_directory=True)
    root = Path(mount) / sandbox.relative_to(GENIE)
    command = [
        "geniesim",
        "benchmark",
        "run",
        TASK,
        f"--infer-host=127.0.0.1:{args.port}",
        "--benchmark.model_arc=corobot",
        "--benchmark.enable_vec=0",
        "--benchmark.preview=false",
        "--benchmark.interactive=false",
        "--benchmark.pause_physics_during_inference=true",
        "--benchmark.policy_action_interp_substeps=1",
        f"--app.headless={str(args.headless).lower()}",
        "--app.rendering_step=30",
        f"--benchmark.seed={args.seed}",
        "--benchmark.num_episode=1",
        f"--benchmark.instance_ids={args.instances}",
        "--benchmark.record=false",
    ]
    marker = "g2sky/" + run_dir.name + "/" + tag
    shell = "export SIM_REPO_ROOT=" + shlex.quote(str(root)) + "; " + shlex.join(command)
    cmd = [
        "docker",
        "exec",
        "--user",
        CONTAINER_USER,
        "--env",
        "HOME=/home/" + CONTAINER_USER,
        "--env",
        "G2_NATIVE_RUN=" + marker,
        "--workdir",
        mount,
        args.container,
        "bash",
        "-ic",
        shell,
    ]
    return cmd, sandbox, marker


# The marker is unique to this launch. Never stop the user's shared container.
_STOP = r"""
from pathlib import Path
import os, signal, sys, time
tag = ("G2_NATIVE_RUN=" + sys.argv[1]).encode()
def belongs(p):
    try:
        return tag in (p / "environ").read_bytes().split(b"\0")
    except OSError:
        return False
for sig in (signal.SIGTERM, signal.SIGKILL):
    targets = [p for p in Path("/proc").iterdir() if p.name.isdecimal()
               and int(p.name) > 1 and int(p.name) != os.getpid() and belongs(p)]
    if not targets:
        break
    for p in targets:
        try:
            if belongs(p):
                os.kill(int(p.name), sig)
        except ProcessLookupError:
            pass
    if sig == signal.SIGTERM:
        time.sleep(5)
"""


def stop_native(args, marker):
    cmd = [
        "docker",
        "exec",
        "--user",
        CONTAINER_USER,
        args.container,
        "python3",
        "-c",
        _STOP,
        marker,
    ]
    try:
        subprocess.run(cmd, timeout=25, check=True)
    except (subprocess.SubprocessError, OSError) as exc:
        print("Native cleanup warning:", marker, exc, file=sys.stderr, flush=True)


def run_native(args, task, run_dir, trace, attempt=1):
    cmd, sandbox, marker = native_command(args, task, run_dir, attempt)
    (run_dir / f"{task}_sandbox.txt").write_text(str(sandbox) + "\n")
    native_log = run_dir / f"native_{sandbox.name}.log"
    print("GenieSim log", native_log, flush=True)
    baseline = trace.stat().st_size
    deadline = time.monotonic() + args.native_startup_timeout
    incoming = queue.Queue()
    proc = subprocess.Popen(
        cmd,
        stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        errors="replace",
        bufsize=1,
        start_new_session=True,
    )

    def read_lines():
        try:
            for line in proc.stdout:
                incoming.put(line)
        finally:
            incoming.put(None)

    threading.Thread(target=read_lines, daemon=True).start()
    finished = False
    try:
        with native_log.open("w", encoding="utf-8", buffering=1) as out:
            while True:
                try:
                    line = incoming.get(timeout=1)
                except queue.Empty:
                    line = ""
                if line is None:
                    break
                if line:
                    out.write(line)
                    sys.stdout.write(line)
                    sys.stdout.flush()
                started = trace.stat().st_size > baseline
                if "RenderCallTimeout:" in line and "exceeded its deadline" in line:
                    issue = RuntimeError if started else NativeStartupError
                    raise issue(f"Render timeout. Inspect {native_log}")
                if not started and time.monotonic() > deadline:
                    raise NativeStartupError(f"No first observation. Inspect {native_log}")
        if proc.wait():
            raise subprocess.CalledProcessError(proc.returncode, cmd)
        if trace.stat().st_size <= baseline:
            raise RuntimeError(f"No CoRobot request. Inspect {native_log}")
        finished = True
    finally:
        if not finished:
            stop_native(args, marker)
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
        if proc.stdout:
            proc.stdout.close()
