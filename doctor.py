"""Check prerequisites without starting a simulation or writing to its source tree."""

import argparse
import importlib
import os
import socket
import subprocess
import sys

from settings import ROOT, GENIE, CONTAINER, CONTAINER_USER, PACKAGE, URDF, TASK


def run():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--relaxed", action="store_true", help="also verify the practice overlay hooks"
    )
    args = parser.parse_args()
    issues = []

    def check(name, ok, note=""):
        print(("[OK] " if ok else "[!!] ") + name + ("  " + str(note) if note else ""))
        if not ok:
            issues.append(name)

    check(
        "Linux and Python >= 3.10",
        sys.platform.startswith("linux") and sys.version_info >= (3, 10),
        sys.version.split()[0],
    )
    for mod in ["numpy", "scipy", "PIL", "websockets.sync.server", "msgpack"]:
        try:
            importlib.import_module(mod)
            check(mod, True)
        except ImportError as exc:
            check(mod, False, exc)
    check("G2 URDF", URDF.is_file(), URDF)
    check("Benchmark", (PACKAGE / "config" / (TASK + ".yaml")).is_file(), TASK)
    check(
        "Writable bridge & workspace", os.access(ROOT, os.W_OK) and os.access(GENIE, os.W_OK), GENIE
    )
    if args.relaxed:
        from relaxed_mode import _problem, _instrument, PACKAGE as REL, PROBLEMS

        try:
            _instrument(GENIE / "source" / REL / "task_benchmark.py")
            for n in range(20):
                _problem(GENIE / "source" / PROBLEMS / str(n) / "problems.json")
            check("Practice overlay and all 20 layouts", True)
        except (OSError, ValueError, KeyError, RuntimeError, SyntaxError) as exc:
            check("Practice overlay", False, exc)
    for n in (18761, 18762, 18763):
        with socket.socket() as s:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                s.bind(("127.0.0.1", n))
                check(f"Loopback port {n}", True)
            except OSError as exc:
                check(f"Loopback port {n}", False, exc)
    try:
        from g2_sim import container_info
        from types import SimpleNamespace

        mount = container_info(SimpleNamespace(container=CONTAINER))
        check("Docker host network and writable mount", True, mount)
        cmd = [
            "docker",
            "exec",
            "--user",
            CONTAINER_USER,
            "--env",
            "HOME=/home/" + CONTAINER_USER,
            "--workdir",
            mount,
            CONTAINER,
            "bash",
            "-ic",
            'command -v geniesim >/dev/null && test -d "${SIM_ASSETS:-/geniesim_assets}" && test -w . && id -u',
        ]
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=18)
        check(
            "Running container, CLI, asset directory and writable project",
            out.returncode == 0,
            CONTAINER if not out.returncode else "Check Docker, geniesim and the asset mount",
        )
        if not out.returncode:
            uid = int(out.stdout.strip().splitlines()[-1])
            check(
                "Simulator can access new private run directories",
                uid == os.getuid(),
                f"host UID {os.getuid()}, container UID {uid}",
            )
    except (
        OSError,
        ValueError,
        KeyError,
        RuntimeError,
        subprocess.SubprocessError,
        IndexError,
    ) as exc:
        check("Docker / GenieSim", False, exc)
    print(f"{len(issues)} check(s) failed." if issues else "Ready for the --check-link smoke test.")
    return int(bool(issues))


if __name__ == "__main__":
    raise SystemExit(run())
