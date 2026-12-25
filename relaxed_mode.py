"""Private GenieSim overlay for interactive G2 practice. Only stdlib in the container."""

from contextlib import contextmanager
import json
import os
from pathlib import Path
import time

STAGES = ("Follow", "PickUpOnGripper", "Inside")
OFFICIAL = (200, 200, 400)
LIMITS = (1000, 3000, 3000)
PACKAGE = Path("geniesim_benchmark/src/geniesim_benchmark/benchmark")
PROBLEMS = PACKAGE / "config/llm_task/place_block_into_box"


def _publish(name, **fields):
    dest = Path(os.environ["SIM_REPO_ROOT"]) / name
    tmp = dest.with_suffix(".tmp")
    tmp.write_text(json.dumps(fields))
    tmp.replace(dest)
    print("SKYDIVE_RELAXED", name, fields, flush=True)


def verify(bench):
    """Check the constructed native objects, not just the requested JSON."""
    progress = bench.env.task.task_progress
    actual = [item["acion_obj"].max_step for item in progress if item["class_name"] == "StepOut"]
    instance = int(bench.env.init_task_config["scene"]["scene_instance_id"])
    if tuple(actual) != LIMITS or instance not in range(20):
        raise RuntimeError(f"Wrong Skydive practice scene or limits: {instance}, {actual}")
    _publish("sky_ready.json", instance=instance, stage_limits=actual)


def hold_if_failed(bench, evaluation):
    """Only block after the native score has been finalized and cached."""
    if evaluation.result["scores"]["E2E"] != 0 or bench.data_courier.stop_requested():
        return
    core = bench.api_core
    core.pause_physics()
    try:
        _publish(
            "sky_failed.json",
            instance=int(bench.env.init_task_config["scene"]["scene_instance_id"]),
            actual_steps=int(bench._sky_last_step),
        )
        while not (bench.data_courier.stop_requested() or core.exit or core.shutdown_requested()):
            time.sleep(0.25)
    finally:
        if core.physics_paused:
            core.resume_physics()


def _problem(src):
    obj = json.loads(src.read_text())
    stages = obj["problem1"]["Acts"][0]["ActionList"]
    if len(stages) != len(STAGES):
        raise RuntimeError(f"Unexpected stage count in {src}")
    for stage, name, old, new in zip(stages, STAGES, OFFICIAL, LIMITS):
        goal, timeout = stage["ActionSetWaitAny"]
        if list(goal) != [name] or timeout != {"StepOut": old}:
            raise RuntimeError(f"Unexpected {name} checker in {src}")
        timeout["StepOut"] = new
    return json.dumps(obj, indent=2) + "\n"


def _instrument(src):
    text = src.read_text()
    hooks = [
        (
            "        single_te.start_policy_statistics(self.policy)\n",
            "        from geniesim_benchmark.benchmark import _skydive_relaxed as sky\n"
            "        sky.verify(self)\n        single_te.start_policy_statistics(self.policy)\n",
        ),
        (
            "                        self.env.current_step = 0\n                        single_te.summarize_scores()\n",
            "                        self._sky_last_step = self.env.current_step\n"
            "                        self.env.current_step = 0\n                        single_te.summarize_scores()\n",
        ),
        (
            "                            self._cache_episode_result(single_te, self.env, episode_error)\n",
            "                            self._cache_episode_result(single_te, self.env, episode_error)\n"
            "                        if episode_error is None:\n"
            "                            from geniesim_benchmark.benchmark import _skydive_relaxed as sky\n"
            "                            sky.hold_if_failed(self, single_te)\n",
        ),
    ]
    for before, after in hooks:
        if text.count(before) != 1:
            raise RuntimeError("GenieSim version mismatch at " + before.strip())
        text = text.replace(before, after)
    compile(text, str(src), "exec")
    return text


def prepare(genie, sandbox, cmd):
    """Build a sparse tree in this run. Never write through a shared symlink."""
    mount = Path(cmd[cmd.index("--workdir") + 1])
    src, dst = Path(genie) / "source", sandbox / "source"
    first, sep, rest = cmd[-1].partition("; ")
    if (
        not sep
        or not first.startswith("export SIM_REPO_ROOT=")
        or not dst.is_symlink()
        or dst.readlink() != mount / "source"
    ):
        raise RuntimeError("Expected a new native GenieSim sandbox")
    native = PACKAGE / "task_benchmark.py"
    files = {
        native: _instrument(src / native),
        PACKAGE / "_skydive_relaxed.py": Path(__file__).read_text(),
    }
    for scene in range(20):
        file = PROBLEMS / str(scene) / "problems.json"
        files[file] = _problem(src / file)
    layers = {parent for file in files for parent in file.parents}
    cache = PACKAGE / "saved_task"
    dst.rename(sandbox / "shared_source")
    for sub in sorted(layers, key=lambda p: len(p.parts)):
        (dst / sub).mkdir()
        for child in (src / sub).iterdir():
            rel = sub / child.name
            if rel in layers or rel in files or rel == cache or child.name == "__pycache__":
                continue
            (dst / rel).symlink_to(mount / "source" / rel)
    (dst / cache).mkdir()
    for rel, content in files.items():
        (dst / rel).write_text(content)
    cmd[-1] = (
        first + sep + "export PYTHONDONTWRITEBYTECODE=1; "
        'export PYTHONPATH="$SIM_REPO_ROOT/source/geniesim_benchmark/src${PYTHONPATH:+:$PYTHONPATH}"; '
        + rest
    )


@contextmanager
def private_launch():
    # g2_sim is imported only in the host bridge; this process owns a single run.
    import g2_sim

    original = g2_sim.native_command

    def build(*args, **kwargs):
        cmd, sandbox, marker = original(*args, **kwargs)
        prepare(g2_sim.GENIE, sandbox, cmd)
        return cmd, sandbox, marker

    g2_sim.native_command = build
    try:
        yield
    finally:
        g2_sim.native_command = original
