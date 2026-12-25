"""G2 CoRobot MessagePack protocol, calibration and command encoding."""

import io
import numpy as np
import msgpack
from PIL import Image

PROMPTS = {
    i: f"Use your {hand} arm to pick up the yellow cylindrical block and insert it into the round hole of the block box."
    for i, hand in enumerate(("left", "right"))
}
JOINT_COLUMNS = [0, 1, 2, 3, 4, 5, 6, 8, 9, 10, 11, 12, 13, 14]
GRIPPER_COLUMNS = [7, 15]
SETTINGS = {
    "allowed_tasks": ["place_block_into_box"],
    "allowed_robot_types": ["G2_omnipicker"],
    "gripper_wire_scale": -1.0,
}


def choose_prompt(task, text):
    def normalize(value):
        return " ".join(str(value).lower().strip().rstrip(".").split())

    if task != "place_block_into_box":
        raise ValueError(f"Unexpected GenieSim task: {task}")
    lookup = {normalize(p): p for p in PROMPTS.values()}
    for i, hand in enumerate(("left", "right")):
        for shape in ("circular", "round"):
            source = (
                f"The {hand} arm picks up the yellow {shape} block from the table, "
                "place the yellow round block into the round hole of the block box."
            )
            lookup[normalize(source)] = PROMPTS[i]
    if normalize(text) not in lookup:
        raise ValueError("Expected the G2 yellow cylinder task, instance 0–19")
    return lookup[normalize(text)]


def gripper_observation(angle):
    return np.clip(np.clip(153.6 * (0.78 - np.asarray(angle)), 0, 120) / 119.808, 0, 1)


def _numeric_array_hook(value):
    # The official check-inference probe optionally wraps NumPy arrays.
    if b"__ndarray__" in value:
        dtype = np.dtype(value[b"dtype"])
        shape = tuple(value[b"shape"])
        if (
            dtype.kind not in "fibu"
            or len(shape) > 4
            or any(not isinstance(n, int) or n < 0 for n in shape)
        ):
            raise ValueError("Unsupported probe array dtype or shape")
        return np.frombuffer(value[b"data"], dtype=dtype).reshape(shape)
    if b"__npgeneric__" in value:
        dtype = np.dtype(value[b"dtype"])
        if dtype.kind not in "fibu":
            raise ValueError("Unsupported probe scalar dtype")
        return dtype.type(value[b"data"]).item()
    return value


def unpack(data):
    if not isinstance(data, bytes):
        raise ValueError("Expected binary MessagePack, not JSON text")
    return msgpack.unpackb(data, raw=False, object_hook=_numeric_array_hook, strict_map_key=False)


def vector(value, size, name):
    result = np.asarray(value, dtype=np.float64)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise ValueError(f"{name} must contain {size} finite numbers")
    return result


def decode_image(value):
    if not isinstance(value, dict) or value.get("encoding", "").upper() not in (
        "JPEG",
        "JPG",
        "PNG",
    ):
        raise ValueError("Expected a CoRobot JPEG/PNG image block")
    blob = value.get("image_data")
    if not isinstance(blob, bytes) or not 0 < len(blob) <= 8_000_000:
        raise ValueError("Invalid encoded image")
    with Image.open(io.BytesIO(blob)) as image:
        if image.width * image.height > 16_000_000:
            raise ValueError("Image is too large")
        if image.size != (int(value["width"]), int(value["height"])):
            raise ValueError("Encoded image size disagrees with metadata")
        # PIL decodes JPEG as RGB. A second BGR->RGB conversion would be wrong.
        return np.asarray(image.convert("RGB")).copy()


def parse_observation(params, settings, *, images=True):
    task = params.get("task_name", "")
    if task not in settings["allowed_tasks"]:
        raise ValueError(f"Bridge is for place_block_into_box; received task {task!r}")
    robot = params.get("robot_type", "")
    if robot not in settings["allowed_robot_types"]:
        raise ValueError(f"Expected G2 omnipicker; received robot_type {robot!r}")
    if params.get("ee_type") not in (None, "", "omnipicker"):
        raise ValueError("Unsupported end effector; this adapter is for G2 omnipicker")
    states = params["states"]
    joints = vector(states["arm_joint_states"], 14, "arm_joint_states")
    wire = vector(states["gripper_states"], 2, "gripper_states")
    angles = wire / settings["gripper_wire_scale"]
    if np.any(angles < -0.04) or np.any(angles > 0.83):
        raise ValueError("Gripper values do not match omnipicker signed radians")
    observation = {"state": np.r_[joints, gripper_observation(angles)].astype(np.float32)}
    if images:
        for source, destination in [
            ("head", "top_head"),
            ("hand_left", "hand_left"),
            ("hand_right", "hand_right"),
        ]:
            observation[destination] = decode_image(params["images"][source])
    return observation, joints, np.clip(angles, 0, 0.785)


def wire_result(joints, grippers):
    return {
        "left_arm": {"kind": "JOINT_ABS", "values": joints[:, :7].tolist()},
        "right_arm": {"kind": "JOINT_ABS", "values": joints[:, 7:].tolist()},
        "left_effector": grippers[:, :1].tolist(),
        "right_effector": grippers[:, 1:2].tolist(),
        "need_depth": False,
        "history": {"interval": 0, "last_n": 0},
    }


def read_request(params, *, images=True):
    obs, q, gap = parse_observation(params, SETTINGS, images=images)
    state = np.empty(16, np.float32)
    state[JOINT_COLUMNS] = q
    state[GRIPPER_COLUMNS] = obs["state"][-2:]
    return obs, q, gap, state
