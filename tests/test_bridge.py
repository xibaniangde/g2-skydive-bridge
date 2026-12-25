"""Offline tests. No Docker, GUI, credentials or simulator assets required."""

from contextlib import redirect_stdout
import io
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import msgpack
import numpy as np
from PIL import Image

import bridge
import protocol
import restart_scene
import watch


class FakeKinematics:
    def pose(self, *args, **kwargs):
        return dict(xyz_mm=[200, 0, 900], tilt_deg=0.0, axis_z=[0, 0, -1])

    def joint(self, q, side, index, deg):
        result = q.copy()
        result[(0 if side == "left" else 7) + index - 1] += np.deg2rad(deg)
        return result[None]


def observation(side):
    buf = io.BytesIO()
    Image.new("RGB", (5, 4), (255, 0, 0)).save(buf, "JPEG")
    img = dict(image_data=buf.getvalue(), encoding="JPEG", width=5, height=4)
    return dict(
        task_name="place_block_into_box",
        robot_type="G2_omnipicker",
        prompt=f"The {side} arm picks up the yellow circular block from the table, "
        "place the yellow round block into the round hole of the block box.",
        states=dict(arm_joint_states=[0.0] * 14, gripper_states=[-0.785, -0.785]),
        images=dict(head=img, hand_left=img, hand_right=img),
    )


class BridgeTests(unittest.TestCase):
    def test_messagepack_and_rgb(self):
        msg = protocol.unpack(msgpack.packb(observation("left"), use_bin_type=True))
        obs, joints, gap, state = protocol.read_request(msg)
        self.assertEqual(obs["top_head"].shape, (4, 5, 3))
        self.assertGreater(int(obs["hand_right"][0, 0, 0]), 250)
        self.assertEqual(joints.shape, (14,))
        np.testing.assert_allclose(gap, [0.785, 0.785])
        np.testing.assert_allclose(state[[7, 15]], [0, 0])
        msg["images"]["head"]["width"] = 3
        with self.assertRaises(ValueError):
            protocol.read_request(msg)

    def test_invalid_inputs(self):
        for name, value in [("robot_type", "other"), ("task_name", "other")]:
            with self.assertRaises(ValueError):
                protocol.read_request({**observation("left"), name: value})
        with self.assertRaises(ValueError):
            protocol.choose_prompt("place_block_into_box", "some other task")
        for cmd in ["", "move nan 0 0", "close 1", "move 1 2", "other", "wait inf"]:
            with self.subTest(cmd=cmd), self.assertRaises(ValueError):
                bridge.parse(cmd)
        for cmd in ["wait 61", "wait 0", "wait 0.5", "joint 8 1", "joint 5 10"]:
            with self.subTest(cmd=cmd), self.assertRaises(ValueError):
                bridge.plan(
                    FakeKinematics(), np.zeros(14), np.zeros(2), "left", {}, np.zeros(2), cmd
                )

    def test_only_requested_gripper_changes(self):
        opened = np.array([0.785, 0.785])
        for i, side in enumerate(("left", "right")):
            reply, target, n = bridge.plan(
                FakeKinematics(), np.zeros(14), opened, side, {}, opened, "close"
            )
            self.assertEqual(n, 22)
            self.assertEqual(target[i], 0)
            self.assertEqual(target[1 - i], 0.785)
            self.assertEqual(reply[side + "_effector"][-1][0], 0)
            other = ("right", "left")[i]
            np.testing.assert_allclose(reply[other + "_effector"], -0.785)
            np.testing.assert_allclose(reply[other + "_arm"]["values"], 0)
        np.testing.assert_allclose(opened, [0.785, 0.785])

    def test_standard_scenes_do_not_require_custom_episode_tokens(self):
        args = SimpleNamespace(instances="0,10", check_link=True, seed=1, relaxed=False, idle=15)
        with (
            tempfile.TemporaryDirectory() as d,
            patch.object(bridge, "G2Kinematics", FakeKinematics),
            redirect_stdout(io.StringIO()),
        ):
            session = bridge.Console(Path(d), args)
            for side, instance in (("left", 0), ("right", 10)):
                msg = observation(side)
                for _ in range(4):
                    reply = session.infer(msg)
                self.assertTrue(reply["episode_done"])
                self.assertEqual(session.status["instance"], instance)
                self.assertEqual(session.status["commands"], 4)
                self.assertEqual(session.hist[side], ["wait 2", "joint 7 1", "joint 7 -1", "end"])
                session.infer({**msg, "episode_done": True})
                self.assertEqual(session.status["phase"], "switching")

    def test_stale_or_duplicate_submission_is_not_executed(self):
        args = SimpleNamespace(instances="0", check_link=False, seed=1, relaxed=False, idle=15)
        with (
            tempfile.TemporaryDirectory() as d,
            patch.object(bridge, "G2Kinematics", FakeKinematics),
        ):
            session = bridge.Console(Path(d), args)
            session.set(phase="ready", seq=100)
            for seq, pending in [(99, None), (100, {"already": "accepted"})]:
                session.pending = pending
                with self.assertRaises(ValueError):
                    session.submit({"seq": seq, "cmd": "wait 1"})
            self.assertEqual(session.status["commands"], 0)

    def test_reset_starts_at_current_scene(self):
        req = dict(seq=21, instance=10, run="20000101_000000_000000_desktop")
        status = dict(**req, plan=[0, 10], mode="desktop", phase="failed_wait", relaxed=True)
        self.assertEqual(restart_scene.valid_request(req, status), [10])
        for change in ({"seq": 20}, {"instance": 0}, {"relaxed": False}, {"mode": "link_test"}):
            with self.assertRaises(ValueError):
                restart_scene.valid_request(req, {**status, **change})

    def test_remote_viewer_uses_ssh_with_checked_host(self):
        args = SimpleNamespace(
            ssh="robot-host", remote_dir="~/test bridge", port=2222, identity=None
        )
        cmd = watch.transport(args)
        self.assertIn("StrictHostKeyChecking=yes", cmd)
        self.assertIn("2222", cmd)
        self.assertIn("'test bridge'", cmd[-1])
        args.ssh = "-bad"
        with self.assertRaises(ValueError):
            watch.transport(args)


if __name__ == "__main__":
    unittest.main()
