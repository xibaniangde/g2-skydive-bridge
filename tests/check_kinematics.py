"""Check forward and inverse kinematics against the included numeric reference."""

import pathlib
import sys
import json

import numpy as np
from scipy.spatial.transform import Rotation as R

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import kinematics as kk


def verify():
    ref = json.loads(pathlib.Path(__file__).with_name("reference.json").read_text())
    kin = kk.G2Kinematics()
    waist = kk._forward(kin.waist, kk.REST_WAIST, np.eye(4))[0]
    fk_err = []
    ik_err = []
    path_peak = []
    for i, s, sign in ((0, "left", 1), (7, "right", -1)):

        def check(q, path):
            assert path.shape[1] == 14 and 0 < len(path) <= 160 and np.isfinite(path).all()
            peak = np.max(np.abs(np.diff(np.vstack([q, path]), axis=0)))
            assert peak <= kk.MAX_RAD_PER_STEP + 1e-9
            path_peak.append(float(peak))
            sl = slice(7 - i, 14 - i)
            assert np.max(np.abs(path[:, sl] - np.array(q)[sl])) == 0.0
            lo, hi = kin.limits[s]
            assert np.all(path[:, i : i + 7] >= lo - 1.0e-8) and np.all(
                path[:, i : i + 7] <= hi + 1.0e-8
            )
            return path[-1]

        for q, local in zip(ref["q"], ref["cases"][s]):
            local = np.array(local)
            fk_err.append(
                float(
                    np.max(np.abs(local - kk._forward(kin.chains[s], q[i : i + 7], np.eye(4))[0]))
                )
            )
            tf = waist @ local
            states = {
                "end_pose": {
                    "base_link": {
                        s
                        + "_arm": {
                            "position": tf[:3, 3].tolist(),
                            "orientation": R.from_matrix(tf[:3, :3]).as_quat().tolist(),
                        }
                    }
                }
            }
            pose = kin.pose(q, s, states)
            xyz = 1000 * (tf[:3, 3] + tf[:3, 2] * kk.TOOL_M)
            assert pose["source"] == "end_pose" and np.max(abs(xyz - pose["xyz_mm"])) < 0.001
            path = kin.move(q, s, [10, -10 * sign, -15], end_pose=states)
            q1 = check(q, path)
            ik_err.append(
                float(np.linalg.norm(xyz + [10, -10 * sign, -15] - kin.pose(q1, s)["xyz_mm"]))
            )
        q = ref["q"][0]
        check(q, kin.joint(q, s, 7, 1))
        check(q, kin.joint(q, s, 7, -1))
        check(q, kin.move(q, s, rpy_deg=[0, 0, 5 * sign]))
        p = kin.down(q, s)
        q = check(q, p)
        assert kin.pose(q, s)["tilt_deg"] < 0.1
        for delta in (
            (0, -50 * sign, -50),
            (0, 0, -90),
            (0, 0, -70),
            (20, -90 * sign, 0),
            (0, 0, 110),
            (0, -110 * sign, 0),
        ):
            p = kin.move(q, s, delta)
            q1 = check(q, p)
            err = np.linalg.norm(
                np.array(kin.pose(q, s)["xyz_mm"]) + delta - kin.pose(q1, s)["xyz_mm"]
            )
            ik_err.append(float(err))
            q = q1
        for bad in [
            lambda: kin.move(q, s, (151, 0, 0)),
            lambda: kin.move(q, s, rpy_deg=[0, 0, 31]),
            lambda: kin.move(q, s, [float("nan"), 0, 0]),
            lambda: kin.joint(q, s, 8, 1),
            lambda: kin.joint(q, s, 7, 26),
        ]:
            try:
                bad()
            except ValueError:
                pass
            else:
                raise AssertionError("Invalid command was accepted")
    assert max(fk_err) < 1e-6 and max(ik_err) < 0.02
    print(
        json.dumps(
            dict(
                native_fk_comparisons=len(fk_err),
                max_fk_matrix_difference=max(fk_err),
                checked_paths=len(path_peak),
                max_joint_step_rad=max(path_peak),
                checked_translations=len(ik_err),
                max_translation_error_mm=max(ik_err),
                operator_limit_rejections=10,
            )
        )
    )


if __name__ == "__main__":
    verify()
