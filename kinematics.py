"""G2 omnipicker incremental controls for GenieSim. No scene state or policy.

All desktop translations use base_link axes, in mm. XYZ rotations are extrinsic
degrees about the gripper center. Input and output joints are in radians (L7,R7).
No collision checker is included. Use only for simulation.
"""

from pathlib import Path
from xml.etree import ElementTree as ET
import warnings

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot


from settings import URDF

# G2_DEFAULT_STATES in benchmark/config/robot_init_states.py.
REST_WAIST = [-0.83423, 1.2172, 0.10025, 0.0, 0.0]
# robot_fix.usda adds 5.37 mm via localPos1 on idx51_ee_l_joint and
# idx91_ee_r_joint. The URDF's fixed gripper center is 143.08 mm from its base.
TOOL_M = 0.14308 + 0.00537
MAX_RAD_PER_STEP = 0.055


def _vec(v, n):
    v = np.asarray(v, dtype=np.float64)
    if v.shape != (n,) or not np.isfinite(v).all():
        raise ValueError(f"Expected {n} finite values")
    return v


def _tf(t, r):
    m = np.eye(4)
    m[:3, 3], m[:3, :3] = t, r
    return m


def _chain(root, start, end):
    by_child = {node.find("child").get("link"): node for node in root.findall("joint")}
    chain = []
    while end != start:
        j = by_child[end]
        end = j.find("parent").get("link")
        origin = j.find("origin")
        xyz = np.fromstring(origin.get("xyz"), sep=" ")
        rot = Rot.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" ")).as_matrix()
        axis, bounds = None, None
        if j.get("type") != "fixed":
            axis = np.fromstring(j.find("axis").get("xyz"), sep=" ")
            bounds = [float(j.find("limit").get(k)) for k in ("lower", "upper")]
        chain.append((_tf(xyz, rot), axis, bounds))
    return tuple(reversed(chain))


def _forward(chain, q, mount, tool=False):
    m = mount
    axes, origins = [], []
    for fixed, axis, _ in chain:
        m = m @ fixed
        if axis is not None:
            axes.append(m[:3, :3] @ axis)
            origins.append(m[:3, 3])
            m[:3, :3] = m[:3, :3] @ Rot.from_rotvec(axis * q[len(axes) - 1]).as_matrix()
    if tool:
        m[:3, 3] += TOOL_M * m[:3, 2]
    return m, axes, origins


def _mount(waist_chain, chain, q, side, data):
    data = data or {}
    end = data.get("end_pose", data) or {}
    if "base_link" in end:
        p = end["base_link"][f"{side}_arm"]
        measured = _tf(_vec(p["position"], 3), Rot.from_quat(_vec(p["orientation"], 4)).as_matrix())
        local = _forward(chain, q, np.eye(4))[0]
        return measured @ np.linalg.inv(local), "end_pose"
    waist = data.get("waist_joint_states")
    fallback = waist is None or len(waist) == 0
    waist = _vec(REST_WAIST if fallback else waist, 5)
    return _forward(waist_chain, waist, np.eye(4))[0], ("rest_waist" if fallback else "waist")


def _smooth(n):
    t = np.arange(1, n + 1, dtype=float) / n
    return t * t * (3 - 2 * t)


def _solve(chain, mount, limits, seed, target):
    # Evaluate a local Jacobian at the gripper center. The small seed penalty
    # chooses nearby joint solutions for the redundant seventh DOF.
    def residual(x):
        cur, _, _ = _forward(chain, x, mount, True)
        err = Rot.from_matrix(cur[:3, :3] @ target[:3, :3].T).as_rotvec()
        return np.concatenate((5 * (cur[:3, 3] - target[:3, 3]), err, 0.002 * (x - seed)))

    def jac(x):
        cur, axes, origins = _forward(chain, x, mount, True)
        jpos = np.cross(axes, cur[:3, 3] - np.asarray(origins)).T
        return np.vstack((5 * jpos, np.array(axes).T, 0.002 * np.eye(7)))

    sol = least_squares(
        residual,
        np.clip(seed, *limits),
        bounds=limits,
        jac=jac,
        max_nfev=32,
        ftol=1e-9,
        xtol=1e-9,
        gtol=2e-7,
    )
    dist_mm = np.linalg.norm(sol.fun[:3]) * 200
    angle_deg = np.rad2deg(np.linalg.norm(sol.fun[3:6]))
    if dist_mm > 1 or angle_deg > 0.4 or np.max(np.abs(sol.x - seed)) > 0.38:
        raise ValueError(
            f"IK out of local reach ({dist_mm:.1f} mm, {angle_deg:.1f} deg). "
            "Try a smaller increment or adjust wrist posture."
        )
    return sol.x


class G2Kinematics:
    def __init__(self, urdf=URDF):
        robot = ET.parse(urdf).getroot()
        self.waist = _chain(robot, "base_link", "arm_base_link")
        self.chains = {
            s: _chain(robot, "arm_base_link", f"arm_{s[0]}_end_link") for s in ("left", "right")
        }
        self.limits = {
            s: np.array([b for _, _, b in c if b is not None]).T for s, c in self.chains.items()
        }
        if any(v.shape != (2, 7) for v in self.limits.values()):
            raise ValueError("Expected G2_omnipicker URDF")

    def _current(self, q14, side, end_pose):
        if side not in self.chains:
            raise ValueError("Side must be left or right")
        q = _vec(q14, 14)
        sl = slice(0, 7) if side == "left" else slice(7, 14)
        chain = self.chains[side]
        mount, source = _mount(self.waist, chain, q[sl], side, end_pose)
        cur = _forward(chain, q[sl], mount, True)[0]
        return q, sl, mount, source, cur

    def pose(self, q14, side, end_pose=None):
        _, _, _, source, cur = self._current(q14, side, end_pose)
        xyz, z = cur[:3, 3], cur[:3, 2]
        with warnings.catch_warnings():
            warnings.filterwarnings("ignore", message="Gimbal lock detected.*")
            angles = Rot.from_matrix(cur[:3, :3]).as_euler("xyz", degrees=True)
        return dict(
            frame="base_link",
            source=source,
            xyz_mm=(xyz * 1000).round(3).tolist(),
            xyz_end_mm=((xyz - TOOL_M * z) * 1000).round(3).tolist(),
            rpy_deg=angles.round(3).tolist(),
            axis_z=z.round(5).tolist(),
            axis_x=cur[:3, 0].round(5).tolist(),
            tip_offset_mm=round(TOOL_M * 1000, 3),
            tilt_deg=round(float(np.degrees(np.arccos(np.clip(-z[2], -1, 1)))), 3),
        )

    def _path(self, side, ctx, delta, goal):
        q, sl, mount, _, start = ctx
        initial_rot = start[:3, :3]
        rv = Rot.from_matrix(goal @ initial_rot.T).as_rotvec()
        n = max(3, int(np.ceil(max(np.linalg.norm(delta) / 0.009, np.linalg.norm(rv) / 0.047))))
        last = q[sl]
        path = []
        for t in _smooth(n):
            target = _tf(
                start[:3, 3] + t * delta, Rot.from_rotvec(t * rv).as_matrix() @ initial_rot
            )
            new = _solve(self.chains[side], mount, self.limits[side], last, target)
            count = max(1, int(np.ceil(np.max(np.abs(new - last)) / MAX_RAD_PER_STEP)))
            for j in range(1, count + 1):
                row = q.copy()
                row[sl] = last + (new - last) * (j / count)
                path.append(row)
            last = new
        return np.stack(path)

    def move(self, q14, side, xyz_mm=(0, 0, 0), rpy_deg=(0, 0, 0), end_pose=None):
        ctx = self._current(q14, side, end_pose)
        delta = _vec(xyz_mm, 3) / 1000
        dr = Rot.from_euler("xyz", _vec(rpy_deg, 3), degrees=True)
        if (
            np.linalg.norm(delta) > 0.1500001
            or np.linalg.norm(rpy_deg) > 30.00001
            or dr.magnitude() > np.pi / 6 + 1e-8
        ):
            raise ValueError("Use increments of at most 150 mm and 30 degrees")
        return self._path(side, ctx, delta, dr.as_matrix() @ ctx[-1][:3, :3])

    def down(self, q14, side, yaw_deg=None, end_pose=None):
        ctx = self._current(q14, side, end_pose)
        r = ctx[-1][:3, :3]
        yaw = np.arctan2(r[1, 0] + r[0, 1], r[0, 0] - r[1, 1])
        if yaw_deg is not None:
            yaw = np.deg2rad(_vec([yaw_deg], 1)[0])
        # Rotating by 180 degrees gives the same parallel-jaw grasp direction.
        goals = [
            Rot.from_euler("z", yaw + d).as_matrix() @ np.diag([1.0, -1.0, -1.0])
            for d in (0.0, np.pi)
        ]
        goal = min(goals, key=lambda g: Rot.from_matrix(g @ r.T).magnitude())
        return self._path(side, ctx, np.zeros(3), goal)

    def joint(self, q14, side, index, degrees):
        q, sl, _, _, _ = self._current(q14, side, None)
        if (
            isinstance(index, bool)
            or not isinstance(index, (int, np.integer))
            or not 1 <= index <= 7
        ):
            raise ValueError("Use joint numbers 1 through 7")
        if abs(_vec([degrees], 1)[0]) > 25:
            raise ValueError("Joint increment exceeds 25 degrees")
        delta = np.deg2rad(float(degrees))
        i = sl.start + index - 1
        lo, hi = self.limits[side][:, index - 1]
        if not lo <= q[i] + delta <= hi:
            raise ValueError("Requested position exceeds joint limits")
        n = max(3, int(np.ceil(1.5 * abs(delta) / MAX_RAD_PER_STEP)))
        path = np.tile(q, (n, 1))
        path[:, i] += delta * _smooth(n)
        return path
