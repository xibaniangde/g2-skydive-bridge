"""Project a manually selected native head RGB pixel onto a specified base_link plane.

No image contents, simulator objects, scores or depth samples are accessed.
The caller supplies the plane height, in millimetres above the base_link origin.
"""

from __future__ import annotations

import math
import numpy as np


def _array(x, shape):
    a = np.array(x, dtype=np.float64, copy=True)
    if a.shape != shape or not np.isfinite(a).all():
        raise ValueError("invalid calibration or joint vector")
    return a


def _camera(image, width, height):
    c = image["calibration"]
    if not isinstance(c, dict) or c.get("available") is not True:
        raise ValueError("native head calibration unavailable")
    if c.get("model") not in ("opencv_pinhole", "pinhole"):
        raise ValueError("unsupported lens model")
    if c.get("frame") != "base_link" or c.get("units") != "m":
        raise ValueError("expected optical to base_link in metres")
    if c.get("optical_axes") != "+x right, +y down, +z forward":
        raise ValueError("unknown optical axis convention")
    if c.get("pose_checked_against_render") is not True:
        raise ValueError("camera pose not verified against render")
    if not image.get("snapshot_id") or c.get("snapshot_id") != image["snapshot_id"]:
        raise ValueError("RGB and calibration snapshots differ")
    if (c["width"], c["height"]) != (width, height):
        raise ValueError("RGB and calibration sizes differ")
    pose = _array(c["optical_to_frame"], (4, 4))
    rot = pose[:3, :3]
    if not (
        np.allclose(pose[3], [0, 0, 0, 1], atol=1e-6, rtol=0)
        and np.allclose(rot.T @ rot, np.eye(3), atol=1e-5, rtol=0)
        and abs(np.linalg.det(rot) - 1) < 1e-5
    ):
        raise ValueError("invalid rigid camera pose")
    fx, fy, cx, cy = _array([c[k] for k in ("fx", "fy", "cx", "cy")], (4,))
    if min(fx, fy) <= 0:
        raise ValueError("nonpositive focal length")
    K = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]])
    distortion = _array(c["distortion"], (8,))
    if c["model"] == "pinhole" and distortion.any():
        raise ValueError("inconsistent pinhole calibration")
    return K, distortion, rot.copy(), pose[:3, 3] * 1000.0


class HeadAim:
    """Cache only the current episode's fixed head camera calibration."""

    def __init__(self):
        self.reset()

    def reset(self):
        self._cached = None

    def update(self, params):
        """Call with the original CoRobot params before showing each new screen."""
        old, self._cached = self._cached, None
        info = dict(available=False, reason="", width=0, height=0)
        try:
            image = params["images"]["head"]
            width, height = int(image["width"]), int(image["height"])
            if width < 1 or height < 1:
                raise ValueError("invalid head RGB size")
            info.update(width=width, height=height)
            states = params["states"]
            pose = np.r_[
                _array(states["head_joint_states"], (3,)),
                _array(states["waist_joint_states"], (5,)),
            ]
            key = (params.get("v4_episode_token"), params.get("episode_idx"), width, height)
            if "calibration" in image:
                self._cached = (key, pose, _camera(image, width, height))
                info["source"] = "current"
            elif old and key[0] and key == old[0]:
                # Compare to the calibrated pose, never the previous frame.
                if np.abs(pose - old[1]).sum() > 0.003:
                    raise ValueError("head or waist moved; refresh calibration")
                self._cached = old
                info["source"] = "fixed_head"
            else:
                raise ValueError("no current head calibration")
            info["available"] = True
        except (ValueError, TypeError, OverflowError, KeyError, IndexError, AttributeError) as exc:
            info["reason"] = str(exc)
        return info

    def project(self, u, v, z_mm):
        """Return [x, y, z] in base_link mm. Reject unreliable intersections."""
        current = self._cached
        if current is None:
            raise ValueError("head projection unavailable")
        (_, _, w, h), _, (K, dist, rot, center) = current
        try:
            u, v, z = float(u), float(v), float(z_mm)
        except (ValueError, TypeError, OverflowError) as exc:
            raise ValueError("provide source pixel u, v and base_link plane z_mm") from exc
        if not (0 <= u < w and 0 <= v < h and math.isfinite(z)):
            raise ValueError("invalid source pixel or plane")
        if dist.any():
            try:
                import cv2
            except ImportError as exc:
                raise ValueError("OpenCV required for a distorted camera") from exc
            pixel = np.array([[[u, v]]], dtype=np.float64)
            try:
                xy = cv2.undistortPointsIter(
                    pixel,
                    K,
                    dist,
                    None,
                    None,
                    (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 35, 1e-8),
                ).reshape(2)
                ray = np.r_[xy, 1.0]
                check = cv2.projectPoints(ray, np.zeros(3), np.zeros(3), K, dist)[0]
            except (cv2.error, AttributeError) as exc:
                raise ValueError("lens inversion failed") from exc
            if not np.isfinite(check).all() or np.linalg.norm(check - pixel) > 0.05:
                raise ValueError("inaccurate lens inversion")
        else:
            ray = np.linalg.solve(K, [u, v, 1.0])
        direction = rot @ ray
        if not np.isfinite(direction).all() or abs(direction[2]) < 0.04 * np.linalg.norm(direction):
            raise ValueError("ray is nearly parallel to the plane")
        t = (z - center[2]) / direction[2]
        if not 0 < t * np.linalg.norm(direction) <= 3000:
            raise ValueError("intersection lies behind camera or beyond tabletop range")
        return (center + t * direction).tolist()
