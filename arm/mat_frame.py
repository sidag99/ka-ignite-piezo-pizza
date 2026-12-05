"""A7 + A11: plain geometry between the mat frame (C's millimetres) and the arm frame (the IK API's metres).

Mat frame (common/topics.md): origin = centre of ArUco marker 0, x towards marker 1, y towards marker 3,
z up, mm. `yaw_deg` = the tool's long axis from mat +x, counter-clockwise.
Arm frame (IK API world): origin on the base turning axis at table level, x forward, y left, z up, metres.
common/arm_base.json: x_mm, y_mm = the base axis on the mat; yaw_deg = arm +x from mat +x, counter-clockwise.
    mat = (x_mm, y_mm) + rotate(yaw_deg) . 1000 . (x_arm, y_arm);  z_mat = 1000 . z_arm

No IK, no Station: everything here is testable on any laptop.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

COMMON = Path(__file__).resolve().parent.parent / "common"
ARM_BASE_FILE = COMMON / "arm_base.json"
DROP_SPOT_FILE = COMMON / "drop_spot.json"

# The jaws open across the tool: the jaw-opening direction (the IK API's rpy yaw with the gripper pointing
# down, 0 = forward) is the tool's long axis + 90 deg. If the jaws come down along the tool instead of
# across it, set this to 0 (check with a solve-only run first).
JAW_ACROSS_DEG = 90.0


def load_arm_base(path: Path = ARM_BASE_FILE) -> dict | None:
    """{"x_mm", "y_mm", "yaw_deg"} or None while A7 isn't measured."""
    try:
        d = json.loads(path.read_text())
        return {k: float(d[k]) for k in ("x_mm", "y_mm", "yaw_deg")}
    except (OSError, ValueError, KeyError, TypeError):
        return None


def load_drop_spot(path: Path = DROP_SPOT_FILE) -> dict | None:
    """{"x_mm", "y_mm"} on the mat or None while it isn't measured (same file the orchestrator reads)."""
    try:
        d = json.loads(path.read_text())
        return {"x_mm": float(d["x_mm"]), "y_mm": float(d["y_mm"])}
    except (OSError, ValueError, KeyError, TypeError):
        return None


def mat_to_arm(x_mm: float, y_mm: float, z_mm: float, base: dict) -> tuple[float, float, float]:
    """Mat millimetres -> arm metres."""
    dx, dy = x_mm - base["x_mm"], y_mm - base["y_mm"]
    a = math.radians(base["yaw_deg"])
    c, s = math.cos(a), math.sin(a)
    return ((c * dx + s * dy) / 1000.0, (-s * dx + c * dy) / 1000.0, z_mm / 1000.0)


def arm_to_mat(x_m: float, y_m: float, z_m: float, base: dict) -> tuple[float, float, float]:
    """Arm metres -> mat millimetres (the contract's formula)."""
    a = math.radians(base["yaw_deg"])
    c, s = math.cos(a), math.sin(a)
    return (base["x_mm"] + 1000.0 * (c * x_m - s * y_m), base["y_mm"] + 1000.0 * (s * x_m + c * y_m), 1000.0 * z_m)


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def jaw_yaws(tool_yaw_deg: float, base: dict) -> list[float]:
    """Jaw-opening directions (rad, arm frame) that straddle a tool lying at tool_yaw_deg on the mat.
    The jaws are symmetric, so a turn of 180 deg grips the same way: both are returned, the one nearer
    0 (no wrist twist) first, so the IK can use the other if the first is past a joint limit."""
    a = wrap_pi(math.radians(tool_yaw_deg - base["yaw_deg"] + JAW_ACROSS_DEG))
    b = wrap_pi(a + math.pi)
    return sorted((a, b), key=abs)


def fit_base(pairs: list[tuple[tuple[float, float], tuple[float, float]]]) -> tuple[dict, list[float]]:
    """A7: the arm base on the mat from >= 2 points known in both frames.
    pairs = [((x_mm, y_mm) on the mat, (x_m, y_m) in the arm frame), ...].
    Least-squares rotation + shift (no scale). Returns (base dict, residual in mm for each point)."""
    if len(pairs) < 2:
        raise ValueError("need at least 2 points")
    arm = [(1000.0 * x, 1000.0 * y) for _, (x, y) in pairs]
    mat = [m for m, _ in pairs]
    n = len(pairs)
    ax, ay = sum(p[0] for p in arm) / n, sum(p[1] for p in arm) / n
    mx, my = sum(p[0] for p in mat) / n, sum(p[1] for p in mat) / n
    sxx = sum((a[0] - ax) * (m[0] - mx) + (a[1] - ay) * (m[1] - my) for a, m in zip(arm, mat))
    sxy = sum((a[0] - ax) * (m[1] - my) - (a[1] - ay) * (m[0] - mx) for a, m in zip(arm, mat))
    yaw = math.atan2(sxy, sxx)
    c, s = math.cos(yaw), math.sin(yaw)
    base = {"x_mm": mx - (c * ax - s * ay), "y_mm": my - (s * ax + c * ay), "yaw_deg": math.degrees(yaw)}
    residuals = []
    for (m, (x, y)) in pairs:
        px, py, _ = arm_to_mat(x, y, 0.0, base)
        residuals.append(math.hypot(px - m[0], py - m[1]))
    return base, residuals
