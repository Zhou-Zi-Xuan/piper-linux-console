"""Pure-NumPy 6-DoF Forward & Inverse Kinematics for the AgileX PiPER series.

Kinematic chains match the official manufacturer URDFs for:
  piper, piper_h, piper_l, piper_x.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable, Mapping

import numpy as np

from piper_models import ARM_JOINTS, DEFAULT_ARM_TYPE, limits_for_arm, normalize_arm_type

# (origin_xyz_m, origin_rpy_rad) for joint1..joint6, all revolute about local +Z.
URDF_JOINTS_BY_MODEL = {
    'piper': (
        ((0.0, 0.0, 0.123), (0.0, 0.0, 0.0)),
        ((0.0, 0.0, 0.0), (1.5707963, -0.1357866, -3.1415926)),
        ((0.28503, 0.0, 0.0), (0.0, 0.0, -1.7938494)),
        ((-0.02198, -0.25075, 0.0), (1.5707963, 0.0, 0.0)),
        ((0.0, 0.0, 0.0), (-1.5707963, 0.0, 0.0)),
        ((8.8259e-05, -0.091, 0.0), (1.5707963, 0.0, 0.0)),
    ),
    'piper_h': (
        ((0.0, 0.0, 0.123), (0.0, 0.0, 0.0)),
        ((0.0, 0.0, 0.0), (1.5707963, -0.1357866, -3.1415926)),
        ((0.28503, 0.0, 0.0), (0.0, 0.0, -1.7938494)),
        ((-0.02198, -0.25575, 0.0), (1.5707963, 0.0, 0.0)),
        ((0.0, 0.0, 0.0), (-1.5707963, 0.0, 0.0)),
        ((0.0, -0.0963, 0.0), (1.5707963, 0.0, 0.0)),
    ),
    'piper_l': (
        ((0.0, 0.0, 0.123), (0.0, 0.0, 0.0)),
        ((0.0, 0.0, 0.0), (1.5707963, -0.1357866, -3.1415926)),
        ((0.33823, 0.0, 0.0), (0.0, 0.0, -1.7938494)),
        ((-0.02301, -0.32075, 0.0), (1.5707963, 0.0, 0.0)),
        ((0.0, 0.0, 0.0), (-1.5707963, 0.0, 0.0)),
        ((0.0, -0.091, 0.0), (1.5707963, 0.0, 0.0)),
    ),
    'piper_x': (
        ((0.0, 0.0, 0.123), (0.0, 0.0, 3.1415926)),
        ((0.0, 0.0, 0.0), (-1.5707963, -3.005806, -3.1415926)),
        ((0.28503, 0.0, 0.0), (0.0, 0.0, 2.8380798)),
        ((0.27364, 0.0, 0.0), (0.0, 0.0, 0.0806342)),
        ((0.07466, 0.0, 0.0), (-1.5707963, 1.5707963, 0.0)),
        ((0.0, -0.035, 0.0), (1.5707963, 0.0, 0.0)),
    ),
}


@dataclass(frozen=True)
class IKResult:
    ok: bool
    joints_deg: dict[str, float]
    pos_err_mm: float
    rot_err_deg: float
    max_delta_deg: float
    message: str


def rpy_to_matrix(rx: float, ry: float, rz: float) -> np.ndarray:
    """Extrinsic XYZ (= intrinsic ZYX) Euler angles in radians to 3x3 rotation matrix."""
    cr, sr = math.cos(rx), math.sin(rx)
    cp, sp = math.cos(ry), math.sin(ry)
    cy, sy = math.cos(rz), math.sin(rz)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def matrix_to_rpy(R: np.ndarray) -> tuple[float, float, float]:
    """3x3 rotation matrix to extrinsic XYZ Euler angles (rx, ry, rz) in radians."""
    rx = math.atan2(float(R[2, 1]), float(R[2, 2]))
    ry = math.asin(max(-1.0, min(1.0, float(-R[2, 0]))))
    rz = math.atan2(float(R[1, 0]), float(R[0, 0]))
    return rx, ry, rz


def _origin_tf(xyz: tuple[float, float, float], rpy: tuple[float, float, float]) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = rpy_to_matrix(*rpy)
    T[:3, 3] = xyz
    return T


_ORIGIN_TFS_BY_MODEL = {
    model: tuple(_origin_tf(xyz, rpy) for xyz, rpy in joints)
    for model, joints in URDF_JOINTS_BY_MODEL.items()
}


def _origin_tfs(arm_type: str = DEFAULT_ARM_TYPE):
    key = normalize_arm_type(arm_type or DEFAULT_ARM_TYPE)
    return _ORIGIN_TFS_BY_MODEL[key]


def _rotz(q_rad: float) -> np.ndarray:
    c, s = math.cos(q_rad), math.sin(q_rad)
    return np.array(
        [
            [c, -s, 0.0, 0.0],
            [s, c, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )


def forward_kinematics_matrix(joints_rad: Iterable[float], arm_type: str = DEFAULT_ARM_TYPE) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    for T_orig, q in zip(_origin_tfs(arm_type), joints_rad):
        T = T @ T_orig @ _rotz(float(q))
    return T


def forward_kinematics(
    joints_deg: Mapping[str, float] | Iterable[float],
    arm_type: str = DEFAULT_ARM_TYPE,
) -> tuple[float, float, float, float, float, float]:
    """Return (x_m, y_m, z_m, rx_deg, ry_deg, rz_deg) for 6 arm joint angles in degrees."""
    if isinstance(joints_deg, Mapping):
        q_rad = [math.radians(float(joints_deg[j])) for j in ARM_JOINTS]
    else:
        q_rad = [math.radians(float(v)) for v in joints_deg]
    T = forward_kinematics_matrix(q_rad, arm_type=arm_type)
    rx, ry, rz = matrix_to_rpy(T[:3, :3])
    return (
        float(T[0, 3]),
        float(T[1, 3]),
        float(T[2, 3]),
        math.degrees(rx),
        math.degrees(ry),
        math.degrees(rz),
    )


def _rotation_error_vec(R_cur: np.ndarray, R_des: np.ndarray) -> np.ndarray:
    R_err = R_des @ R_cur.T
    trace = max(-1.0, min(1.0, 0.5 * (float(np.trace(R_err)) - 1.0)))
    angle = math.acos(trace)
    if angle < 1e-7:
        return 0.5 * np.array(
            [R_err[2, 1] - R_err[1, 2], R_err[0, 2] - R_err[2, 0], R_err[1, 0] - R_err[0, 1]],
            dtype=np.float64,
        )
    if angle > math.pi - 1e-4:
        S = 0.5 * (R_err + np.eye(3))
        idx = int(np.argmax(np.diag(S)))
        axis = S[:, idx]
        norm = float(np.linalg.norm(axis))
        axis = axis / norm if norm > 1e-8 else np.array([1.0, 0.0, 0.0])
        return axis * angle
    s = 2.0 * math.sin(angle)
    return (angle / s) * np.array(
        [R_err[2, 1] - R_err[1, 2], R_err[0, 2] - R_err[2, 0], R_err[1, 0] - R_err[0, 1]],
        dtype=np.float64,
    )


def _fk_and_jacobian(q_rad: np.ndarray, origin_tfs) -> tuple[np.ndarray, np.ndarray]:
    T = np.eye(4, dtype=np.float64)
    origins = []
    axes = []
    for T_orig, q in zip(origin_tfs, q_rad):
        T = T @ T_orig
        origins.append(T[:3, 3].copy())
        axes.append(T[:3, 2].copy())
        T = T @ _rotz(float(q))
    p_ee = T[:3, 3]
    J = np.zeros((6, 6), dtype=np.float64)
    for i in range(6):
        z_i = axes[i]
        J[:3, i] = np.cross(z_i, p_ee - origins[i])
        J[3:, i] = z_i
    return T, J


def _solve_from_seed(
    p_des: np.ndarray,
    R_des: np.ndarray,
    q_init: np.ndarray,
    lo_rad: np.ndarray,
    hi_rad: np.ndarray,
    origin_tfs,
    max_iters: int = 120,
) -> tuple[np.ndarray, float, float]:
    q = np.clip(q_init.astype(np.float64).copy(), lo_rad, hi_rad)
    W = np.diag([1.0, 1.0, 1.0, 0.35, 0.35, 0.35])
    best_q = q.copy()
    best_cost = float('inf')
    best_pos_err = float('inf')
    best_rot_err = float('inf')
    lam = 1e-3

    for _ in range(max_iters):
        T, J = _fk_and_jacobian(q, origin_tfs)
        e_p = p_des - T[:3, 3]
        e_r = _rotation_error_vec(T[:3, :3], R_des)
        pos_err = float(np.linalg.norm(e_p))
        rot_err = float(np.linalg.norm(e_r))
        err = np.concatenate([e_p, e_r])
        w_err = W @ err
        cost = float(np.dot(w_err, w_err))

        if cost < best_cost:
            best_cost = cost
            best_q = q.copy()
            best_pos_err = pos_err
            best_rot_err = rot_err

        if pos_err < 1e-4 and rot_err < math.radians(0.05):
            break

        Jw = W @ J
        A = Jw.T @ Jw + (lam * lam) * np.eye(6)
        b = Jw.T @ w_err
        try:
            dq = np.linalg.solve(A, b)
        except np.linalg.LinAlgError:
            lam = min(1.0, lam * 10.0)
            continue

        step_norm = float(np.linalg.norm(dq))
        if step_norm > 0.35:
            dq *= 0.35 / step_norm

        q_next = np.clip(q + dq, lo_rad, hi_rad)
        T_next = np.eye(4, dtype=np.float64)
        for T_orig, qi in zip(origin_tfs, q_next):
            T_next = T_next @ T_orig @ _rotz(float(qi))
        e_next = np.concatenate([p_des - T_next[:3, 3], _rotation_error_vec(T_next[:3, :3], R_des)])
        w_next = W @ e_next
        cost_next = float(np.dot(w_next, w_next))

        if cost_next < cost:
            q = q_next
            lam = max(1e-5, lam * 0.5)
        else:
            lam = min(1.0, lam * 5.0)
            if lam >= 1.0 and float(np.linalg.norm(q_next - q)) < 1e-6:
                break

    return best_q, best_pos_err * 1000.0, math.degrees(best_rot_err)


def solve_ik(
    target_xyz_m: tuple[float, float, float],
    target_rpy_deg: tuple[float, float, float],
    seed_deg: Mapping[str, float] | Iterable[float] | None = None,
    *,
    arm_type: str = DEFAULT_ARM_TYPE,
    pos_tol_mm: float = 1.0,
    rot_tol_deg: float = 1.0,
) -> IKResult:
    """Solve 6-DoF IK for a PiPER series flange pose, preferring the closest branch to seed_deg."""
    if not all(math.isfinite(float(v)) for v in (*target_xyz_m, *target_rpy_deg)):
        return IKResult(False, {}, float('inf'), float('inf'), float('inf'), '目标位姿包含无效数值')

    model = normalize_arm_type(arm_type or DEFAULT_ARM_TYPE)
    origin_tfs = _ORIGIN_TFS_BY_MODEL[model]
    limits = limits_for_arm(model)
    lo_rad = np.array([math.radians(limits[j][0]) for j in ARM_JOINTS], dtype=np.float64)
    hi_rad = np.array([math.radians(limits[j][1]) for j in ARM_JOINTS], dtype=np.float64)

    if seed_deg is None:
        seed_rad = np.array([math.radians(v) for v in (0.0, 45.0, -45.0, 0.0, 0.0, 0.0)], dtype=np.float64)
    elif isinstance(seed_deg, Mapping):
        seed_rad = np.array([math.radians(float(seed_deg[j])) for j in ARM_JOINTS], dtype=np.float64)
    else:
        seed_rad = np.array([math.radians(float(v)) for v in seed_deg], dtype=np.float64)
    seed_rad = np.clip(seed_rad, lo_rad, hi_rad)

    p_des = np.array(target_xyz_m, dtype=np.float64)
    R_des = rpy_to_matrix(*(math.radians(float(a)) for a in target_rpy_deg))

    yaw_hint = math.atan2(p_des[1], p_des[0]) if math.hypot(p_des[0], p_des[1]) > 1e-3 else 0.0
    seeds = [
        seed_rad,
        np.array([yaw_hint, math.radians(60.0), math.radians(-60.0), 0.0, math.radians(-45.0), 0.0]),
        np.array([yaw_hint, math.radians(100.0), math.radians(-50.0), 0.0, math.radians(-60.0), 0.0]),
        np.array([yaw_hint, math.radians(30.0), math.radians(-90.0), math.radians(45.0), math.radians(-30.0), 0.0]),
        np.array([yaw_hint, math.radians(120.0), math.radians(-30.0), math.radians(-60.0), math.radians(-70.0), 0.0]),
    ]

    best = None
    for idx, s_rad in enumerate(seeds):
        q_sol, pos_err_mm, rot_err_deg = _solve_from_seed(p_des, R_des, s_rad, lo_rad, hi_rad, origin_tfs)
        delta_deg = float(np.max(np.abs(np.degrees(q_sol - seed_rad))))
        converged = pos_err_mm <= pos_tol_mm and rot_err_deg <= rot_tol_deg
        cand = (converged, delta_deg, pos_err_mm + rot_err_deg, q_sol, pos_err_mm, rot_err_deg)
        if best is None or (cand[0] and not best[0]) or (cand[0] == best[0] and (cand[1] if cand[0] else cand[2]) < (best[1] if best[0] else best[2])):
            best = cand
        if idx == 0 and converged:
            break

    converged, max_delta_deg, _score, q_sol, pos_err_mm, rot_err_deg = best
    joints_deg = {j: round(math.degrees(float(q_sol[i])), 3) for i, j in enumerate(ARM_JOINTS)}
    if converged:
        msg = f'IK 解算成功（位置误差 {pos_err_mm:.2f} mm，姿态误差 {rot_err_deg:.2f}°，最大单轴变化 {max_delta_deg:.1f}°）'
    else:
        msg = f'未找到满足限位的精确解（最佳残差 {pos_err_mm:.1f} mm / {rot_err_deg:.1f}°，请检查目标是否在工作空间内）'
    return IKResult(
        ok=converged,
        joints_deg=joints_deg,
        pos_err_mm=pos_err_mm,
        rot_err_deg=rot_err_deg,
        max_delta_deg=max_delta_deg,
        message=msg,
    )
