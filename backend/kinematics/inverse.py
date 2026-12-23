"""
Inverse Kinematics (IK) for LAKRobo6 6-DOF Robot Arm.
Uses unrounded float64 forward_kinematics_raw() for accurate numerical Jacobian
and respects active joint limits, DH offsets (jx, jy, jz, rot_axis), and sim_home_offsets.
"""
import numpy as np
from . import dh_lakrobo6
from .forward import (
    forward_kinematics_raw,
    get_joint_offsets_from_table,
    rpy_deg_to_rotation_matrix,
)


def check_joint_limits(joint_angles_deg: list[float]) -> tuple[bool, list[str]]:
    return dh_lakrobo6.validate_joint_limits(joint_angles_deg, tol_deg=0.01)


def _compute_numeric_jacobian(
    q_deg: np.ndarray,
    cur_pos: np.ndarray,
    cur_rot: np.ndarray,
    tcp_offset: list[float] | None,
    dh_table: list[dict] | None,
    sim_home_offsets: list[float] | None,
    delta_deg: float = 0.01,
) -> np.ndarray:
    J = np.zeros((6, 6), dtype=np.float64)
    delta_rad = np.radians(delta_deg)
    for i in range(6):
        q_p = q_deg.copy()
        q_p[i] += delta_deg
        pos_p, rot_p, _ = forward_kinematics_raw(q_p.tolist(), tcp_offset, dh_table, sim_home_offsets)
        d_pos = (pos_p - cur_pos) / delta_rad
        R_p_err = rot_p @ cur_rot.T
        d_rot = 0.5 * np.array([
            R_p_err[2, 1] - R_p_err[1, 2],
            R_p_err[0, 2] - R_p_err[2, 0],
            R_p_err[1, 0] - R_p_err[0, 1],
        ], dtype=np.float64) / delta_rad
        J[:, i] = np.hstack([d_pos, d_rot * 100.0])
    return J


def detect_singularities(
    joint_angles_deg: list[float],
    wrist_center: np.ndarray,
    jacobian: np.ndarray | None = None
) -> dict:
    is_wrist = False
    is_shoulder = False
    is_elbow = False

    if jacobian is not None and jacobian.shape == (6, 6):
        try:
            s_vals = np.linalg.svd(jacobian, compute_uv=False)
            if s_vals[0] > 1e-6 and (s_vals[-1] / s_vals[0]) < 0.015:
                is_wrist = True
        except Exception:
            pass

    if not is_wrist:
        j5 = dh_lakrobo6.effective_joint_angle_deg(4, joint_angles_deg[4])
        is_wrist = abs((j5 + 180.0) % 360.0 - 180.0) < 3.0

    r_xy = float(np.hypot(wrist_center[0], wrist_center[1]))
    is_shoulder = r_xy < 15.0

    j3 = dh_lakrobo6.effective_joint_angle_deg(2, joint_angles_deg[2])
    j3_wrapped = abs((j3 + 180.0) % 360.0 - 180.0)
    is_elbow = j3_wrapped < 2.0 or abs(j3_wrapped - 180.0) < 2.0

    return {
        "wrist_singularity": bool(is_wrist),
        "shoulder_singularity": bool(is_shoulder),
        "elbow_singularity": bool(is_elbow),
        "has_singularity": bool(is_wrist or is_shoulder or is_elbow),
    }


def solve_numerical_ik(
    target_pos: np.ndarray,
    target_rot: np.ndarray,
    current_q_deg: list[float],
    tcp_offset: list[float] | None = None,
    max_iters: int = 80,
    tol_pos: float = 0.25,
    tol_rot: float = 0.015,
    dh_table: list[dict] | None = None,
    sim_home_offsets: list[float] | None = None,
    respect_limits: bool = True,
) -> tuple[bool, list[float]]:
    q_deg = np.array(
        dh_lakrobo6.clamp_joints_to_limits(current_q_deg) if respect_limits else current_q_deg[:6],
        dtype=np.float64,
    )
    limits = dh_lakrobo6.JOINT_LIMITS_DEG
    damping = 0.5  # scaled consistently with rot_weight = 100.0
    max_step_deg = 12.0
    prev_err_mag = float("inf")
    stall_count = 0

    for _ in range(max_iters):
        cur_pos, cur_rot, _ = forward_kinematics_raw(q_deg.tolist(), tcp_offset, dh_table, sim_home_offsets)

        e_pos = target_pos - cur_pos
        R_err = target_rot @ cur_rot.T
        e_rot = 0.5 * np.array([
            R_err[2, 1] - R_err[1, 2],
            R_err[0, 2] - R_err[2, 0],
            R_err[1, 0] - R_err[0, 1],
        ], dtype=np.float64)

        pos_err_norm = float(np.linalg.norm(e_pos))
        rot_err_norm = float(np.linalg.norm(e_rot))
        if pos_err_norm < tol_pos and rot_err_norm < tol_rot:
            return True, [float(a) for a in q_deg]

        error = np.hstack([e_pos, e_rot * 100.0])
        err_mag = float(np.linalg.norm(error))
        if abs(prev_err_mag - err_mag) < 1e-3:
            stall_count += 1
            if stall_count >= 3:
                break
        else:
            stall_count = 0
        prev_err_mag = err_mag

        J = _compute_numeric_jacobian(q_deg, cur_pos, cur_rot, tcp_offset, dh_table, sim_home_offsets)

        # Adaptive Levenberg-Marquardt damped least squares
        lam = max(damping, min(10.0, 0.02 * err_mag + damping))
        A = J @ J.T + (lam ** 2) * np.eye(6, dtype=np.float64)
        try:
            delta_q_rad = J.T @ np.linalg.solve(A, error)
        except np.linalg.LinAlgError:
            delta_q_rad = J.T @ np.linalg.pinv(A) @ error

        delta_q_deg = np.degrees(delta_q_rad)
        step_norm = float(np.linalg.norm(delta_q_deg))
        if step_norm > max_step_deg:
            delta_q_deg = (delta_q_deg / step_norm) * max_step_deg

        q_next = q_deg + delta_q_deg
        if respect_limits:
            for i in range(6):
                lo, hi = limits[i] if i < len(limits) else (-180.0, 180.0)
                q_next[i] = float(np.clip(q_next[i], lo, hi))
        if float(np.max(np.abs(q_next - q_deg))) < 1e-4:
            q_deg = q_next
            break
        q_deg = q_next

    cur_pos, cur_rot, _ = forward_kinematics_raw(q_deg.tolist(), tcp_offset, dh_table, sim_home_offsets)
    R_err = target_rot @ cur_rot.T
    e_rot = 0.5 * np.array([
        R_err[2, 1] - R_err[1, 2],
        R_err[0, 2] - R_err[2, 0],
        R_err[1, 0] - R_err[0, 1],
    ], dtype=np.float64)
    converged = float(np.linalg.norm(target_pos - cur_pos)) < (tol_pos * 2.0) and float(np.linalg.norm(e_rot)) < (tol_rot * 2.0)
    return converged, [float(a) for a in q_deg]


def inverse_kinematics(
    x: float, y: float, z: float,
    roll: float, pitch: float, yaw: float,
    current_q_deg: list[float] | None = None,
    tcp_offset: list[float] | None = None,
    dh_table: list[dict] | None = None,
    sim_home_offsets: list[float] | None = None,
) -> dict:
    if current_q_deg is None:
        current_q_deg = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    if tcp_offset is None:
        tcp_offset = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    table = dh_table if dh_table is not None else dh_lakrobo6.CURRENT_DH_TABLE_DEG
    R_target = rpy_deg_to_rotation_matrix(roll, pitch, yaw)
    P_target = np.array([x, y, z], dtype=np.float64)

    # Accurate max reach bound from active chain offsets + TCP offset
    chain_offsets = get_joint_offsets_from_table(table)
    base_pos = chain_offsets[0]
    max_arm_reach = sum(float(np.linalg.norm(v)) for v in chain_offsets[1:]) + float(np.linalg.norm(tcp_offset[:3])) + 30.0
    dist_to_base = float(np.linalg.norm(P_target - base_pos))
    if dist_to_base > max_arm_reach:
        return {
            "success": False,
            "error": "Out of reach: Vị trí mục tiêu vượt quá tầm với tối đa của robot",
            "joint_angles": [round(float(a), 2) for a in current_q_deg],
            "singularities": {"has_singularity": False, "wrist_singularity": False, "shoulder_singularity": False, "elbow_singularity": False},
            "is_within_limits": False,
            "violations": [f"Vượt tầm với ({dist_to_base:.1f} mm > {max_arm_reach:.1f} mm)"],
        }

    success, q_sol = solve_numerical_ik(
        P_target,
        R_target,
        current_q_deg,
        tcp_offset,
        dh_table=table,
        sim_home_offsets=sim_home_offsets,
        respect_limits=True,
    )

    cur_pos, cur_rot, flange_pos = forward_kinematics_raw(q_sol, tcp_offset, table, sim_home_offsets)
    pos_err = float(np.linalg.norm(P_target - cur_pos))
    R_err = R_target @ cur_rot.T
    rot_err = float(np.linalg.norm(0.5 * np.array([
        R_err[2, 1] - R_err[1, 2],
        R_err[0, 2] - R_err[2, 0],
        R_err[1, 0] - R_err[0, 1],
    ])))

    J = _compute_numeric_jacobian(np.array(q_sol, dtype=np.float64), cur_pos, cur_rot, tcp_offset, table, sim_home_offsets)
    singularities = detect_singularities(q_sol, flange_pos, J)
    is_valid, violations = check_joint_limits(q_sol)

    result = {
        "success": bool(success and is_valid),
        "joint_angles": [round(float(a), 2) for a in q_sol],
        "wrist_center": {"x": round(float(flange_pos[0]), 2), "y": round(float(flange_pos[1]), 2), "z": round(float(flange_pos[2]), 2)},
        "pos_error_mm": round(pos_err, 3),
        "rot_error_deg": round(float(np.degrees(rot_err)), 2),
        "singularities": singularities,
        "is_within_limits": is_valid,
        "violations": violations,
    }
    if not result["success"]:
        if not is_valid:
            result["error"] = "Vi phạm giới hạn khớp"
        else:
            result["error"] = f"Không hội tụ IK (sai số {pos_err:.2f} mm, {np.degrees(rot_err):.2f}°)"
    return result
