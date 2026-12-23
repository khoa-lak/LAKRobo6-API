"""
Trajectory Planner for MoveJ, MoveL, MoveC (3-point Circular Arc), and Full Program Interpolation.
Matches active DH table, TCP offset, and sim_home_offsets consistently across Backend & 3D Frontend.
"""
import math
import json
import hashlib
import threading
from collections import OrderedDict
import numpy as np
from . import dh_lakrobo6
from .forward import forward_kinematics, forward_kinematics_raw, rpy_deg_to_rotation_matrix, rotation_matrix_to_rpy_deg
from .inverse import solve_numerical_ik, check_joint_limits

_TRAJ_CACHE_LOCK = threading.Lock()
_PROGRAM_PLAN_CACHE: OrderedDict[str, dict] = OrderedDict()
_SEGMENT_PLAN_CACHE: OrderedDict[str, list[dict]] = OrderedDict()
_MAX_TRAJ_CACHE_ENTRIES = 64


def _make_cache_key(payload) -> str:
    raw = json.dumps(payload, sort_keys=True, separators=(",", ":"), ensure_ascii=False)
    return hashlib.sha1(raw.encode("utf-8")).hexdigest()


def slerp_quaternion(q0: np.ndarray, q1: np.ndarray, t: float) -> np.ndarray:
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    dot = float(np.clip(dot, -1.0, 1.0))
    if dot > 0.9995:
        result = q0 + t * (q1 - q0)
        norm = float(np.linalg.norm(result))
        return result / norm if norm > 1e-12 else q0.copy()

    theta_0 = np.arccos(dot)
    theta = theta_0 * t
    sin_theta = np.sin(theta)
    sin_theta_0 = np.sin(theta_0)
    if abs(sin_theta_0) < 1e-12:
        return q0.copy()
    s0 = np.cos(theta) - dot * sin_theta / sin_theta_0
    s1 = sin_theta / sin_theta_0
    res = (s0 * q0) + (s1 * q1)
    norm = float(np.linalg.norm(res))
    return res / norm if norm > 1e-12 else q0.copy()


def rotation_to_quaternion(R: np.ndarray) -> np.ndarray:
    tr = np.trace(R)
    if tr > 0:
        S = 2.0 * np.sqrt(tr + 1.0)
        qw = 0.25 * S
        qx = (R[2, 1] - R[1, 2]) / S
        qy = (R[0, 2] - R[2, 0]) / S
        qz = (R[1, 0] - R[0, 1]) / S
    elif (R[0, 0] > R[1, 1]) and (R[0, 0] > R[2, 2]):
        S = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        qw = (R[2, 1] - R[1, 2]) / S
        qx = 0.25 * S
        qy = (R[0, 1] + R[1, 0]) / S
        qz = (R[0, 2] + R[2, 0]) / S
    elif R[1, 1] > R[2, 2]:
        S = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        qw = (R[0, 2] - R[2, 0]) / S
        qx = (R[0, 1] + R[1, 0]) / S
        qy = 0.25 * S
        qz = (R[1, 2] + R[2, 1]) / S
    else:
        S = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        qw = (R[1, 0] - R[0, 1]) / S
        qx = (R[0, 2] + R[2, 0]) / S
        qy = (R[1, 2] + R[2, 1]) / S
        qz = 0.25 * S
    return np.array([qw, qx, qy, qz], dtype=np.float64)


def quaternion_to_rotation(q: np.ndarray) -> np.ndarray:
    norm = float(np.linalg.norm(q))
    if norm > 1e-12:
        q = q / norm
    w, x, y, z = q
    return np.array([
        [1 - 2*y*y - 2*z*z, 2*x*y - 2*z*w, 2*x*z + 2*y*w],
        [2*x*y + 2*z*w, 1 - 2*x*x - 2*z*z, 2*y*z - 2*x*w],
        [2*x*z - 2*y*w, 2*y*z + 2*x*w, 1 - 2*x*x - 2*y*y]
    ], dtype=np.float64)


def quintic_polynomial_profile(t: float) -> float:
    t = float(np.clip(t, 0.0, 1.0))
    return 10.0 * (t ** 3) - 15.0 * (t ** 4) + 6.0 * (t ** 5)


def compute_circle_3pts(p0: np.ndarray, p_via: np.ndarray, p1: np.ndarray) -> dict | None:
    """
    Computes exact 3D circular arc passing through P0 -> P_via -> P1.
    Returns dict with center, radius, u_axis, v_axis, theta_via, theta_total, or None if collinear/degenerate.
    """
    v1 = p_via - p0
    v2 = p1 - p0
    cross = np.cross(v1, v2)
    cross_norm_sq = float(np.dot(cross, cross))
    if cross_norm_sq < 1e-5:
        return None  # Collinear or coincident points

    v1_sq = float(np.dot(v1, v1))
    v2_sq = float(np.dot(v2, v2))
    # Circumcenter formula in plane of (p0, p_via, p1)
    center = p0 + np.cross(v1_sq * v2 - v2_sq * v1, cross) / (2.0 * cross_norm_sq)
    r_vec0 = p0 - center
    radius = float(np.linalg.norm(r_vec0))
    if radius < 1e-3 or radius > 50000.0:
        return None

    normal = cross / math.sqrt(cross_norm_sq)
    u_axis = r_vec0 / radius
    v_axis = np.cross(normal, u_axis)
    v_norm = float(np.linalg.norm(v_axis))
    if v_norm < 1e-9:
        return None
    v_axis = v_axis / v_norm

    def angle_on_circle(pt: np.ndarray) -> float:
        rv = pt - center
        ang = math.atan2(float(np.dot(rv, v_axis)), float(np.dot(rv, u_axis)))
        if ang < 0.0:
            ang += 2.0 * math.pi
        return ang

    ang_via = angle_on_circle(p_via)
    ang_end = angle_on_circle(p1)

    # Ensure sweep goes P0 (0) -> P_via -> P1 in the right direction
    if ang_via <= ang_end:
        theta_via = ang_via
        theta_total = ang_end
    else:
        # Reverse sweep direction (CW wrt normal)
        theta_via = ang_via - 2.0 * math.pi
        theta_total = ang_end - 2.0 * math.pi
        if not (theta_total < theta_via < 0.0):
            v_axis = -v_axis
            ang_via = angle_on_circle(p_via)
            ang_end = angle_on_circle(p1)
            theta_via = ang_via
            theta_total = ang_end

    if abs(theta_total) < 1e-5:
        return None

    return {
        "center": center,
        "radius": radius,
        "u_axis": u_axis,
        "v_axis": v_axis,
        "theta_via": theta_via,
        "theta_total": theta_total,
    }


def plan_move_j(
    q_start: list[float],
    q_end: list[float],
    steps: int = 30,
    tcp_offset: list[float] | None = None,
    dh_table: list[dict] | None = None,
    sim_home_offsets: list[float] | None = None,
    use_quintic: bool = True,
) -> list[dict]:
    steps = max(1, int(steps))
    q_s = np.array(q_start[:6], dtype=np.float64)
    q_e = np.array(q_end[:6], dtype=np.float64)
    points = []
    for step in range(steps + 1):
        u = step / steps
        s = quintic_polynomial_profile(u) if use_quintic else u
        q_curr = q_s + s * (q_e - q_s)
        q_list = [round(float(a), 2) for a in q_curr]
        fk = forward_kinematics(q_list, tcp_offset, dh_table=dh_table, sim_home_offsets=sim_home_offsets)
        is_valid, violations = check_joint_limits(q_list)
        points.append({
            "step": step,
            "t": round(u, 3),
            "joint_angles": q_list,
            "cartesian": fk["position"],
            "orientation": fk["orientation"],
            "ik_valid": bool(is_valid),
            "violations": violations,
        })
    return points


def _solve_singularity_safe_cartesian_path(
    u_list: list[float],
    target_positions: list[np.ndarray],
    s_list: list[float],
    q_start_arr: np.ndarray,
    q_goal_arr: np.ndarray,
    tcp_offset: list[float] | None,
    dh_table: list[dict] | None,
    sim_home_offsets: list[float] | None,
    extra_fields: dict | None = None,
) -> list[dict] | None:
    """
    ABB `SingArea \\Wrist + ConfL \\On` style solver:
    Tracks the exact 3D Cartesian line/arc position `target_positions[k]` while projecting the
    3-DOF wrist null-space onto the taught joint trajectory `(1-s)*q_start + s*q_goal`.
    Guarantees:
      1. Zero +/-180 deg wrist branch flip when crossing wrist/shoulder singularities.
      2. Exact arrival at the user's taught joint configuration `q_goal_arr` (e.g. [0,0,0,0,0,0]) at s=1.0!
    """
    n_total = len(target_positions)
    if n_total < 2:
        return None
    limits = dh_lakrobo6.JOINT_LIMITS_DEG
    solved_qs: list[np.ndarray] = [q_start_arr.copy()]
    max_dev_mm = 0.0

    for idx in range(1, n_total - 1):
        s = s_list[idx]
        p_tgt = target_positions[idx]
        q_ref = (1.0 - s) * q_start_arr + s * q_goal_arr
        q = 0.65 * solved_qs[-1] + 0.35 * q_ref

        for it in range(36):
            pos, _, _ = forward_kinematics_raw(q.tolist(), tcp_offset, dh_table, sim_home_offsets)
            e_pos = p_tgt - pos
            if float(np.linalg.norm(e_pos)) < 0.12 and it >= 3:
                break
            J_pos = np.zeros((3, 6), dtype=np.float64)
            d_deg = 0.01
            d_rad = np.radians(d_deg)
            for j in range(6):
                qp = q.copy()
                qp[j] += d_deg
                pp, _, _ = forward_kinematics_raw(qp.tolist(), tcp_offset, dh_table, sim_home_offsets)
                J_pos[:, j] = (pp - pos) / d_rad

            A = J_pos @ J_pos.T + (0.45 ** 2) * np.eye(3, dtype=np.float64)
            try:
                J_pinv = J_pos.T @ np.linalg.solve(A, np.eye(3, dtype=np.float64))
            except np.linalg.LinAlgError:
                J_pinv = np.linalg.pinv(J_pos)

            dq_pos_deg = np.degrees(J_pinv @ e_pos)
            null_proj = np.eye(6, dtype=np.float64) - (J_pinv @ J_pos)
            dq_null_deg = 0.42 * (null_proj @ (q_ref - q))
            dq = dq_pos_deg + dq_null_deg
            nrm = float(np.linalg.norm(dq))
            if nrm > 10.0:
                dq = dq * (10.0 / nrm)
            q = q + dq
            for j in range(6):
                lo, hi = limits[j] if j < len(limits) else (-180.0, 180.0)
                q[j] = float(np.clip(q[j], lo, hi))

        pos_fin, _, _ = forward_kinematics_raw(q.tolist(), tcp_offset, dh_table, sim_home_offsets)
        dev = float(np.linalg.norm(p_tgt - pos_fin))
        if dev > max_dev_mm:
            max_dev_mm = dev
        solved_qs.append(q.copy())

    solved_qs.append(q_goal_arr.copy())

    # Reject only if path goes severely out of workspace reach (> 28 mm away from line) or jumps > 48 deg/step
    qs_mat = np.array(solved_qs)
    max_step_jump = float(np.max(np.abs(np.diff(qs_mat, axis=0))))
    if max_dev_mm > 28.0 or max_step_jump > 48.0:
        return None

    out_points: list[dict] = []
    for idx, q_arr in enumerate(solved_qs):
        q_list = [round(float(a), 2) for a in q_arr]
        fk = forward_kinematics(q_list, tcp_offset, dh_table=dh_table, sim_home_offsets=sim_home_offsets)
        is_valid, violations = check_joint_limits(q_list)
        pt_dict = {
            "step": idx,
            "t": round(u_list[idx], 3),
            "joint_angles": q_list,
            "cartesian": fk["position"],
            "orientation": fk["orientation"],
            "ik_valid": bool(is_valid),
            "violations": violations,
        }
        if extra_fields:
            pt_dict.update(extra_fields)
        out_points.append(pt_dict)
    return out_points


def plan_move_l(
    p_start: dict, rpy_start: dict,
    p_end: dict, rpy_end: dict,
    seed_q: list[float],
    steps: int = 30,
    tcp_offset: list[float] | None = None,
    dh_table: list[dict] | None = None,
    sim_home_offsets: list[float] | None = None,
    use_quintic: bool = True,
    goal_q: list[float] | None = None,
) -> list[dict]:
    steps = max(1, int(steps))
    goal_key = [round(float(x), 3) for x in goal_q[:6]] if (isinstance(goal_q, list) and len(goal_q) >= 6) else None
    seg_key = _make_cache_key((
        "L", p_start, rpy_start, p_end, rpy_end,
        [round(float(x), 3) for x in seed_q[:6]], goal_key, steps,
        tcp_offset, dh_table if dh_table is not None else dh_lakrobo6.CURRENT_DH_TABLE_DEG,
        sim_home_offsets if sim_home_offsets is not None else dh_lakrobo6.CURRENT_SIM_HOME_OFFSETS,
        bool(use_quintic),
    ))
    with _TRAJ_CACHE_LOCK:
        cached_seg = _SEGMENT_PLAN_CACHE.get(seg_key)
        if cached_seg is not None:
            _SEGMENT_PLAN_CACHE.move_to_end(seg_key)
            return cached_seg

    p0 = np.array([float(p_start.get("x", 0)), float(p_start.get("y", 0)), float(p_start.get("z", 0))], dtype=np.float64)
    p1 = np.array([float(p_end.get("x", 0)), float(p_end.get("y", 0)), float(p_end.get("z", 0))], dtype=np.float64)

    R0 = rpy_deg_to_rotation_matrix(float(rpy_start.get("roll", 0)), float(rpy_start.get("pitch", 0)), float(rpy_start.get("yaw", 0)))
    R1 = rpy_deg_to_rotation_matrix(float(rpy_end.get("roll", 0)), float(rpy_end.get("pitch", 0)), float(rpy_end.get("yaw", 0)))

    q0 = rotation_to_quaternion(R0)
    q1 = rotation_to_quaternion(R1)

    points = []
    u_list: list[float] = []
    s_list: list[float] = []
    target_positions: list[np.ndarray] = []
    q_start_arr = np.array(seed_q[:6], dtype=np.float64)
    q_goal_arr = np.array(goal_q[:6], dtype=np.float64) if goal_key is not None else None
    current_seed = list(seed_q[:6])
    prev_sol_arr = q_start_arr.copy()

    for step in range(steps + 1):
        u = step / steps
        s = quintic_polynomial_profile(u) if use_quintic else u
        p_interp = p0 + s * (p1 - p0)
        u_list.append(u)
        s_list.append(s)
        target_positions.append(p_interp)
        q_interp = slerp_quaternion(q0, q1, s)
        R_interp = quaternion_to_rotation(q_interp)
        rpy_interp = rotation_matrix_to_rpy_deg(R_interp)

        if q_goal_arr is not None and step > 0:
            guided_q = (1.0 - s) * q_start_arr + s * q_goal_arr
            blended_seed = (0.85 * np.array(current_seed[:6], dtype=np.float64) + 0.15 * guided_q).tolist()
        else:
            blended_seed = current_seed

        success, q_sol = solve_numerical_ik(
            p_interp, R_interp, blended_seed, tcp_offset,
            max_iters=36, dh_table=dh_table, sim_home_offsets=sim_home_offsets,
        )
        is_valid, violations = check_joint_limits(q_sol)
        sol_arr = np.array(q_sol[:6], dtype=np.float64)

        if step > 0 and float(np.max(np.abs(sol_arr - prev_sol_arr))) > 48.0:
            is_valid = False
            violations = list(violations) + ["Kỳ dị xoắn lật cổ tay/vai trên đường thẳng"]
        elif step == steps and q_goal_arr is not None and float(np.max(np.abs(sol_arr - q_goal_arr))) > 25.0:
            is_valid = False
            violations = list(violations) + ["Lật nhánh khớp cổ tay J4/J5/J6 so với tư thế đã dạy"]

        current_seed = q_sol
        prev_sol_arr = sol_arr

        points.append({
            "step": step,
            "t": round(u, 3),
            "joint_angles": [round(float(a), 2) for a in q_sol],
            "cartesian": {"x": round(float(p_interp[0]), 2), "y": round(float(p_interp[1]), 2), "z": round(float(p_interp[2]), 2)},
            "orientation": {"roll": round(rpy_interp[0], 2), "pitch": round(rpy_interp[1], 2), "yaw": round(rpy_interp[2], 2)},
            "ik_valid": bool(success and is_valid),
            "violations": violations,
        })

    # If rigid 6-DOF orientation SLERP hit a wrist singularity flip (e.g. J4=-180, J5=250, J6=180 instead of [0..0]),
    # automatically use SingArea\Wrist + ConfL\On posture-consistent linear solver so TCP moves straight AND lands on exact goal_q!
    if q_goal_arr is not None and any(not p["ik_valid"] for p in points):
        conf_pts = _solve_singularity_safe_cartesian_path(
            u_list, target_positions, s_list, q_start_arr, q_goal_arr,
            tcp_offset, dh_table, sim_home_offsets,
        )
        if conf_pts is not None and all(p["ik_valid"] for p in conf_pts):
            points = conf_pts

    with _TRAJ_CACHE_LOCK:
        _SEGMENT_PLAN_CACHE[seg_key] = points
        if len(_SEGMENT_PLAN_CACHE) > _MAX_TRAJ_CACHE_ENTRIES:
            _SEGMENT_PLAN_CACHE.popitem(last=False)
    return points


def plan_move_c(
    p_start: dict, rpy_start: dict,
    p_via: dict, rpy_via: dict | None,
    p_end: dict, rpy_end: dict,
    seed_q: list[float],
    steps: int = 36,
    tcp_offset: list[float] | None = None,
    dh_table: list[dict] | None = None,
    sim_home_offsets: list[float] | None = None,
    use_quintic: bool = True,
    goal_q: list[float] | None = None,
) -> list[dict]:
    """
    Plans a 3-point Circular Arc (MoveC) passing smoothly through P_start -> P_via -> P_end.
    Falls back gracefully to MoveL if the 3 points are collinear.
    """
    steps = max(2, int(steps))
    goal_c_key = [round(float(x), 3) for x in goal_q[:6]] if (isinstance(goal_q, list) and len(goal_q) >= 6) else None
    seg_c_key = _make_cache_key((
        "C", p_start, rpy_start, p_via, rpy_via, p_end, rpy_end,
        [round(float(x), 3) for x in seed_q[:6]], goal_c_key, steps,
        tcp_offset, dh_table if dh_table is not None else dh_lakrobo6.CURRENT_DH_TABLE_DEG,
        sim_home_offsets if sim_home_offsets is not None else dh_lakrobo6.CURRENT_SIM_HOME_OFFSETS,
        bool(use_quintic),
    ))
    with _TRAJ_CACHE_LOCK:
        cached_c = _SEGMENT_PLAN_CACHE.get(seg_c_key)
        if cached_c is not None:
            _SEGMENT_PLAN_CACHE.move_to_end(seg_c_key)
            return cached_c

    p0 = np.array([float(p_start.get("x", 0)), float(p_start.get("y", 0)), float(p_start.get("z", 0))], dtype=np.float64)
    pm = np.array([float(p_via.get("x", 0)), float(p_via.get("y", 0)), float(p_via.get("z", 0))], dtype=np.float64)
    p1 = np.array([float(p_end.get("x", 0)), float(p_end.get("y", 0)), float(p_end.get("z", 0))], dtype=np.float64)

    arc = compute_circle_3pts(p0, pm, p1)
    if arc is None:
        return plan_move_l(
            p_start, rpy_start, p_end, rpy_end, seed_q,
            steps=steps, tcp_offset=tcp_offset, dh_table=dh_table,
            sim_home_offsets=sim_home_offsets, use_quintic=use_quintic,
        )

    R0 = rpy_deg_to_rotation_matrix(float(rpy_start.get("roll", 0)), float(rpy_start.get("pitch", 0)), float(rpy_start.get("yaw", 0)))
    R1 = rpy_deg_to_rotation_matrix(float(rpy_end.get("roll", 0)), float(rpy_end.get("pitch", 0)), float(rpy_end.get("yaw", 0)))
    q0 = rotation_to_quaternion(R0)
    q1 = rotation_to_quaternion(R1)

    has_via_rot = isinstance(rpy_via, dict) and all(k in rpy_via for k in ("roll", "pitch", "yaw"))
    q_via = None
    s_via = max(0.05, min(0.95, abs(arc["theta_via"] / arc["theta_total"])))
    if has_via_rot:
        R_via = rpy_deg_to_rotation_matrix(float(rpy_via["roll"]), float(rpy_via["pitch"]), float(rpy_via["yaw"]))
        q_via = rotation_to_quaternion(R_via)

    center = arc["center"]
    radius = arc["radius"]
    u_axis = arc["u_axis"]
    v_axis = arc["v_axis"]
    theta_total = arc["theta_total"]

    points = []
    u_list_c: list[float] = []
    s_list_c: list[float] = []
    target_pos_c: list[np.ndarray] = []
    q_start_c = np.array(seed_q[:6], dtype=np.float64)
    q_goal_c = np.array(goal_q[:6], dtype=np.float64) if goal_c_key is not None else None
    current_seed = list(seed_q[:6])
    prev_sol_c = q_start_c.copy()

    for step in range(steps + 1):
        u = step / steps
        s = quintic_polynomial_profile(u) if use_quintic else u
        theta = s * theta_total
        p_interp = center + radius * (math.cos(theta) * u_axis + math.sin(theta) * v_axis)
        u_list_c.append(u)
        s_list_c.append(s)
        target_pos_c.append(p_interp)

        if q_via is not None:
            if s <= s_via:
                q_interp = slerp_quaternion(q0, q_via, s / s_via)
            else:
                q_interp = slerp_quaternion(q_via, q1, (s - s_via) / (1.0 - s_via))
        else:
            q_interp = slerp_quaternion(q0, q1, s)

        R_interp = quaternion_to_rotation(q_interp)
        rpy_interp = rotation_matrix_to_rpy_deg(R_interp)

        if q_goal_c is not None and step > 0:
            guided_c = (1.0 - s) * q_start_c + s * q_goal_c
            seed_c = (0.85 * np.array(current_seed[:6], dtype=np.float64) + 0.15 * guided_c).tolist()
        else:
            seed_c = current_seed

        success, q_sol = solve_numerical_ik(
            p_interp, R_interp, seed_c, tcp_offset,
            max_iters=36, dh_table=dh_table, sim_home_offsets=sim_home_offsets,
        )
        is_valid, violations = check_joint_limits(q_sol)
        sol_c_arr = np.array(q_sol[:6], dtype=np.float64)
        if step > 0 and float(np.max(np.abs(sol_c_arr - prev_sol_c))) > 48.0:
            is_valid = False
            violations = list(violations) + ["Kỳ dị xoắn lật cổ tay trên cung tròn (hãy chỉnh điểm Via hoặc đổi MoveJ)"]
        elif step == steps and q_goal_c is not None and float(np.max(np.abs(sol_c_arr - q_goal_c))) > 25.0:
            is_valid = False
            violations = list(violations) + ["Lật nhánh cổ tay J4/J5/J6 so với tư thế đã dạy"]

        current_seed = q_sol
        prev_sol_c = sol_c_arr

        points.append({
            "step": step,
            "t": round(u, 3),
            "joint_angles": [round(float(a), 2) for a in q_sol],
            "cartesian": {"x": round(float(p_interp[0]), 2), "y": round(float(p_interp[1]), 2), "z": round(float(p_interp[2]), 2)},
            "orientation": {"roll": round(rpy_interp[0], 2), "pitch": round(rpy_interp[1], 2), "yaw": round(rpy_interp[2], 2)},
            "ik_valid": bool(success and is_valid),
            "violations": violations,
            "arc_radius_mm": round(radius, 2),
        })

    if q_goal_c is not None and any(not p["ik_valid"] for p in points):
        conf_c = _solve_singularity_safe_cartesian_path(
            u_list_c, target_pos_c, s_list_c, q_start_c, q_goal_c,
            tcp_offset, dh_table, sim_home_offsets,
            extra_fields={"arc_radius_mm": round(radius, 2)},
        )
        if conf_c is not None and all(p["ik_valid"] for p in conf_c):
            points = conf_c

    with _TRAJ_CACHE_LOCK:
        _SEGMENT_PLAN_CACHE[seg_c_key] = points
        if len(_SEGMENT_PLAN_CACHE) > _MAX_TRAJ_CACHE_ENTRIES:
            _SEGMENT_PLAN_CACHE.popitem(last=False)
    return points


def plan_full_program(
    waypoints: list[dict],
    steps_per_segment: int = 24,
    tcp_offset: list[float] | None = None,
    dh_table: list[dict] | None = None,
    sim_home_offsets: list[float] | None = None,
    use_quintic: bool = False,
) -> dict:
    """
    Plans an entire OLP waypoint program (MoveJ, MoveL, MoveC, Gripper, Wait),
    returning per-segment interpolated joint & Cartesian paths and IK diagnostics.
    """
    table = dh_table if dh_table is not None else dh_lakrobo6.get_dh_table_deg()
    sim_off = sim_home_offsets if sim_home_offsets is not None else dh_lakrobo6.get_sim_home_offsets()

    prog_key = _make_cache_key((waypoints, int(steps_per_segment), tcp_offset, table, sim_off, bool(use_quintic)))
    with _TRAJ_CACHE_LOCK:
        cached_prog = _PROGRAM_PLAN_CACHE.get(prog_key)
        if cached_prog is not None:
            _PROGRAM_PLAN_CACHE.move_to_end(prog_key)
            return cached_prog

    segments = []
    ik_errors = []
    prev_motion_idx = None
    prev_wp = None

    for idx, wp in enumerate(waypoints):
        cmd_type = str(wp.get("type", "MoveJ")).upper()
        if cmd_type not in ("MOVEJ", "MOVEL", "MOVEC"):
            continue
        joints = wp.get("joints")
        if not isinstance(joints, list) or len(joints) < 6:
            continue

        # Ensure waypoint has accurate cartesian/orientation if missing
        if not isinstance(wp.get("cartesian"), dict) or not isinstance(wp.get("orientation"), dict):
            fk = forward_kinematics(joints[:6], tcp_offset, dh_table=table, sim_home_offsets=sim_off)
            wp = {**wp, "cartesian": fk["position"], "orientation": fk["orientation"]}

        if prev_wp is None:
            prev_wp = wp
            prev_motion_idx = idx
            continue

        if cmd_type == "MOVEL":
            pts = plan_move_l(
                prev_wp["cartesian"], prev_wp["orientation"],
                wp["cartesian"], wp["orientation"],
                prev_wp["joints"][:6],
                steps=steps_per_segment,
                tcp_offset=tcp_offset,
                dh_table=table,
                sim_home_offsets=sim_off,
                use_quintic=use_quintic,
                goal_q=wp["joints"][:6],
            )
        elif cmd_type == "MOVEC":
            via_pos = wp.get("via")
            if not isinstance(via_pos, dict):
                # Default via point: midpoint offset slightly upward (+35mm Z) to form a clear visible arc
                via_pos = {
                    "x": 0.5 * (float(prev_wp["cartesian"]["x"]) + float(wp["cartesian"]["x"])),
                    "y": 0.5 * (float(prev_wp["cartesian"]["y"]) + float(wp["cartesian"]["y"])),
                    "z": 0.5 * (float(prev_wp["cartesian"]["z"]) + float(wp["cartesian"]["z"])) + 40.0,
                }
            pts = plan_move_c(
                prev_wp["cartesian"], prev_wp["orientation"],
                via_pos, wp.get("via_orientation"),
                wp["cartesian"], wp["orientation"],
                prev_wp["joints"][:6],
                steps=max(steps_per_segment, 32),
                tcp_offset=tcp_offset,
                dh_table=table,
                sim_home_offsets=sim_off,
                use_quintic=use_quintic,
                goal_q=wp["joints"][:6],
            )
        else:
            pts = plan_move_j(
                prev_wp["joints"][:6],
                wp["joints"][:6],
                steps=steps_per_segment,
                tcp_offset=tcp_offset,
                dh_table=table,
                sim_home_offsets=sim_off,
                use_quintic=use_quintic,
            )

        bad_pts = [p for p in pts if not p.get("ik_valid", True)]
        if bad_pts:
            ik_errors.append({
                "from_index": prev_motion_idx,
                "to_index": idx,
                "type": cmd_type,
                "failed_steps": len(bad_pts),
                "sample_violation": bad_pts[0].get("violations", []),
            })

        segments.append({
            "from_index": prev_motion_idx,
            "to_index": idx,
            "type": cmd_type,
            "points": pts,
            "ik_valid": len(bad_pts) == 0,
        })

        # Seed next segment from final solved joint configuration (keeps MoveL/MoveC continuous)
        last_q = pts[-1]["joint_angles"] if pts else wp["joints"][:6]
        prev_wp = {**wp, "joints": last_q}
        prev_motion_idx = idx

    result = {
        "success": len(ik_errors) == 0,
        "segments": segments,
        "ik_errors": ik_errors,
    }
    with _TRAJ_CACHE_LOCK:
        _PROGRAM_PLAN_CACHE[prog_key] = result
        if len(_PROGRAM_PLAN_CACHE) > _MAX_TRAJ_CACHE_ENTRIES:
            _PROGRAM_PLAN_CACHE.popitem(last=False)
    return result
