"""
Forward Kinematics (FK) for LAKRobo6 6-DOF Robot Arm.
Uses the exact joint-chain convention shared with frontend/js/robot.js and collision_planner.py
(jx, jy, jz offsets, per-joint rot_axis, sim_home_offsets, and joint sign convention).
"""
import numpy as np
from . import dh_lakrobo6


def dh_transform_matrix(a: float, alpha: float, d: float, theta: float) -> np.ndarray:
    """Standard Denavit-Hartenberg homogeneous transform (kept for reference/utilities)."""
    ct = np.cos(theta)
    st = np.sin(theta)
    ca = np.cos(alpha)
    sa = np.sin(alpha)
    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.0,      sa,       ca,      d],
        [0.0,     0.0,      0.0,    1.0]
    ], dtype=np.float64)


def axis_rotation_matrix_deg(axis: str, angle_deg: float) -> np.ndarray:
    rad = np.radians(angle_deg)
    c, s = np.cos(rad), np.sin(rad)
    ax = (axis or "z").lower()
    if ax == "x":
        return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float64)
    if ax == "y":
        return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def rotation_matrix_to_rpy_deg(R: np.ndarray) -> tuple[float, float, float]:
    """Converts rotation matrix to extrinsic XYZ / intrinsic ZYX RPY (roll, pitch, yaw) in degrees."""
    sy = np.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)
    singular = sy < 1e-6
    if not singular:
        roll = np.arctan2(R[2, 1], R[2, 2])
        pitch = np.arctan2(-R[2, 0], sy)
        yaw = np.arctan2(R[1, 0], R[0, 0])
    else:
        roll = np.arctan2(-R[1, 2], R[1, 1])
        pitch = np.arctan2(-R[2, 0], sy)
        yaw = 0.0
    return float(np.degrees(roll)), float(np.degrees(pitch)), float(np.degrees(yaw))


def rpy_deg_to_rotation_matrix(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    """Converts extrinsic XYZ / intrinsic ZYX RPY (roll, pitch, yaw) in degrees to rotation matrix."""
    r = np.radians(roll_deg)
    p = np.radians(pitch_deg)
    y = np.radians(yaw_deg)
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, np.cos(r), -np.sin(r)], [0.0, np.sin(r), np.cos(r)]], dtype=np.float64)
    Ry = np.array([[np.cos(p), 0.0, np.sin(p)], [0.0, 1.0, 0.0], [-np.sin(p), 0.0, np.cos(p)]], dtype=np.float64)
    Rz = np.array([[np.cos(y), -np.sin(y), 0.0], [np.sin(y), np.cos(y), 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return Rz @ Ry @ Rx


def get_joint_offsets_from_table(dh_table: list[dict]) -> list[np.ndarray]:
    """Extracts exact 3D translation offsets [J1..J6] in Robotics Z-up (mm) matching robot.js."""
    def g(idx: int, key: str, default: float = 0.0) -> float:
        if idx < len(dh_table):
            val = dh_table[idx].get(key, default)
            return float(val) if val is not None else default
        return default

    d1, a1 = g(0, "d", 118.0), g(0, "a", 0.0)
    a2, d2 = g(1, "a", 145.0), g(1, "d", 0.0)
    a3, d3 = g(2, "a", 0.0), g(2, "d", 0.0)
    d4, a4 = g(3, "d", 175.0), g(3, "a", 0.0)
    d5, a5 = g(4, "d", 0.0), g(4, "a", 0.0)
    d6, a6 = g(5, "d", 70.0), g(5, "a", 0.0)

    return [
        np.array([g(0, "jx"), g(0, "jy"), d1 + g(0, "jz")], dtype=np.float64),
        np.array([a1 + g(1, "jx"), d2 + g(1, "jy"), g(1, "jz")], dtype=np.float64),
        np.array([a3 + g(2, "jx"), d3 + g(2, "jy"), a2 + g(2, "jz")], dtype=np.float64),
        np.array([a4 + g(3, "jx"), g(3, "jy"), g(3, "jz")], dtype=np.float64),
        np.array([a5 + g(4, "jx"), d5 + g(4, "jy"), d4 + g(4, "jz")], dtype=np.float64),
        np.array([a6 + g(5, "jx"), g(5, "jy"), d6 + g(5, "jz")], dtype=np.float64),
    ]


def compute_robot_chain(
    joint_angles_deg: list[float],
    dh_table: list[dict] | None = None,
    tcp_offset: list[float] | None = None,
    sim_home_offsets: list[float] | None = None
) -> tuple[np.ndarray, np.ndarray, list[np.ndarray]]:
    """
    Computes unrounded float64 FK matching robot.js and collision_planner.py identically.
    Returns (T_flange, T_tcp, link_matrices[0..6]).
    """
    table = dh_table if dh_table is not None else dh_lakrobo6.CURRENT_DH_TABLE_DEG
    if tcp_offset is None:
        tcp_offset = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    offsets = get_joint_offsets_from_table(table)
    default_axes = ("z", "y", "y", "z", "y", "z")

    T_cur = np.eye(4, dtype=np.float64)
    link_matrices = [T_cur.copy()]

    for i in range(6):
        T_trans = np.eye(4, dtype=np.float64)
        T_trans[:3, 3] = offsets[i]
        axis = str(table[i].get("rot_axis") or default_axes[i]).lower() if i < len(table) else default_axes[i]
        eff_deg = dh_lakrobo6.effective_joint_angle_deg(i, float(joint_angles_deg[i]), sim_home_offsets)
        T_rot = np.eye(4, dtype=np.float64)
        T_rot[:3, :3] = axis_rotation_matrix_deg(axis, eff_deg)
        T_cur = T_cur @ T_trans @ T_rot
        link_matrices.append(T_cur.copy())

    T_flange = T_cur.copy()

    T_tcp_offset = np.eye(4, dtype=np.float64)
    T_tcp_offset[:3, :3] = rpy_deg_to_rotation_matrix(
        float(tcp_offset[3]) if len(tcp_offset) > 3 else 0.0,
        float(tcp_offset[4]) if len(tcp_offset) > 4 else 0.0,
        float(tcp_offset[5]) if len(tcp_offset) > 5 else 0.0,
    )
    T_tcp_offset[:3, 3] = [
        float(tcp_offset[0]) if len(tcp_offset) > 0 else 0.0,
        float(tcp_offset[1]) if len(tcp_offset) > 1 else 0.0,
        float(tcp_offset[2]) if len(tcp_offset) > 2 else 0.0,
    ]
    T_tcp = T_flange @ T_tcp_offset
    return T_flange, T_tcp, link_matrices


def forward_kinematics_raw(
    joint_angles_deg: list[float],
    tcp_offset: list[float] | None = None,
    dh_table: list[dict] | None = None,
    sim_home_offsets: list[float] | None = None
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Full float64 precision FK (NO rounding) for numerical IK & Jacobian computation."""
    T_flange, T_tcp, _ = compute_robot_chain(joint_angles_deg, dh_table, tcp_offset, sim_home_offsets)
    return T_tcp[:3, 3].copy(), T_tcp[:3, :3].copy(), T_flange[:3, 3].copy()


def forward_kinematics(
    joint_angles_deg: list[float],
    tcp_offset: list[float] | None = None,
    dh_table: list[dict] | None = None,
    sim_home_offsets: list[float] | None = None
) -> dict:
    T_flange, T_tcp, link_matrices = compute_robot_chain(joint_angles_deg, dh_table, tcp_offset, sim_home_offsets)

    flange_pos = T_flange[:3, 3]
    flange_rpy = rotation_matrix_to_rpy_deg(T_flange[:3, :3])
    tcp_pos = T_tcp[:3, 3]
    tcp_rpy = rotation_matrix_to_rpy_deg(T_tcp[:3, :3])

    return {
        "position": {"x": round(float(tcp_pos[0]), 3), "y": round(float(tcp_pos[1]), 3), "z": round(float(tcp_pos[2]), 3)},
        "orientation": {"roll": round(tcp_rpy[0], 2), "pitch": round(tcp_rpy[1], 2), "yaw": round(tcp_rpy[2], 2)},
        "flange_pose": {
            "x": round(float(flange_pos[0]), 3), "y": round(float(flange_pos[1]), 3), "z": round(float(flange_pos[2]), 3),
            "roll": round(flange_rpy[0], 2), "pitch": round(flange_rpy[1], 2), "yaw": round(flange_rpy[2], 2)
        },
        "link_matrices": [m.tolist() for m in link_matrices]
    }
