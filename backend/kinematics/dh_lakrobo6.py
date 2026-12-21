"""
Denavit-Hartenberg (DH) parameters, joint offsets, and kinematic constraints for LAKRobo6 6-DOF.
Supports dynamic runtime updates and multi-model robot persistence.
Distances in mm, angles in radians (internal) and degrees (UI/API).
"""
import copy
import numpy as np

DEFAULT_DH_TABLE_DEG = [
    {"joint": 1, "name": "J1 (Shoulder Base)", "a": 0.0,   "alpha_deg": 90.0,  "d": 118.0, "offset_deg": 0.0,  "min_deg": 0.0,    "max_deg": 300.0, "jx": 0.0, "jy": 0.0, "jz": 0.0, "rot_axis": "z"},
    {"joint": 2, "name": "J2 (Upper Arm)",     "a": 145.0, "alpha_deg": 0.0,   "d": 0.0,   "offset_deg": 90.0, "min_deg": 0.0,    "max_deg": 130.0, "jx": 0.0, "jy": 0.0, "jz": 0.0, "rot_axis": "y"},
    {"joint": 3, "name": "J3 (Elbow)",         "a": 0.0,   "alpha_deg": 90.0,  "d": 0.0,   "offset_deg": 0.0,  "min_deg": 0.0,    "max_deg": 200.0, "jx": 0.0, "jy": 0.0, "jz": 0.0, "rot_axis": "y"},
    {"joint": 4, "name": "J4 (Forearm)",       "a": 0.0,   "alpha_deg": -90.0, "d": 175.0, "offset_deg": 0.0,  "min_deg": -180.0, "max_deg": 180.0, "jx": 0.0, "jy": 0.0, "jz": 0.0, "rot_axis": "z"},
    {"joint": 5, "name": "J5 (Wrist)",         "a": 0.0,   "alpha_deg": 90.0,  "d": 0.0,   "offset_deg": 0.0,  "min_deg": 0.0,    "max_deg": 300.0, "jx": 0.0, "jy": 0.0, "jz": 0.0, "rot_axis": "y"},
    {"joint": 6, "name": "J6 (Flange)",        "a": 0.0,   "alpha_deg": 0.0,   "d": 70.0,  "offset_deg": 0.0,  "min_deg": -180.0, "max_deg": 180.0, "jx": 0.0, "jy": 0.0, "jz": 0.0, "rot_axis": "z"},
]

DEFAULT_LINK_OFFSETS = [
    {"link": 0, "name": "Part 0: Đế Robot (Base)",        "dx": 0.0, "dy": 0.0, "dz": 0.0, "rx": 0.0, "ry": 0.0, "rz": 0.0, "pivot_dx": 0.0, "pivot_dy": 0.0, "pivot_dz": 0.0, "pivot_rx": 0.0, "pivot_ry": 0.0, "pivot_rz": 0.0, "scale": 1.0, "coord_mode": "dh_joint", "align_mode": "cad", "stl_up_axis": "z", "rot_axis": "z", "auto_center": False, "deleted": False, "stl_file": None},
    {"link": 1, "name": "Part 1: Cụm Vai (Khâu J1)",      "dx": 0.0, "dy": 0.0, "dz": 0.0, "rx": 0.0, "ry": 0.0, "rz": 0.0, "pivot_dx": 0.0, "pivot_dy": 0.0, "pivot_dz": 0.0, "pivot_rx": 0.0, "pivot_ry": 0.0, "pivot_rz": 0.0, "scale": 1.0, "coord_mode": "dh_joint", "align_mode": "cad", "stl_up_axis": "z", "rot_axis": "z", "auto_center": False, "deleted": False, "stl_file": None},
    {"link": 2, "name": "Part 2: Cánh Tay Trên (Khâu J2)","dx": 0.0, "dy": 0.0, "dz": 0.0, "rx": 0.0, "ry": 0.0, "rz": 0.0, "pivot_dx": 0.0, "pivot_dy": 0.0, "pivot_dz": 0.0, "pivot_rx": 0.0, "pivot_ry": 0.0, "pivot_rz": 0.0, "scale": 1.0, "coord_mode": "dh_joint", "align_mode": "cad", "stl_up_axis": "z", "rot_axis": "y", "auto_center": False, "deleted": False, "stl_file": None},
    {"link": 3, "name": "Part 3: Khuỷu Tay (Khâu J3)",    "dx": 0.0, "dy": 0.0, "dz": 0.0, "rx": 0.0, "ry": 0.0, "rz": 0.0, "pivot_dx": 0.0, "pivot_dy": 0.0, "pivot_dz": 0.0, "pivot_rx": 0.0, "pivot_ry": 0.0, "pivot_rz": 0.0, "scale": 1.0, "coord_mode": "dh_joint", "align_mode": "cad", "stl_up_axis": "z", "rot_axis": "y", "auto_center": False, "deleted": False, "stl_file": None},
    {"link": 4, "name": "Part 4: Cẳng Tay (Khâu J4)",     "dx": 0.0, "dy": 0.0, "dz": 0.0, "rx": 0.0, "ry": 0.0, "rz": 0.0, "pivot_dx": 0.0, "pivot_dy": 0.0, "pivot_dz": 0.0, "pivot_rx": 0.0, "pivot_ry": 0.0, "pivot_rz": 0.0, "scale": 1.0, "coord_mode": "dh_joint", "align_mode": "cad", "stl_up_axis": "z", "rot_axis": "z", "auto_center": False, "deleted": False, "stl_file": None},
    {"link": 5, "name": "Part 5: Cổ Tay (Khâu J5)",       "dx": 0.0, "dy": 0.0, "dz": 0.0, "rx": 0.0, "ry": 0.0, "rz": 0.0, "pivot_dx": 0.0, "pivot_dy": 0.0, "pivot_dz": 0.0, "pivot_rx": 0.0, "pivot_ry": 0.0, "pivot_rz": 0.0, "scale": 1.0, "coord_mode": "dh_joint", "align_mode": "cad", "stl_up_axis": "z", "rot_axis": "y", "auto_center": False, "deleted": False, "stl_file": None},
    {"link": 6, "name": "Part 6: Mặt Bích (Khâu J6)",     "dx": 0.0, "dy": 0.0, "dz": 0.0, "rx": 0.0, "ry": 0.0, "rz": 0.0, "pivot_dx": 0.0, "pivot_dy": 0.0, "pivot_dz": 0.0, "pivot_rx": 0.0, "pivot_ry": 0.0, "pivot_rz": 0.0, "scale": 1.0, "coord_mode": "dh_joint", "align_mode": "cad", "stl_up_axis": "z", "rot_axis": "z", "auto_center": False, "deleted": False, "stl_file": None},
]

# Single source of truth for App <-> STM32 Hardware joint sign mapping
DEFAULT_APP_TO_HW_SIGN = [-1.0, 1.0, -1.0, 1.0, -1.0, 1.0]
APP_TO_HW_SIGN = list(DEFAULT_APP_TO_HW_SIGN)

# Catalog of open robot topologies (6-DOF active & complete; other topologies ready for deep expansion)
ROBOT_ARCHITECTURES = [
    {
        "id": "articulated_6dof",
        "name": "Cánh Tay 6 Trục (6R Articulated)",
        "short_name": "6-DOF Arm",
        "dof": 6,
        "joint_types": ["R", "R", "R", "R", "R", "R"],
        "status": "active",
        "badge": "Đầy đủ",
        "description": "Cánh tay công nghiệp 6 bậc tự do khớp xoay (Shoulder-Elbow-Spherical Wrist), hỗ trợ đầy đủ FK/IK, MoveJ/MoveL/MoveC, RRT-Connect và STM32.",
    },
    {
        "id": "scara_4dof",
        "name": "SCARA 4 Trục (RRPR)",
        "short_name": "SCARA 4-DOF",
        "dof": 4,
        "joint_types": ["R", "R", "P", "R"],
        "status": "template",
        "badge": "Khung mở rộng",
        "description": "Robot gắp-đặt tốc độ cao mặt phẳng ngang (J1, J2 quay song song Z; J3 tịnh tiến Z; J4 xoay cổ tay).",
        "default_params": {"L1_mm": 225.0, "L2_mm": 175.0, "Z_stroke_mm": 150.0, "theta4_range_deg": 360.0},
    },
    {
        "id": "palletizing_4dof",
        "name": "Palletizing 4-5 Trục (Cơ cấu bình hành)",
        "short_name": "Palletizing",
        "dof": 4,
        "joint_types": ["R", "R", "R", "R"],
        "status": "template",
        "badge": "Khung mở rộng",
        "description": "Cánh tay bốc xếp hàng tải trọng lớn luôn giữ mặt bích song song mặt sàn nhờ cơ cấu liên kết bình hành.",
        "default_params": {"base_h_mm": 350.0, "upper_arm_mm": 450.0, "forearm_mm": 500.0, "payload_kg": 15.0},
    },
    {
        "id": "delta_3dof",
        "name": "Delta Song Song (3-4 Trục)",
        "short_name": "Delta Parallel",
        "dof": 4,
        "joint_types": ["R", "R", "R", "R"],
        "status": "template",
        "badge": "Khung mở rộng",
        "description": "Robot chuỗi đóng song song siêu tốc dùng cho phân loại sản phẩm trên băng tải.",
        "default_params": {"base_radius_mm": 160.0, "ee_radius_mm": 55.0, "bicep_mm": 200.0, "forearm_mm": 420.0},
    },
    {
        "id": "cobot_7dof",
        "name": "Cobot 7 Trục / 6R + Rail Tuyến Tính",
        "short_name": "7-DOF / Rail",
        "dof": 7,
        "joint_types": ["P", "R", "R", "R", "R", "R", "R"],
        "status": "template",
        "badge": "Khung mở rộng",
        "description": "Cánh tay 6 bậc kết hợp trục trượt tuyến tính thứ 7 (Linear Track) hoặc khớp khuỷu dư dẫn động (Redundant Manipulator).",
        "default_params": {"rail_stroke_mm": 1200.0, "nullspace_opt": "mani_max"},
    },
]


def get_app_to_hw_sign() -> list[float]:
    return list(APP_TO_HW_SIGN)


def set_app_to_hw_sign(signs: list[float] | None) -> list[float]:
    global APP_TO_HW_SIGN
    if isinstance(signs, (list, tuple)) and len(signs) >= 6:
        APP_TO_HW_SIGN = [-1.0 if float(signs[i]) < 0 else 1.0 for i in range(6)]
    else:
        APP_TO_HW_SIGN = list(DEFAULT_APP_TO_HW_SIGN)
    return get_app_to_hw_sign()

# Matching robot.js _applyJointNodeRotation() exactly:
# J3, J4, J5 invert input angle; J1 negates totalDeg (including sim_home_offset).
INVERT_SIM_JOINTS = (False, False, True, True, True, False)
NEGATE_TOTAL_JOINTS = (True, False, False, False, False, False)

CURRENT_DH_TABLE_DEG = copy.deepcopy(DEFAULT_DH_TABLE_DEG)
CURRENT_LINK_OFFSETS = copy.deepcopy(DEFAULT_LINK_OFFSETS)
CURRENT_SIM_HOME_OFFSETS = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

D1 = 118.0
A2 = 145.0
A3 = 0.0
D4 = 175.0
D6 = 70.0

DH_PARAMS = []
JOINT_LIMITS_DEG = []


def effective_joint_angle_deg(joint_idx: int, angle_deg: float, sim_home_offsets: list[float] | None = None) -> float:
    """
    Converts a user/app joint angle (deg) to the physical 3D chain rotation angle (deg),
    matching frontend/js/robot.js _applyJointNodeRotation() exactly.
    """
    offs = sim_home_offsets if sim_home_offsets is not None else CURRENT_SIM_HOME_OFFSETS
    offset = float(offs[joint_idx]) if joint_idx < len(offs) else 0.0
    directed = -float(angle_deg) if INVERT_SIM_JOINTS[joint_idx] else float(angle_deg)
    total = directed + offset
    return -total if NEGATE_TOTAL_JOINTS[joint_idx] else total


def get_sim_home_offsets() -> list[float]:
    return list(CURRENT_SIM_HOME_OFFSETS)


def set_sim_home_offsets(offsets: list[float]) -> list[float]:
    global CURRENT_SIM_HOME_OFFSETS
    if not isinstance(offsets, (list, tuple)) or len(offsets) < 6:
        return get_sim_home_offsets()
    CURRENT_SIM_HOME_OFFSETS = [float(offsets[i]) if offsets[i] is not None else 0.0 for i in range(6)]
    return get_sim_home_offsets()


def clamp_joints_to_limits(joints_deg: list[float]) -> list[float]:
    clamped = []
    for i in range(6):
        val = float(joints_deg[i]) if i < len(joints_deg) else 0.0
        lo, hi = JOINT_LIMITS_DEG[i] if i < len(JOINT_LIMITS_DEG) else (-180.0, 180.0)
        clamped.append(float(np.clip(val, lo, hi)))
    return clamped


def validate_joint_limits(joints_deg: list[float], tol_deg: float = 0.01) -> tuple[bool, list[str]]:
    violations = []
    for i in range(min(6, len(joints_deg))):
        lo, hi = JOINT_LIMITS_DEG[i] if i < len(JOINT_LIMITS_DEG) else (-180.0, 180.0)
        angle = float(joints_deg[i])
        if angle < lo - tol_deg or angle > hi + tol_deg:
            violations.append(f"J{i+1}: {angle:.2f}° ngoài phạm vi [{lo}°, {hi}°]")
    return (len(violations) == 0), violations


def _rebuild_runtime_dh():
    global D1, A2, A3, D4, D6, DH_PARAMS, JOINT_LIMITS_DEG
    DH_PARAMS.clear()
    JOINT_LIMITS_DEG.clear()

    for row in CURRENT_DH_TABLE_DEG:
        DH_PARAMS.append({
            "a": float(row.get("a", 0.0)),
            "alpha": float(np.radians(row.get("alpha_deg", 0.0))),
            "d": float(row.get("d", 0.0)),
            "offset": float(np.radians(row.get("offset_deg", 0.0)))
        })
        lo = float(row.get("min_deg", -180.0))
        hi = float(row.get("max_deg", 180.0))
        if lo > hi:
            lo, hi = hi, lo
        JOINT_LIMITS_DEG.append([lo, hi])

    if len(CURRENT_DH_TABLE_DEG) >= 6:
        D1 = float(CURRENT_DH_TABLE_DEG[0].get("d", 118.0))
        A2 = float(CURRENT_DH_TABLE_DEG[1].get("a", 145.0))
        A3 = float(CURRENT_DH_TABLE_DEG[2].get("a", 0.0))
        D4 = float(CURRENT_DH_TABLE_DEG[3].get("d", 175.0))
        D6 = float(CURRENT_DH_TABLE_DEG[5].get("d", 70.0))


def get_dh_table_deg() -> list[dict]:
    return copy.deepcopy(CURRENT_DH_TABLE_DEG)


def set_dh_table_deg(new_table: list[dict]) -> list[dict]:
    global CURRENT_DH_TABLE_DEG
    if not isinstance(new_table, list) or len(new_table) != 6:
        raise ValueError("DH table must contain 6 rows (J1..J6)")

    updated = []
    for i, row in enumerate(new_table):
        default_row = DEFAULT_DH_TABLE_DEG[i]
        lo = float(row.get("min_deg", default_row["min_deg"]))
        hi = float(row.get("max_deg", default_row["max_deg"]))
        if lo > hi:
            lo, hi = hi, lo
        axis = str(row.get("rot_axis", default_row["rot_axis"])).lower()
        if axis not in ("x", "y", "z"):
            axis = default_row["rot_axis"]
        updated.append({
            "joint": i + 1,
            "name": str(row.get("name", default_row["name"])),
            "a": float(row.get("a", default_row["a"])),
            "alpha_deg": float(row.get("alpha_deg", default_row["alpha_deg"])),
            "d": float(row.get("d", default_row["d"])),
            "offset_deg": float(row.get("offset_deg", default_row["offset_deg"])),
            "min_deg": lo,
            "max_deg": hi,
            "jx": float(row.get("jx", 0.0)),
            "jy": float(row.get("jy", 0.0)),
            "jz": float(row.get("jz", 0.0)),
            "rot_axis": axis,
        })
    CURRENT_DH_TABLE_DEG = updated
    _rebuild_runtime_dh()
    return get_dh_table_deg()


def reset_dh_table_deg() -> list[dict]:
    global CURRENT_DH_TABLE_DEG
    CURRENT_DH_TABLE_DEG = copy.deepcopy(DEFAULT_DH_TABLE_DEG)
    _rebuild_runtime_dh()
    return get_dh_table_deg()


def get_link_offsets() -> list[dict]:
    return copy.deepcopy(CURRENT_LINK_OFFSETS)


def set_link_offsets(new_offsets: list[dict]) -> list[dict]:
    global CURRENT_LINK_OFFSETS
    if not isinstance(new_offsets, list) or len(new_offsets) != 7:
        return get_link_offsets()
    updated = []
    for i, row in enumerate(new_offsets):
        def_row = DEFAULT_LINK_OFFSETS[i]
        updated.append({
            "link": i,
            "name": str(row.get("name", def_row["name"])),
            "dx": float(row.get("dx", 0.0)),
            "dy": float(row.get("dy", 0.0)),
            "dz": float(row.get("dz", 0.0)),
            "rx": float(row.get("rx", 0.0)),
            "ry": float(row.get("ry", 0.0)),
            "rz": float(row.get("rz", 0.0)),
            "pivot_dx": float(row.get("pivot_dx", 0.0)),
            "pivot_dy": float(row.get("pivot_dy", 0.0)),
            "pivot_dz": float(row.get("pivot_dz", 0.0)),
            "pivot_rx": float(row.get("pivot_rx", 0.0)),
            "pivot_ry": float(row.get("pivot_ry", 0.0)),
            "pivot_rz": float(row.get("pivot_rz", 0.0)),
            "scale": max(1e-4, float(row.get("scale", 1.0))),
            "scale_xyz": (
                [
                    max(0.05, float(row["scale_xyz"][0])),
                    max(0.05, float(row["scale_xyz"][1])),
                    max(0.05, float(row["scale_xyz"][2])),
                ]
                if isinstance(row.get("scale_xyz"), list) and len(row["scale_xyz"]) >= 3
                else CURRENT_LINK_OFFSETS[i].get("scale_xyz")
            ),
            "coord_mode": str(row.get("coord_mode", CURRENT_LINK_OFFSETS[i].get("coord_mode", "dh_joint"))),
            "align_mode": str(row.get("align_mode", CURRENT_LINK_OFFSETS[i].get("align_mode", "cad"))),
            "stl_up_axis": str(row.get("stl_up_axis", CURRENT_LINK_OFFSETS[i].get("stl_up_axis", "z"))),
            "rot_axis": str(row.get("rot_axis", CURRENT_LINK_OFFSETS[i].get("rot_axis", def_row["rot_axis"]))),
            "auto_center": bool(row.get("auto_center", CURRENT_LINK_OFFSETS[i].get("auto_center", False))),
            "deleted": bool(row.get("deleted", CURRENT_LINK_OFFSETS[i].get("deleted", False))),
            "stl_file": row.get("stl_file", CURRENT_LINK_OFFSETS[i].get("stl_file")),
            "block_shape": str(row.get("block_shape", CURRENT_LINK_OFFSETS[i].get("block_shape") or "auto")),
            "block_size": (
                {
                    "w": max(0.0, float(row["block_size"].get("w", 0.0))),
                    "d": max(0.0, float(row["block_size"].get("d", 0.0))),
                    "h": max(0.0, float(row["block_size"].get("h", 0.0))),
                }
                if isinstance(row.get("block_size"), dict)
                else CURRENT_LINK_OFFSETS[i].get("block_size")
            ),
        })
    CURRENT_LINK_OFFSETS = updated
    return get_link_offsets()


def reset_link_offsets() -> list[dict]:
    global CURRENT_LINK_OFFSETS
    CURRENT_LINK_OFFSETS = copy.deepcopy(DEFAULT_LINK_OFFSETS)
    return get_link_offsets()


_rebuild_runtime_dh()
