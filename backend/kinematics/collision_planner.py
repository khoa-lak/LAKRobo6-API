"""
Rebuilt 3D Collision Detection & Collision-Free Path Planner for LAKRobo6 6-DOF Robot Arm.

Features:
- Uses forward.compute_robot_chain() so skeleton matches robot.js & FK/IK to 0.00 mm.
- Supports STL voxel sub-boxes, primitive Box AABBs, primitive Cylinders, and floor plane.
- Exact clearance calculation (mm) and per-link collision diagnostics for 3D red highlighting.
- Bidirectional RRT-Connect + Overhead Arc Bias + Greedy Shortcut Smoothing + Joint-Travel Pruning.
"""
import math
import random
import time
import numpy as np
from .forward import compute_robot_chain

LINK_NAMES = (
    "Part 0 (Đế)",
    "Part 1 (Vai J1)",
    "Part 2 (Cánh tay trên J2)",
    "Part 3 (Khuỷu tay J3)",
    "Part 4 (Cẳng tay J4)",
    "Part 5 (Cổ tay J5)",
    "Part 6 (Mặt bích J6)",
    "TCP (Đầu công tác)",
)
DEFAULT_LINK_RADII = [36.0, 36.0, 32.0, 30.0, 28.0, 26.0, 24.0, 22.0]


def compute_skeleton_points(
    joints_deg: list[float],
    dh_table: list[dict],
    tcp_offset: list[float] | None = None,
    sim_home_offsets: list[float] | None = None,
) -> list[np.ndarray]:
    """
    Returns [P0, P1, P2, P3, P4, P5, P6, P_tcp] in Robotics Z-up (mm),
    matching frontend/js/robot.js and backend/kinematics/forward.py identically.
    """
    _, T_tcp, link_matrices = compute_robot_chain(
        joint_angles_deg=joints_deg,
        dh_table=dh_table,
        tcp_offset=tcp_offset,
        sim_home_offsets=sim_home_offsets,
    )
    pts = [m[:3, 3].copy() for m in link_matrices]
    pts.append(T_tcp[:3, 3].copy())
    return pts


def _prepare_obstacles(obstacles: list[dict]) -> list[dict]:
    """Pre-packs obstacle geometry into fast NumPy structures."""
    prepared = []
    for idx, obs in enumerate(obstacles or []):
        if obs.get("_prepared"):
            prepared.append(obs)
            continue

        obs_type = str(obs.get("type") or "stl").lower()
        name = str(obs.get("name") or f"Vật cản {idx + 1}")

        if obs_type == "obb" and obs.get("center") and obs.get("half_extents") and obs.get("axes"):
            center = np.array([float(v) for v in obs["center"][:3]], dtype=np.float64)
            half_ext = np.array([max(1.0, float(v)) for v in obs["half_extents"][:3]], dtype=np.float64)
            axes = np.array([[float(c) for c in row[:3]] for row in obs["axes"][:3]], dtype=np.float64)
            b_min = [float(v) for v in (obs.get("min") or (center - np.sum(np.abs(axes) * half_ext[:, None], axis=0)))]
            b_max = [float(v) for v in (obs.get("max") or (center + np.sum(np.abs(axes) * half_ext[:, None], axis=0)))]
            prepared.append({
                "_prepared": True,
                "name": name,
                "type": "obb",
                "center": center,
                "half_ext": half_ext,
                "axes": axes,  # rows are local X, Y, Z unit axes in Robotics world coords
                "min": b_min,
                "max": b_max,
            })
            continue

        if obs_type == "cylinder":
            center = obs.get("center") or [0.0, 0.0, 0.0]
            cx, cy = float(center[0]), float(center[1])
            radius = max(1.0, float(obs.get("radius", 30.0)))
            z_min = float(obs.get("z_min", center[2] if len(center) > 2 else 0.0))
            height = float(obs.get("height", 100.0))
            z_max = float(obs.get("z_max", z_min + height))
            prepared.append({
                "_prepared": True,
                "name": name,
                "type": "cylinder",
                "cx": cx,
                "cy": cy,
                "radius": radius,
                "z_min": z_min,
                "z_max": z_max,
                "min": [cx - radius, cy - radius, z_min],
                "max": [cx + radius, cy + radius, z_max],
            })
            continue

        b_min = [float(v) for v in (obs.get("min") or [0.0, 0.0, 0.0])]
        b_max = [float(v) for v in (obs.get("max") or [0.0, 0.0, 0.0])]
        sub_boxes = obs.get("sub_boxes")
        if sub_boxes and isinstance(sub_boxes, list) and len(sub_boxes) > 0:
            boxes = sub_boxes
        else:
            boxes = [{"min": b_min, "max": b_max}]

        bmin_arr = np.array([[float(b["min"][0]), float(b["min"][1]), float(b["min"][2])] for b in boxes], dtype=np.float64)
        bmax_arr = np.array([[float(b["max"][0]), float(b["max"][1]), float(b["max"][2])] for b in boxes], dtype=np.float64)
        prepared.append({
            "_prepared": True,
            "name": name,
            "type": obs_type,
            "min": b_min,
            "max": b_max,
            "_bmin_arr": bmin_arr,
            "_bmax_arr": bmax_arr,
        })
    return prepared


def _sample_link_segments(
    pts: list[np.ndarray],
    link_radii: list[float] | None,
    default_radius: float = 32.0,
    step_mm: float = 16.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Samples points along link segments J1..TCP returning (points, radii, link_indices)."""
    sample_pts = []
    sample_radii = []
    sample_links = []

    for k in range(1, len(pts) - 1):
        p_a, p_b = pts[k], pts[k + 1]
        seg_len = float(np.linalg.norm(p_b - p_a))
        r_k = float(link_radii[k]) if (link_radii and k < len(link_radii)) else (
            DEFAULT_LINK_RADII[k] if k < len(DEFAULT_LINK_RADII) else default_radius
        )
        n_samples = max(3, int(math.ceil(seg_len / step_mm)) + 1)
        for s in range(n_samples):
            t = s / (n_samples - 1)
            sample_pts.append(p_a + t * (p_b - p_a))
            sample_radii.append(r_k)
            sample_links.append(min(k + 1, 7))  # segment k->k+1 belongs to moving link k+1 (or TCP=7)

    return (
        np.array(sample_pts, dtype=np.float64),
        np.array(sample_radii, dtype=np.float64),
        np.array(sample_links, dtype=np.int32),
    )


def _points_to_boxes_signed_dist(pts_arr: np.ndarray, bmin_arr: np.ndarray, bmax_arr: np.ndarray) -> np.ndarray:
    """
    Vectorized Euclidean distance from M points (M,3) to N AABBs (N,3).
    Returns matrix of shape (M, N); 0.0 when point is inside box.
    """
    # Distance outside box along each axis: max(bmin - p, 0, p - bmax)
    dx = np.maximum(np.maximum(bmin_arr[None, :, 0] - pts_arr[:, None, 0], 0.0), pts_arr[:, None, 0] - bmax_arr[None, :, 0])
    dy = np.maximum(np.maximum(bmin_arr[None, :, 1] - pts_arr[:, None, 1], 0.0), pts_arr[:, None, 1] - bmax_arr[None, :, 1])
    dz = np.maximum(np.maximum(bmin_arr[None, :, 2] - pts_arr[:, None, 2], 0.0), pts_arr[:, None, 2] - bmax_arr[None, :, 2])
    return np.sqrt(dx * dx + dy * dy + dz * dz)


def _points_to_cylinder_dist(pts_arr: np.ndarray, obs: dict) -> np.ndarray:
    """Euclidean distance from M points (M,3) to an upright cylinder."""
    dr = np.hypot(pts_arr[:, 0] - obs["cx"], pts_arr[:, 1] - obs["cy"]) - obs["radius"]
    dr_out = np.maximum(dr, 0.0)
    dz_out = np.maximum(np.maximum(obs["z_min"] - pts_arr[:, 2], 0.0), pts_arr[:, 2] - obs["z_max"])
    return np.hypot(dr_out, dz_out)


def _points_to_obb_dist(pts_arr: np.ndarray, obs: dict) -> np.ndarray:
    """Exact Euclidean distance from M points (M,3) to a 3D Oriented Bounding Box (OBB)."""
    rel = pts_arr - obs["center"][None, :]
    # Project onto OBB's 3 orthonormal axes (3, 3) -> local coords (M, 3)
    local = rel @ obs["axes"].T
    outside = np.maximum(np.abs(local) - obs["half_ext"][None, :], 0.0)
    return np.linalg.norm(outside, axis=1)


def _segment_to_segment_dist(a0: np.ndarray, a1: np.ndarray, b0: np.ndarray, b1: np.ndarray) -> float:
    """Exact minimum Euclidean distance between two 3D line segments [a0, a1] and [b0, b1]."""
    u = a1 - a0
    v = b1 - b0
    w = a0 - b0
    a = float(np.dot(u, u))
    b = float(np.dot(u, v))
    c = float(np.dot(v, v))
    d = float(np.dot(u, w))
    e = float(np.dot(v, w))
    D = a * c - b * b
    eps = 1e-8

    if D < eps:
        sN, sD = 0.0, 1.0
        tN, tD = e, c
    else:
        sN = (b * e - c * d)
        tN = (a * e - b * d)
        sD = D
        tD = D
        if sN < 0.0:
            sN = 0.0
            tN = e
            tD = c
        elif sN > sD:
            sN = sD
            tN = e + b
            tD = c

    if tN < 0.0:
        tN = 0.0
        if -d < 0.0:
            sN = 0.0
        elif -d > a:
            sN = sD
        else:
            sN = -d
            sD = a
    elif tN > tD:
        tN = tD
        if (-d + b) < 0.0:
            sN = 0.0
        elif (-d + b) > a:
            sN = sD
        else:
            sN = (-d + b)
            sD = a

    sc = 0.0 if abs(sN) < eps else (sN / sD if sD > eps else 0.0)
    tc = 0.0 if abs(tN) < eps else (tN / tD if tD > eps else 0.0)
    diff = w + (sc * u) - (tc * v)
    return float(np.linalg.norm(diff))


def check_configuration_collision(
    joints_deg: list[float],
    dh_table: list[dict],
    obstacles: list[dict],
    tcp_offset: list[float] | None = None,
    safety_margin_mm: float = 15.0,
    link_radii: list[float] | None = None,
    floor_z_mm: float = 5.0,
    sim_home_offsets: list[float] | None = None,
    collect_details: bool = True,
) -> dict:
    """
    Checks a single joint configuration for:
    1. Ground floor collision (all moving links + mounted tool envelope)
    2. Whole-body self-collision (non-adjacent links & mounted tool vs base/shoulder/upper-arm/elbow)
    3. Workcell obstacle collisions (OBB, Cylinder, STL voxel AABBs)
    """
    pts = compute_skeleton_points(joints_deg, dh_table, tcp_offset, sim_home_offsets)
    pts_arr, rad_arr, link_arr = _sample_link_segments(pts, link_radii)

    min_clearance = float("inf")
    colliding_links: set[int] = set()
    colliding_obstacles: set[str] = set()
    floor_collision = False
    hits: list[dict] = []

    def _get_r(idx: int) -> float:
        if link_radii and idx < len(link_radii):
            return float(link_radii[idx])
        return DEFAULT_LINK_RADII[idx] if idx < len(DEFAULT_LINK_RADII) else 28.0

    # 1. Floor check across moving joints AND mounted tool envelope (Z - effective_radius >= floor_z_mm)
    for k in range(2, len(pts)):
        link_idx = min(k, 7)
        eff_r = _get_r(link_idx) * (0.75 if link_idx == 7 else 0.45)
        clr = float(pts[k][2] - eff_r - floor_z_mm)
        if clr < min_clearance:
            min_clearance = clr
        if clr < 0.0:
            floor_collision = True
            colliding_links.add(link_idx)
            colliding_obstacles.add("Sàn máy (Z)")
            if collect_details:
                hits.append({
                    "link": link_idx,
                    "link_name": LINK_NAMES[link_idx] if link_idx < len(LINK_NAMES) else f"Link {link_idx}",
                    "obstacle": "Sàn máy (Z)",
                    "point": [round(float(v), 1) for v in pts[k]],
                    "clearance_mm": round(clr, 1),
                })

    # Also check midpoint of Tool (P6 -> P_tcp) against floor
    if len(pts) >= 8:
        p_tool_mid = 0.5 * (pts[6] + pts[7])
        tool_clr = float(p_tool_mid[2] - _get_r(7) * 0.75 - floor_z_mm)
        if tool_clr < min_clearance:
            min_clearance = tool_clr
        if tool_clr < 0.0:
            floor_collision = True
            colliding_links.add(7)
            colliding_obstacles.add("Sàn máy (Z)")
            if collect_details:
                hits.append({
                    "link": 7,
                    "link_name": LINK_NAMES[7],
                    "obstacle": "Sàn máy (Z)",
                    "point": [round(float(v), 1) for v in p_tool_mid],
                    "clearance_mm": round(tool_clr, 1),
                })

    # 1b. Whole-body self-collision check (Capsule-to-Capsule across non-adjacent links + Tool)
    # Segment k connects pts[k] -> pts[k+1] (k=0..6: 0=Base, 1=Shoulder, 2=UpperArm, 3=Elbow, 4=Forearm, 5=Wrist, 6=Tool)
    n_segs = len(pts) - 1
    seg_link_map = (0, 1, 2, 3, 4, 5, 7)
    for sa in range(0, n_segs):
        a0, a1 = pts[sa], pts[sa + 1]
        if float(np.linalg.norm(a1 - a0)) < 2.0 and sa > 0:
            continue
        la = seg_link_map[min(sa, len(seg_link_map) - 1)]
        ra = _get_r(la)
        for sb in range(sa + 2, n_segs):
            # Skip (1, 3) if Shoulder->UpperArm->Elbow is a tight mechanical hinge
            if sa == 1 and sb == 3:
                continue
            b0, b1 = pts[sb], pts[sb + 1]
            sb_len = float(np.linalg.norm(b1 - b0))
            if sb_len < 2.0:
                continue
            # When checking Mounted Tool (sb==6) against Forearm (sa==4):
            # - If sb_len <= 35 mm (no long tool mounted, only flange center offset), skip to avoid false alarm on J5/J6 wrist!
            # - Otherwise, trim past the 35 mm J6 flange collar so only the protruding tool body/tips are checked.
            if sa == 4 and sb == 6:
                if sb_len <= 35.0:
                    continue
                b0 = b0 + (35.0 / sb_len) * (b1 - b0)
            lb = seg_link_map[min(sb, len(seg_link_map) - 1)]
            rb = _get_r(lb)
            dist = _segment_to_segment_dist(a0, a1, b0, b1)
            # 0.78 factor avoids false positives on tight nested hinges while catching real physical overlap
            req_dist = 0.78 * (ra + rb)
            self_clr = dist - req_dist
            if self_clr < min_clearance:
                min_clearance = self_clr
            if self_clr < 0.0:
                colliding_links.add(la)
                colliding_links.add(lb)
                pair_label = f"Tự va chạm: {LINK_NAMES[lb]} ↔ {LINK_NAMES[la]}"
                colliding_obstacles.add(pair_label)
                if collect_details:
                    hits.append({
                        "link": lb,
                        "link_name": LINK_NAMES[lb],
                        "obstacle": pair_label,
                        "point": [round(float(v), 1) for v in 0.5 * (b0 + b1)],
                        "clearance_mm": round(self_clr, 1),
                    })

    # 2. Obstacle checks
    if obstacles:
        prepared = _prepare_obstacles(obstacles)
        for obs in prepared:
            if obs["type"] == "obb":
                dists = _points_to_obb_dist(pts_arr, obs)
                clearances = dists - rad_arr - safety_margin_mm
                idx_min = int(np.argmin(clearances))
                obs_clr = float(clearances[idx_min])
                if obs_clr < min_clearance:
                    min_clearance = obs_clr
                if obs_clr < 0.0:
                    for bi in np.where(clearances < 0.0)[0]:
                        colliding_links.add(int(link_arr[bi]))
                    colliding_obstacles.add(obs["name"])
                    if collect_details:
                        link_idx = int(link_arr[idx_min])
                        hits.append({
                            "link": link_idx,
                            "link_name": LINK_NAMES[link_idx] if link_idx < len(LINK_NAMES) else f"Link {link_idx}",
                            "obstacle": obs["name"],
                            "point": [round(float(v), 1) for v in pts_arr[idx_min]],
                            "clearance_mm": round(obs_clr, 1),
                        })
            elif obs["type"] == "cylinder":
                dists = _points_to_cylinder_dist(pts_arr, obs)
                clearances = dists - rad_arr - safety_margin_mm
                idx_min = int(np.argmin(clearances))
                obs_clr = float(clearances[idx_min])
                if obs_clr < min_clearance:
                    min_clearance = obs_clr
                if obs_clr < 0.0:
                    link_idx = int(link_arr[idx_min])
                    colliding_links.add(link_idx)
                    colliding_obstacles.add(obs["name"])
                    if collect_details:
                        hits.append({
                            "link": link_idx,
                            "link_name": LINK_NAMES[link_idx] if link_idx < len(LINK_NAMES) else f"Link {link_idx}",
                            "obstacle": obs["name"],
                            "point": [round(float(v), 1) for v in pts_arr[idx_min]],
                            "clearance_mm": round(obs_clr, 1),
                        })
            else:
                bmin = obs["min"]
                bmax = obs["max"]
                pad = float(np.max(rad_arr)) + safety_margin_mm + (5.0 if collect_details else 0.0)
                mask = (
                    (pts_arr[:, 0] >= bmin[0] - pad) & (pts_arr[:, 0] <= bmax[0] + pad) &
                    (pts_arr[:, 1] >= bmin[1] - pad) & (pts_arr[:, 1] <= bmax[1] + pad) &
                    (pts_arr[:, 2] >= bmin[2] - pad) & (pts_arr[:, 2] <= bmax[2] + pad)
                )
                if not np.any(mask):
                    # Broadphase distance lower bound for clearance readout
                    if collect_details:
                        outer_d = _points_to_boxes_signed_dist(
                            pts_arr,
                            np.array([bmin], dtype=np.float64),
                            np.array([bmax], dtype=np.float64),
                        )[:, 0] - rad_arr - safety_margin_mm
                        d_min = float(np.min(outer_d))
                        if d_min < min_clearance:
                            min_clearance = d_min
                    continue

                cand_pts = pts_arr[mask]
                cand_rads = rad_arr[mask]
                cand_links = link_arr[mask]
                dist_mat = _points_to_boxes_signed_dist(cand_pts, obs["_bmin_arr"], obs["_bmax_arr"])
                point_min_dists = np.min(dist_mat, axis=1)
                clearances = point_min_dists - cand_rads - safety_margin_mm

                idx_min = int(np.argmin(clearances))
                obs_clr = float(clearances[idx_min])
                if obs_clr < min_clearance:
                    min_clearance = obs_clr
                if obs_clr < 0.0:
                    bad_indices = np.where(clearances < 0.0)[0]
                    for bi in bad_indices[:1]:
                        pass
                    for l_idx in set(int(cand_links[bi]) for bi in bad_indices):
                        colliding_links.add(l_idx)
                    colliding_obstacles.add(obs["name"])
                    if collect_details:
                        link_idx = int(cand_links[idx_min])
                        hits.append({
                            "link": link_idx,
                            "link_name": LINK_NAMES[link_idx] if link_idx < len(LINK_NAMES) else f"Link {link_idx}",
                            "obstacle": obs["name"],
                            "point": [round(float(v), 1) for v in cand_pts[idx_min]],
                            "clearance_mm": round(obs_clr, 1),
                        })

    if not math.isfinite(min_clearance):
        min_clearance = 999.0

    return {
        "colliding": len(colliding_links) > 0,
        "min_clearance_mm": round(float(min_clearance), 1),
        "colliding_links": sorted(colliding_links),
        "colliding_obstacles": sorted(colliding_obstacles),
        "floor_collision": floor_collision,
        "hits": hits,
    }


def is_config_collision_free(
    joints_deg: list[float],
    dh_table: list[dict],
    obstacles: list[dict],
    tcp_offset: list[float] | None = None,
    link_radius_mm: float = 35.0,
    safety_margin_mm: float = 15.0,
    link_radii: list[float] | None = None,
    floor_z_mm: float = 5.0,
    sim_home_offsets: list[float] | None = None,
) -> bool:
    """Fast boolean check used inside RRT-Connect inner loop."""
    res = check_configuration_collision(
        joints_deg=joints_deg,
        dh_table=dh_table,
        obstacles=obstacles,
        tcp_offset=tcp_offset,
        safety_margin_mm=safety_margin_mm,
        link_radii=link_radii,
        floor_z_mm=floor_z_mm,
        sim_home_offsets=sim_home_offsets,
        collect_details=False,
    )
    return not res["colliding"]


def is_segment_collision_free(
    q_a: list[float],
    q_b: list[float],
    dh_table: list[dict],
    obstacles: list[dict],
    tcp_offset: list[float] | None = None,
    step_deg: float = 4.0,
    safety_margin_mm: float = 15.0,
    link_radii: list[float] | None = None,
    floor_z_mm: float = 5.0,
    sim_home_offsets: list[float] | None = None,
) -> bool:
    qa = np.array(q_a, dtype=np.float64)
    qb = np.array(q_b, dtype=np.float64)
    max_diff = float(np.max(np.abs(qb - qa)))
    steps = max(2, int(math.ceil(max_diff / step_deg)) + 1)
    for i in range(steps):
        t = i / (steps - 1)
        q = (qa + t * (qb - qa)).tolist()
        if not is_config_collision_free(
            q, dh_table, obstacles, tcp_offset,
            safety_margin_mm=safety_margin_mm,
            link_radii=link_radii,
            floor_z_mm=floor_z_mm,
            sim_home_offsets=sim_home_offsets,
        ):
            return False
    return True


def check_trajectory_collision(
    waypoints: list[dict],
    dh_table: list[dict],
    obstacles: list[dict],
    tcp_offset: list[float] | None = None,
    safety_margin_mm: float = 15.0,
    link_radii: list[float] | None = None,
    floor_z_mm: float = 5.0,
    sim_home_offsets: list[float] | None = None,
    step_deg: float = 5.0,
) -> dict:
    """Scans all motion segments in a waypoint list and returns exact colliding segments & min clearance."""
    prepared = _prepare_obstacles(obstacles)
    motion_items = [(i, wp) for i, wp in enumerate(waypoints) if isinstance(wp.get("joints"), list) and len(wp["joints"]) >= 6]
    if len(motion_items) == 0:
        return {"colliding": False, "min_clearance_mm": 999.0, "segments": [], "message": "Chưa có điểm chuyển động nào."}

    min_clearance = float("inf")
    bad_segments = []

    if len(motion_items) == 1:
        idx0, wp0 = motion_items[0]
        res = check_configuration_collision(
            wp0["joints"], dh_table, prepared, tcp_offset,
            safety_margin_mm, link_radii, floor_z_mm, sim_home_offsets
        )
        return {
            "colliding": res["colliding"],
            "min_clearance_mm": res["min_clearance_mm"],
            "segments": [{
                "from_index": idx0, "to_index": idx0,
                "colliding_links": res["colliding_links"],
                "colliding_obstacles": res["colliding_obstacles"],
                "min_clearance_mm": res["min_clearance_mm"],
                "hits": res["hits"],
            }] if res["colliding"] else [],
            "message": "Va chạm tại điểm #1!" if res["colliding"] else "Điểm #1 an toàn.",
        }

    from .trajectory import plan_move_l, plan_move_c
    from .forward import forward_kinematics

    for k in range(len(motion_items) - 1):
        idx_a, wp_a = motion_items[k]
        idx_b, wp_b = motion_items[k + 1]
        qa = np.array(wp_a["joints"][:6], dtype=np.float64)
        qb = np.array(wp_b["joints"][:6], dtype=np.float64)
        cmd_b = str(wp_b.get("type", "MoveJ")).upper()

        # Generate true joint samples matching MoveJ, MoveL, or MoveC!
        if cmd_b in ("MOVEL", "MOVEC"):
            fk_a = forward_kinematics(qa.tolist(), tcp_offset, dh_table=dh_table, sim_home_offsets=sim_home_offsets)
            fk_b = forward_kinematics(qb.tolist(), tcp_offset, dh_table=dh_table, sim_home_offsets=sim_home_offsets)
            pa = wp_a.get("cartesian") or fk_a["position"]
            oa = wp_a.get("orientation") or fk_a["orientation"]
            pb = wp_b.get("cartesian") or fk_b["position"]
            ob = wp_b.get("orientation") or fk_b["orientation"]
            cart_dist = float(np.linalg.norm([
                float(pb.get("x", 0)) - float(pa.get("x", 0)),
                float(pb.get("y", 0)) - float(pa.get("y", 0)),
                float(pb.get("z", 0)) - float(pa.get("z", 0)),
            ]))
            n_cart_steps = max(8, min(48, int(math.ceil(cart_dist / 12.0))))
            if cmd_b == "MOVEL":
                interp_pts = plan_move_l(
                    pa, oa, pb, ob, qa.tolist(),
                    steps=n_cart_steps, tcp_offset=tcp_offset,
                    dh_table=dh_table, sim_home_offsets=sim_home_offsets, use_quintic=False,
                )
            else:
                via = wp_b.get("via") or {
                    "x": 0.5 * (float(pa.get("x", 0)) + float(pb.get("x", 0))),
                    "y": 0.5 * (float(pa.get("y", 0)) + float(pb.get("y", 0))),
                    "z": 0.5 * (float(pa.get("z", 0)) + float(pb.get("z", 0))) + 40.0,
                }
                interp_pts = plan_move_c(
                    pa, oa, via, wp_b.get("via_orientation"), pb, ob, qa.tolist(),
                    steps=max(12, n_cart_steps), tcp_offset=tcp_offset,
                    dh_table=dh_table, sim_home_offsets=sim_home_offsets, use_quintic=False,
                )
            sample_qs = [pt["joint_angles"] for pt in interp_pts]
        else:
            max_diff = float(np.max(np.abs(qb - qa)))
            steps = max(2, int(math.ceil(max_diff / step_deg)) + 1)
            sample_qs = [(qa + (s / (steps - 1)) * (qb - qa)).tolist() for s in range(steps)]

        seg_min_clr = float("inf")
        seg_links: set[int] = set()
        seg_obs: set[str] = set()
        seg_hits: list[dict] = []
        hit_t = None
        n_samples = max(1, len(sample_qs))

        for s, q in enumerate(sample_qs):
            t = s / max(1, n_samples - 1)
            res = check_configuration_collision(
                q, dh_table, prepared, tcp_offset,
                safety_margin_mm, link_radii, floor_z_mm, sim_home_offsets,
                collect_details=True,
            )
            if res["min_clearance_mm"] < seg_min_clr:
                seg_min_clr = res["min_clearance_mm"]
            if res["colliding"]:
                if hit_t is None:
                    hit_t = round(t, 2)
                seg_links.update(res["colliding_links"])
                seg_obs.update(res["colliding_obstacles"])
                if len(seg_hits) < 3:
                    seg_hits.extend(res["hits"][:2])

        if seg_min_clr < min_clearance:
            min_clearance = seg_min_clr

        if seg_links:
            bad_segments.append({
                "from_index": idx_a,
                "to_index": idx_b,
                "first_hit_t": hit_t,
                "min_clearance_mm": round(float(seg_min_clr), 1),
                "colliding_links": sorted(seg_links),
                "colliding_obstacles": sorted(seg_obs),
                "hits": seg_hits[:3],
            })

    if not math.isfinite(min_clearance):
        min_clearance = 999.0

    colliding = len(bad_segments) > 0
    return {
        "colliding": colliding,
        "min_clearance_mm": round(float(min_clearance), 1),
        "segments": bad_segments,
        "message": (
            f"Phát hiện {len(bad_segments)} đoạn va chạm (khoảng hở nhỏ nhất: {min_clearance:.1f} mm)."
            if colliding
            else f"Toàn bộ quỹ đạo thông thoáng (khoảng hở nhỏ nhất: {min_clearance:.1f} mm)."
        ),
    }


def _path_joint_length(path: list[np.ndarray]) -> float:
    total = 0.0
    for i in range(len(path) - 1):
        total += float(np.linalg.norm(path[i + 1] - path[i]))
    return total


def _smooth_path(
    raw_path: list[np.ndarray],
    dh_table: list[dict],
    obstacles: list[dict],
    tcp_offset: list[float] | None,
    margin_mm: float,
    link_radii: list[float] | None,
    floor_z_mm: float,
    sim_home_offsets: list[float] | None,
) -> list[np.ndarray]:
    """Greedy shortcut pruning + randomized shortcutting for shorter, smoother MoveJ arcs."""
    if len(raw_path) <= 2:
        return raw_path

    # Pass 1: greedy forward shortcut
    smoothed = [raw_path[0]]
    cur = 0
    while cur < len(raw_path) - 1:
        nxt = len(raw_path) - 1
        while nxt > cur + 1:
            if is_segment_collision_free(
                raw_path[cur].tolist(), raw_path[nxt].tolist(),
                dh_table, obstacles, tcp_offset,
                safety_margin_mm=margin_mm, link_radii=link_radii,
                floor_z_mm=floor_z_mm, sim_home_offsets=sim_home_offsets,
            ):
                break
            nxt -= 1
        smoothed.append(raw_path[nxt])
        cur = nxt

    # Pass 2: try bridging midpoints to shorten sharp detours
    if len(smoothed) >= 3:
        for _ in range(min(40, len(smoothed) * 8)):
            if len(smoothed) <= 2:
                break
            i = random.randint(0, len(smoothed) - 3)
            j = random.randint(i + 2, len(smoothed) - 1)
            if is_segment_collision_free(
                smoothed[i].tolist(), smoothed[j].tolist(),
                dh_table, obstacles, tcp_offset,
                safety_margin_mm=margin_mm, link_radii=link_radii,
                floor_z_mm=floor_z_mm, sim_home_offsets=sim_home_offsets,
            ):
                smoothed = smoothed[: i + 1] + smoothed[j:]

    return smoothed


def _run_rrt_connect(
    qa: np.ndarray,
    qb: np.ndarray,
    limits: list[list[float]],
    dh_table: list[dict],
    obstacles: list[dict],
    tcp_offset: list[float] | None,
    margin_mm: float,
    link_radii: list[float] | None,
    max_iters: int,
    time_budget_sec: float,
    floor_z_mm: float = 5.0,
    sim_home_offsets: list[float] | None = None,
) -> list[np.ndarray] | None:
    t_start = time.monotonic()
    tree_a = [{"q": qa, "parent": -1}]
    tree_b = [{"q": qb, "parent": -1}]
    step_size = 20.0
    q_mid = 0.5 * (qa + qb)

    def nearest_idx(tree, q_target):
        arr = np.array([n["q"] for n in tree], dtype=np.float64)
        dists = np.sum((arr - q_target) ** 2, axis=1)
        return int(np.argmin(dists))

    def steer(q_from, q_to):
        diff = q_to - q_from
        d = float(np.linalg.norm(diff))
        if d <= step_size:
            return q_to
        return q_from + (diff / d) * step_size

    def extract_path(tree, idx):
        pts = []
        cur = idx
        while cur != -1:
            pts.append(tree[cur]["q"])
            cur = tree[cur]["parent"]
        pts.reverse()
        return pts

    found_path = None
    for it in range(max_iters):
        if it % 20 == 0 and (time.monotonic() - t_start) > time_budget_sec:
            break

        pick = random.random()
        if pick < 0.15:
            q_rand = qb if (it % 2 == 0) else qa
        elif pick < 0.45:
            # Overhead-arc bias around midpoint (explores lifting J2/J3 over low barriers)
            q_rand = q_mid.copy()
            q_rand[0] = np.clip(q_mid[0] + random.uniform(-120.0, 120.0), limits[0][0], limits[0][1])
            q_rand[1] = np.clip(q_mid[1] + random.uniform(-75.0, 45.0), limits[1][0], limits[1][1])
            q_rand[2] = np.clip(q_mid[2] + random.uniform(-80.0, 80.0), limits[2][0], limits[2][1])
            for j in (3, 4, 5):
                q_rand[j] = np.clip(q_mid[j] + random.uniform(-35.0, 35.0), limits[j][0], limits[j][1])
        else:
            q_rand = np.array([random.uniform(limits[j][0], limits[j][1]) for j in range(6)], dtype=np.float64)

        idx_a = nearest_idx(tree_a, q_rand)
        q_new_a = steer(tree_a[idx_a]["q"], q_rand)

        if is_segment_collision_free(
            tree_a[idx_a]["q"].tolist(), q_new_a.tolist(),
            dh_table, obstacles, tcp_offset,
            safety_margin_mm=margin_mm, link_radii=link_radii,
            floor_z_mm=floor_z_mm, sim_home_offsets=sim_home_offsets,
        ):
            new_idx_a = len(tree_a)
            tree_a.append({"q": q_new_a, "parent": idx_a})

            idx_b = nearest_idx(tree_b, q_new_a)
            q_cur_b = tree_b[idx_b]["q"]
            cur_parent_b = idx_b
            connected = False

            for _ in range(14):
                q_next_b = steer(q_cur_b, q_new_a)
                if not is_segment_collision_free(
                    q_cur_b.tolist(), q_next_b.tolist(),
                    dh_table, obstacles, tcp_offset,
                    safety_margin_mm=margin_mm, link_radii=link_radii,
                    floor_z_mm=floor_z_mm, sim_home_offsets=sim_home_offsets,
                ):
                    break
                new_idx_b = len(tree_b)
                tree_b.append({"q": q_next_b, "parent": cur_parent_b})
                cur_parent_b = new_idx_b
                q_cur_b = q_next_b
                if float(np.linalg.norm(q_cur_b - q_new_a)) < 1e-3:
                    connected = True
                    break

            if connected:
                path_a = extract_path(tree_a, new_idx_a)
                path_b = extract_path(tree_b, cur_parent_b)
                path_b.reverse()
                raw_path = path_a + path_b[1:]
                if np.allclose(raw_path[0], qb) and not np.allclose(qa, qb):
                    raw_path.reverse()
                found_path = raw_path
                break

        tree_a, tree_b = tree_b, tree_a

    if found_path is None:
        return None

    return _smooth_path(
        found_path, dh_table, obstacles, tcp_offset,
        margin_mm, link_radii, floor_z_mm, sim_home_offsets,
    )


def plan_collision_free_joint_path(
    start_q: list[float],
    goal_q: list[float],
    dh_table: list[dict],
    obstacles: list[dict],
    tcp_offset: list[float] | None = None,
    safety_margin_mm: float = 15.0,
    max_iters: int = 2000,
    link_radii: list[float] | None = None,
    time_budget_sec: float = 4.0,
    floor_z_mm: float = 5.0,
    sim_home_offsets: list[float] | None = None,
) -> dict:
    """
    Plans a collision-free joint-space path from start_q to goal_q using RRT-Connect
    with exact clearance diagnostics and shortcut smoothing.
    """
    if not obstacles:
        return {
            "success": True,
            "direct_clear": True,
            "path": [start_q, goal_q],
            "min_clearance_mm": 999.0,
            "message": "Không có vật cản.",
        }

    prepared = _prepare_obstacles(obstacles)
    endpoint_margin = min(safety_margin_mm, 3.0)

    start_chk = check_configuration_collision(
        start_q, dh_table, prepared, tcp_offset,
        safety_margin_mm=safety_margin_mm, link_radii=link_radii,
        floor_z_mm=floor_z_mm, sim_home_offsets=sim_home_offsets,
    )
    if start_chk["colliding"]:
        start_tight = check_configuration_collision(
            start_q, dh_table, prepared, tcp_offset,
            safety_margin_mm=endpoint_margin, link_radii=link_radii,
            floor_z_mm=floor_z_mm, sim_home_offsets=sim_home_offsets,
        )
        if start_tight["colliding"]:
            obs_str = ", ".join(start_tight["colliding_obstacles"])
            lnk_str = ", ".join(LINK_NAMES[i] for i in start_tight["colliding_links"] if i < len(LINK_NAMES))
            return {
                "success": False,
                "direct_clear": False,
                "path": [],
                "colliding_links": start_tight["colliding_links"],
                "colliding_obstacles": start_tight["colliding_obstacles"],
                "message": f"Điểm xuất phát đang va chạm ({lnk_str} chạm {obs_str})!",
            }

    goal_chk = check_configuration_collision(
        goal_q, dh_table, prepared, tcp_offset,
        safety_margin_mm=safety_margin_mm, link_radii=link_radii,
        floor_z_mm=floor_z_mm, sim_home_offsets=sim_home_offsets,
    )
    if goal_chk["colliding"]:
        goal_tight = check_configuration_collision(
            goal_q, dh_table, prepared, tcp_offset,
            safety_margin_mm=endpoint_margin, link_radii=link_radii,
            floor_z_mm=floor_z_mm, sim_home_offsets=sim_home_offsets,
        )
        if goal_tight["colliding"]:
            obs_str = ", ".join(goal_tight["colliding_obstacles"])
            lnk_str = ", ".join(LINK_NAMES[i] for i in goal_tight["colliding_links"] if i < len(LINK_NAMES))
            return {
                "success": False,
                "direct_clear": False,
                "path": [],
                "colliding_links": goal_tight["colliding_links"],
                "colliding_obstacles": goal_tight["colliding_obstacles"],
                "message": f"Điểm đích đang va chạm ({lnk_str} chạm {obs_str})!",
            }

    active_margin = safety_margin_mm if (not start_chk["colliding"] and not goal_chk["colliding"]) else endpoint_margin

    # Fast check: is direct MoveJ already collision-free?
    if is_segment_collision_free(
        start_q, goal_q, dh_table, prepared, tcp_offset,
        safety_margin_mm=active_margin, link_radii=link_radii,
        floor_z_mm=floor_z_mm, sim_home_offsets=sim_home_offsets,
    ):
        return {
            "success": True,
            "direct_clear": True,
            "path": [start_q, goal_q],
            "used_margin_mm": active_margin,
            "message": "Đường đi thẳng không chạm vật cản.",
        }

    limits = [
        [float(dh_table[i].get("min_deg", -180.0)), float(dh_table[i].get("max_deg", 180.0))]
        for i in range(6)
    ]

    qa = np.array(start_q, dtype=np.float64)
    qb = np.array(goal_q, dtype=np.float64)

    # Try up to 2 attempts at full margin, keep shortest valid path
    best_path = None
    best_len = float("inf")
    per_try_budget = max(1.0, time_budget_sec * 0.55)
    for _ in range(2):
        cand = _run_rrt_connect(
            qa, qb, limits, dh_table, prepared, tcp_offset,
            active_margin, link_radii, max_iters, per_try_budget,
            floor_z_mm, sim_home_offsets,
        )
        if cand is not None:
            l = _path_joint_length(cand)
            if l < best_len:
                best_len = l
                best_path = cand

    used_margin = active_margin
    if best_path is None:
        fb_margin = min(active_margin, 4.0)
        fb_radii = [max(20.0, float(r) * 0.85) for r in link_radii] if link_radii else None
        best_path = _run_rrt_connect(
            qa, qb, limits, dh_table, prepared, tcp_offset,
            fb_margin, fb_radii, max_iters, min(2.5, time_budget_sec),
            floor_z_mm, sim_home_offsets,
        )
        used_margin = fb_margin

    if best_path is None:
        return {
            "success": False,
            "direct_clear": False,
            "path": [],
            "message": "Không tìm thấy đường đi né vật cản khả thi (thử giảm lề an toàn hoặc di dời vật cản).",
        }

    rounded_path = [[round(float(v), 2) for v in q] for q in best_path]
    return {
        "success": True,
        "direct_clear": False,
        "path": rounded_path,
        "used_margin_mm": round(float(used_margin), 1),
        "joint_travel_deg": round(float(_path_joint_length(best_path)), 1),
        "message": f"Đã sinh {len(rounded_path) - 2} điểm MoveJ né vật cản an toàn (lề {used_margin:.0f} mm).",
    }
