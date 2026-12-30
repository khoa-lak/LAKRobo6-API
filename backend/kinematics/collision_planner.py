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
        raw_ignore = obs.get("ignore_links") or ()
        ignore_links = frozenset(int(x) for x in raw_ignore)
        is_workpiece = bool(obs.get("is_workpiece", False))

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
                "is_workpiece": is_workpiece,
                "ignore_links": ignore_links,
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
                "is_workpiece": is_workpiece,
                "ignore_links": ignore_links,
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
            "is_workpiece": is_workpiece,
            "ignore_links": ignore_links,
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
            ignore_links = obs.get("ignore_links")
            if ignore_links:
                keep_mask = np.array([int(l) not in ignore_links for l in link_arr], dtype=bool)
                if not np.any(keep_mask):
                    continue
                o_pts = pts_arr[keep_mask]
                o_rads = rad_arr[keep_mask]
                o_links = link_arr[keep_mask]
            else:
                o_pts, o_rads, o_links = pts_arr, rad_arr, link_arr

            if obs["type"] == "obb":
                dists = _points_to_obb_dist(o_pts, obs)
                clearances = dists - o_rads - safety_margin_mm
                idx_min = int(np.argmin(clearances))
                obs_clr = float(clearances[idx_min])
                if obs_clr < min_clearance:
                    min_clearance = obs_clr
                if obs_clr < 0.0:
                    for bi in np.where(clearances < 0.0)[0]:
                        colliding_links.add(int(o_links[bi]))
                    colliding_obstacles.add(obs["name"])
                    if collect_details:
                        link_idx = int(o_links[idx_min])
                        hits.append({
                            "link": link_idx,
                            "link_name": LINK_NAMES[link_idx] if link_idx < len(LINK_NAMES) else f"Link {link_idx}",
                            "obstacle": obs["name"],
                            "point": [round(float(v), 1) for v in o_pts[idx_min]],
                            "clearance_mm": round(obs_clr, 1),
                        })
            elif obs["type"] == "cylinder":
                dists = _points_to_cylinder_dist(o_pts, obs)
                clearances = dists - o_rads - safety_margin_mm
                idx_min = int(np.argmin(clearances))
                obs_clr = float(clearances[idx_min])
                if obs_clr < min_clearance:
                    min_clearance = obs_clr
                if obs_clr < 0.0:
                    for bi in np.where(clearances < 0.0)[0]:
                        colliding_links.add(int(o_links[bi]))
                    colliding_obstacles.add(obs["name"])
                    if collect_details:
                        link_idx = int(o_links[idx_min])
                        hits.append({
                            "link": link_idx,
                            "link_name": LINK_NAMES[link_idx] if link_idx < len(LINK_NAMES) else f"Link {link_idx}",
                            "obstacle": obs["name"],
                            "point": [round(float(v), 1) for v in o_pts[idx_min]],
                            "clearance_mm": round(obs_clr, 1),
                        })
            else:
                bmin = obs["min"]
                bmax = obs["max"]
                pad = float(np.max(o_rads)) + safety_margin_mm + (5.0 if collect_details else 0.0)
                mask = (
                    (o_pts[:, 0] >= bmin[0] - pad) & (o_pts[:, 0] <= bmax[0] + pad) &
                    (o_pts[:, 1] >= bmin[1] - pad) & (o_pts[:, 1] <= bmax[1] + pad) &
                    (o_pts[:, 2] >= bmin[2] - pad) & (o_pts[:, 2] <= bmax[2] + pad)
                )
                if not np.any(mask):
                    # Broadphase distance lower bound for clearance readout
                    if collect_details:
                        outer_d = _points_to_boxes_signed_dist(
                            o_pts,
                            np.array([bmin], dtype=np.float64),
                            np.array([bmax], dtype=np.float64),
                        )[:, 0] - o_rads - safety_margin_mm
                        d_min = float(np.min(outer_d))
                        if d_min < min_clearance:
                            min_clearance = d_min
                    continue

                cand_pts = o_pts[mask]
                cand_rads = o_rads[mask]
                cand_links = o_links[mask]
                dist_mat = _points_to_boxes_signed_dist(cand_pts, obs["_bmin_arr"], obs["_bmax_arr"])
                point_min_dists = np.min(dist_mat, axis=1)
                clearances = point_min_dists - cand_rads - safety_margin_mm

                idx_min = int(np.argmin(clearances))
                obs_clr = float(clearances[idx_min])
                if obs_clr < min_clearance:
                    min_clearance = obs_clr
                if obs_clr < 0.0:
                    bad_indices = np.where(clearances < 0.0)[0]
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


def _shift_prepared_obs_xy_z(obs: dict, new_center: np.ndarray) -> dict:
    """Returns a shallow-copied prepared obstacle centered at new_center (for placed workpiece)."""
    bmin = np.array(obs["min"], dtype=np.float64)
    bmax = np.array(obs["max"], dtype=np.float64)
    cur_center = 0.5 * (bmin + bmax)
    delta = new_center - cur_center
    shifted = dict(obs)
    shifted["min"] = (bmin + delta).tolist()
    shifted["max"] = (bmax + delta).tolist()
    if obs["type"] == "obb":
        shifted["center"] = obs["center"] + delta
    elif obs["type"] == "cylinder":
        shifted["cx"] = float(obs["cx"] + delta[0])
        shifted["cy"] = float(obs["cy"] + delta[1])
        shifted["z_min"] = float(obs["z_min"] + delta[2])
        shifted["z_max"] = float(obs["z_max"] + delta[2])
    else:
        shifted["_bmin_arr"] = obs["_bmin_arr"] + delta
        shifted["_bmax_arr"] = obs["_bmax_arr"] + delta
    return shifted


def _with_ignore_links(obs: dict, ignore_links: frozenset[int]) -> dict:
    if not ignore_links:
        return obs
    cloned = dict(obs)
    cloned["ignore_links"] = frozenset(obs.get("ignore_links") or ()) | ignore_links
    return cloned


def _obs_distance_to_point(obs: dict, pt: np.ndarray) -> float:
    bmin = np.array(obs["min"], dtype=np.float64)
    bmax = np.array(obs["max"], dtype=np.float64)
    clamped = np.clip(pt, bmin, bmax)
    return float(np.linalg.norm(pt - clamped))


def _is_close_event(wp: dict) -> bool:
    t = str(wp.get("type", "")).upper()
    if t == "GRIPPER":
        st = str(wp.get("state", "")).upper()
        if st == "CLOSE":
            return True
        if st == "OPEN":
            return False
        if wp.get("gripper_mm") is not None:
            return float(wp["gripper_mm"]) <= 20.0
    if t in ("IO", "TOOL", "TOOL_IO"):
        val = wp.get("value", 0)
        return bool(int(val)) if str(val).lstrip("-").isdigit() else bool(val)
    return False


def _is_open_event(wp: dict) -> bool:
    t = str(wp.get("type", "")).upper()
    if t == "GRIPPER":
        st = str(wp.get("state", "")).upper()
        if st == "OPEN":
            return True
        if st == "CLOSE":
            return False
        if wp.get("gripper_mm") is not None:
            return float(wp["gripper_mm"]) > 20.0
    if t in ("IO", "TOOL", "TOOL_IO"):
        val = wp.get("value", 0)
        return not (bool(int(val)) if str(val).lstrip("-").isdigit() else bool(val))
    return False


def compute_workpiece_segment_states(
    waypoints: list[dict],
    workpieces: list[dict] | None,
    dh_table: list[dict],
    tcp_offset: list[float] | None = None,
    sim_home_offsets: list[float] | None = None,
    grip_radius_mm: float = 130.0,
) -> dict:
    """
    Tracks each workpiece's resting position and pick/place ownership across motion segments.
    Returns:
      {
        "motion_items": [(wp_idx, wp_dict), ...],
        "segment_states": [
          {
            "from_index": idx_a, "to_index": idx_b,
            "resting_obs": [prepared_obs...],
            "approach_obs_names": set[str],  # TCP (link 7) allowed at end of segment (t >= 0.6)
            "depart_obs_names": set[str],    # TCP (link 7) allowed at start of segment (t <= 0.4)
          }, ...
        ]
      }
    """
    motion_items = [(i, wp) for i, wp in enumerate(waypoints) if isinstance(wp.get("joints"), list) and len(wp["joints"]) >= 6]
    if not workpieces:
        return {"motion_items": motion_items, "segment_states": []}

    from .forward import forward_kinematics

    wp_states = [
        {"obs": _prepare_obstacles([dict(w, is_workpiece=True)])[0], "held": False}
        for w in workpieces
    ]

    def _tcp_pos(q):
        fk = forward_kinematics(q[:6], tcp_offset, dh_table=dh_table, sim_home_offsets=sim_home_offsets)
        p = fk["position"]
        return np.array([float(p["x"]), float(p["y"]), float(p["z"])], dtype=np.float64)

    def _events_between(start_idx: int, end_idx: int):
        closes, opens = False, False
        for j in range(start_idx + 1, end_idx):
            if _is_close_event(waypoints[j]):
                closes = True
            elif _is_open_event(waypoints[j]):
                opens = True
        return closes, opens

    def _nearest_resting(pt: np.ndarray):
        best_i, best_d = -1, grip_radius_mm
        for wi, st in enumerate(wp_states):
            if st["held"]:
                continue
            d = _obs_distance_to_point(st["obs"], pt)
            if d <= best_d:
                best_d = d
                best_i = wi
        return best_i

    seg_states = []
    for k in range(len(motion_items) - 1):
        idx_a, wp_a = motion_items[k]
        idx_b, wp_b = motion_items[k + 1]
        depart_names: set[str] = set()

        # Apply pick/place events BETWEEN idx_a and idx_b — they execute physically AT idx_a BEFORE moving to idx_b!
        has_close, has_open = _events_between(idx_a, idx_b)
        if has_close or has_open:
            pt_a = _tcp_pos(wp_a["joints"])
            if has_close:
                pick_i = _nearest_resting(pt_a)
                if pick_i >= 0:
                    wp_states[pick_i]["held"] = True
            if has_open:
                for st in wp_states:
                    if st["held"]:
                        st["held"] = False
                        st["obs"] = _shift_prepared_obs_xy_z(st["obs"], pt_a)
                        depart_names.add(st["obs"]["name"])

        # Check if idx_b is followed immediately by a CLOSE (pick approach)
        next_end = motion_items[k + 2][0] if (k + 2) < len(motion_items) else len(waypoints)
        b_has_close, _ = _events_between(idx_b, next_end)
        approach_names: set[str] = set()
        if b_has_close:
            pt_b = _tcp_pos(wp_b["joints"])
            pick_b = _nearest_resting(pt_b)
            if pick_b >= 0:
                approach_names.add(wp_states[pick_b]["obs"]["name"])

        resting_obs = [st["obs"] for st in wp_states if not st["held"]]
        seg_states.append({
            "from_index": idx_a,
            "to_index": idx_b,
            "resting_obs": resting_obs,
            "approach_obs_names": approach_names,
            "depart_obs_names": depart_names,
        })

    return {"motion_items": motion_items, "segment_states": seg_states}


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
    workpieces: list[dict] | None = None,
) -> dict:
    """Scans all motion segments in a waypoint list (including pick/place state-aware workpieces)."""
    prepared = _prepare_obstacles(obstacles)
    wp_info = compute_workpiece_segment_states(
        waypoints, workpieces, dh_table, tcp_offset, sim_home_offsets
    )
    motion_items = wp_info["motion_items"]
    seg_wp_states = wp_info["segment_states"]
    if len(motion_items) == 0:
        return {"colliding": False, "min_clearance_mm": 999.0, "segments": [], "message": "Chưa có điểm chuyển động nào."}

    min_clearance = float("inf")
    bad_segments = []

    if len(motion_items) == 1:
        idx0, wp0 = motion_items[0]
        single_obs = list(prepared)
        if workpieces:
            single_obs.extend(_prepare_obstacles([dict(w, is_workpiece=True) for w in workpieces]))
        res = check_configuration_collision(
            wp0["joints"], dh_table, single_obs, tcp_offset,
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
        wp_state = seg_wp_states[k] if k < len(seg_wp_states) else None
        qa = np.array(wp_a["joints"][:6], dtype=np.float64)
        qb = np.array(wp_b["joints"][:6], dtype=np.float64)
        cmd_b = str(wp_b.get("type", "MoveJ")).upper()
        is_in_place = float(np.max(np.abs(qb - qa))) < 2.0

        # Generate true joint samples matching MoveJ, MoveL, or MoveC!
        if is_in_place:
            sample_qs = [qa.tolist()]
        elif cmd_b in ("MOVEL", "MOVEC"):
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
            if wp_state and wp_state["resting_obs"]:
                sample_obs = list(prepared)
                tcp_z = None
                for ro in wp_state["resting_obs"]:
                    is_approach = t >= 0.80 and ro["name"] in wp_state["approach_obs_names"]
                    is_depart = t <= 0.22 and ro["name"] in wp_state["depart_obs_names"]
                    is_target_wp = (ro["name"] in wp_state["approach_obs_names"]) or (ro["name"] in wp_state["depart_obs_names"])
                    if is_in_place and is_target_wp:
                        # Tool is already sitting right on this workpiece just to grip/release it in place!
                        allow_tcp = True
                    elif is_approach or is_depart:
                        if tcp_z is None:
                            tcp_z = float(forward_kinematics(q, tcp_offset, dh_table=dh_table, sim_home_offsets=sim_home_offsets)["position"]["z"])
                        # Allow TCP when approaching from above or lifting away from release/pick point (never horizontal side-grazing)
                        obs_mid_z = 0.5 * (float(ro["min"][2]) + float(ro["max"][2]))
                        allow_tcp = tcp_z >= (obs_mid_z - 10.0)
                    else:
                        allow_tcp = False
                    sample_obs.append(_with_ignore_links(ro, frozenset([7])) if allow_tcp else ro)
            else:
                sample_obs = prepared

            res = check_configuration_collision(
                q, dh_table, sample_obs, tcp_offset,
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


def _plan_overhead_arch_path(
    start_q: list[float],
    goal_q: list[float],
    dh_table: list[dict],
    prepared_obstacles: list[dict],
    tcp_offset: list[float] | None,
    margin_mm: float,
    link_radii: list[float] | None,
    floor_z_mm: float,
    sim_home_offsets: list[float] | None,
) -> tuple[list[list[float]], str, float] | None:
    """
    Tries clean industrial pick-and-place overhead / top-down detour trajectories
    BEFORE falling back to random RRT-Connect:
      A. Top-down approach: start -> above_goal -> goal
      B. Lift-up first:     start -> above_start -> goal
      C. Full U-arch:       start -> above_start -> above_goal -> goal
      D. Midpoint arch:     start -> above_mid -> goal
    """
    if not prepared_obstacles:
        return None
    from .forward import forward_kinematics_raw
    from .inverse import solve_numerical_ik

    pos_s, rot_s, _ = forward_kinematics_raw(start_q, tcp_offset, dh_table, sim_home_offsets)
    pos_g, rot_g, _ = forward_kinematics_raw(goal_q, tcp_offset, dh_table, sim_home_offsets)

    tool_r = float(link_radii[7]) if (link_radii and len(link_radii) > 7) else DEFAULT_LINK_RADII[7]
    obs_max_z = max(float(o["max"][2]) for o in prepared_obstacles)
    min_clear_z = obs_max_z + margin_mm + tool_r + 10.0
    z_candidates = [
        max(min_clear_z + 25.0, float(pos_s[2]) + 45.0, float(pos_g[2]) + 45.0),
        max(min_clear_z + 5.0, float(pos_s[2]) + 25.0, float(pos_g[2]) + 25.0),
        max(min_clear_z + 55.0, float(pos_s[2]) + 75.0, float(pos_g[2]) + 75.0),
        max(min_clear_z + 95.0, float(pos_s[2]) + 110.0, float(pos_g[2]) + 110.0),
        max(min_clear_z + 140.0, float(pos_s[2]) + 150.0, float(pos_g[2]) + 150.0),
    ]
    # Deduplicate while preserving order, keep above both endpoints
    seen_z: list[float] = []
    min_req_z = max(float(pos_s[2]), float(pos_g[2])) + 10.0
    for z in z_candidates:
        zf = round(float(z), 1)
        if zf < min_req_z:
            continue
        if any(abs(zf - sz) < 10.0 for sz in seen_z):
            continue
        seen_z.append(zf)

    def _try_ik(target_pos: np.ndarray, target_rot: np.ndarray, seed_q: list[float]):
        for t_rot in (0.05, 0.25):
            ok, q_sol = solve_numerical_ik(
                target_pos, target_rot, seed_q,
                tcp_offset=tcp_offset, max_iters=60, tol_pos=1.5, tol_rot=t_rot,
                dh_table=dh_table, sim_home_offsets=sim_home_offsets, respect_limits=True,
            )
            if ok and is_config_collision_free(
                q_sol, dh_table, prepared_obstacles, tcp_offset,
                safety_margin_mm=margin_mm, link_radii=link_radii,
                floor_z_mm=floor_z_mm, sim_home_offsets=sim_home_offsets,
            ):
                return q_sol
        return None

    def _seg_ok(qa: list[float], qb: list[float]) -> bool:
        return is_segment_collision_free(
            qa, qb, dh_table, prepared_obstacles, tcp_offset,
            safety_margin_mm=margin_mm, link_radii=link_radii,
            floor_z_mm=floor_z_mm, sim_home_offsets=sim_home_offsets,
        )

    mid_xy = 0.5 * (pos_s + pos_g)
    obs_label = ", ".join(sorted({str(o["name"]) for o in prepared_obstacles}))

    for z_safe in seen_z:
        p_above_g = np.array([pos_g[0], pos_g[1], z_safe], dtype=np.float64)
        p_above_s = np.array([pos_s[0], pos_s[1], z_safe], dtype=np.float64)
        p_above_m = np.array([mid_xy[0], mid_xy[1], z_safe], dtype=np.float64)

        q_above_g = _try_ik(p_above_g, rot_g, goal_q)
        q_above_s = _try_ik(p_above_s, rot_s, start_q)

        # Shape A: Go straight above goal and drop top-down!
        if q_above_g is not None and _seg_ok(start_q, q_above_g) and _seg_ok(q_above_g, goal_q):
            return (
                [start_q, q_above_g, goal_q],
                f"Đã đề xuất quỹ đạo đi từ trên xuống điểm đích (Z≈{z_safe:.0f} mm) né {obs_label}.",
                z_safe,
            )

        # Shape B: Lift straight up above start then move to goal!
        if q_above_s is not None and _seg_ok(start_q, q_above_s) and _seg_ok(q_above_s, goal_q):
            return (
                [start_q, q_above_s, goal_q],
                f"Đã đề xuất quỹ đạo nhấc lên cao trước (Z≈{z_safe:.0f} mm) rồi đi qua né {obs_label}.",
                z_safe,
            )

        # Shape C: Full industrial U-arch (lift up -> travel overhead -> descend top-down!)
        if q_above_s is not None and q_above_g is not None:
            if _seg_ok(start_q, q_above_s) and _seg_ok(q_above_s, q_above_g) and _seg_ok(q_above_g, goal_q):
                return (
                    [start_q, q_above_s, q_above_g, goal_q],
                    f"Đã đề xuất quỹ đạo vòng qua trên cao (nhấc lên → bay qua → hạ từ trên xuống, Z≈{z_safe:.0f} mm) né {obs_label}.",
                    z_safe,
                )

        # Shape D: Single high midpoint arch over the object
        q_above_m = _try_ik(p_above_m, rot_s, start_q) or _try_ik(p_above_m, rot_g, goal_q)
        if q_above_m is not None and _seg_ok(start_q, q_above_m) and _seg_ok(q_above_m, goal_q):
            return (
                [start_q, q_above_m, goal_q],
                f"Đã đề xuất quỹ đạo vòng cao qua phía trên vật thể (Z≈{z_safe:.0f} mm) né {obs_label}.",
                z_safe,
            )

    return None


def _sample_path_preview_points(
    joint_path: list[list[float]],
    dh_table: list[dict],
    tcp_offset: list[float] | None,
    sim_home_offsets: list[float] | None,
    steps_per_seg: int = 12,
) -> tuple[list[list[float]], float, list[list[float]]]:
    """Returns (dense_xyz_preview_points, max_z_mm, via_xyz_points) in Robotics Z-up (mm)."""
    from .forward import forward_kinematics_raw
    preview: list[list[float]] = []
    via_pts: list[list[float]] = []
    max_z = -1e9
    for idx in range(len(joint_path) - 1):
        qa = np.array(joint_path[idx], dtype=np.float64)
        qb = np.array(joint_path[idx + 1], dtype=np.float64)
        for s in range(steps_per_seg + (1 if idx == len(joint_path) - 2 else 0)):
            u = s / float(steps_per_seg)
            q = (qa + u * (qb - qa)).tolist()
            p, _, _ = forward_kinematics_raw(q, tcp_offset, dh_table, sim_home_offsets)
            xyz = [round(float(p[0]), 1), round(float(p[1]), 1), round(float(p[2]), 1)]
            preview.append(xyz)
            if xyz[2] > max_z:
                max_z = xyz[2]
    for k in range(1, len(joint_path) - 1):
        p, _, _ = forward_kinematics_raw(joint_path[k], tcp_offset, dh_table, sim_home_offsets)
        via_pts.append([round(float(p[0]), 1), round(float(p[1]), 1), round(float(p[2]), 1)])
    return preview, round(float(max_z if max_z > -1e8 else 0.0), 1), via_pts


def _estimate_path_min_clearance(
    joint_path: list[list[float]],
    dh_table: list[dict],
    prepared_obstacles: list[dict],
    tcp_offset: list[float] | None,
    margin_mm: float,
    link_radii: list[float] | None,
    floor_z_mm: float,
    sim_home_offsets: list[float] | None,
) -> float:
    min_clr = float("inf")
    for idx in range(len(joint_path) - 1):
        qa = np.array(joint_path[idx], dtype=np.float64)
        qb = np.array(joint_path[idx + 1], dtype=np.float64)
        for s in range(7):
            q = (qa + (s / 6.0) * (qb - qa)).tolist()
            res = check_configuration_collision(
                q, dh_table, prepared_obstacles, tcp_offset,
                safety_margin_mm=margin_mm, link_radii=link_radii,
                floor_z_mm=floor_z_mm, sim_home_offsets=sim_home_offsets,
                collect_details=False,
            )
            if res["min_clearance_mm"] < min_clr:
                min_clr = res["min_clearance_mm"]
    return round(float(min_clr if math.isfinite(min_clr) else 0.0), 1)


def plan_avoidance_alternatives(
    start_q: list[float],
    goal_q: list[float],
    dh_table: list[dict],
    obstacles: list[dict],
    tcp_offset: list[float] | None = None,
    safety_margin_mm: float = 15.0,
    max_iters: int = 1200,
    link_radii: list[float] | None = None,
    time_budget_sec: float = 2.0,
    floor_z_mm: float = 5.0,
    sim_home_offsets: list[float] | None = None,
    force_alternatives: bool = False,
) -> dict:
    """
    Generates MULTIPLE ranked, verified collision-free detour strategies so the user can
    hover each option to preview its 3D trajectory and click to choose the preferred one.
    """
    if not obstacles:
        return {"success": True, "direct_clear": True, "alternatives": [], "message": "Không có vật cản."}

    # In-place / zero-motion (tool already sitting at the object just to grip/release!)
    if max(abs(float(goal_q[i]) - float(start_q[i])) for i in range(6)) < 2.0:
        return {
            "success": True,
            "direct_clear": True,
            "in_place": True,
            "alternatives": [],
            "message": "Tool đã nằm ngay tại vị trí thao tác — không cần sinh đường né.",
        }

    prepared = _prepare_obstacles(obstacles)
    endpoint_margin = min(safety_margin_mm, 3.0)
    start_chk = check_configuration_collision(
        start_q, dh_table, prepared, tcp_offset,
        safety_margin_mm=safety_margin_mm, link_radii=link_radii,
        floor_z_mm=floor_z_mm, sim_home_offsets=sim_home_offsets,
    )
    goal_chk = check_configuration_collision(
        goal_q, dh_table, prepared, tcp_offset,
        safety_margin_mm=safety_margin_mm, link_radii=link_radii,
        floor_z_mm=floor_z_mm, sim_home_offsets=sim_home_offsets,
    )
    if start_chk["colliding"]:
        st_tight = check_configuration_collision(
            start_q, dh_table, prepared, tcp_offset,
            safety_margin_mm=endpoint_margin, link_radii=link_radii,
            floor_z_mm=floor_z_mm, sim_home_offsets=sim_home_offsets,
        )
        if st_tight["colliding"]:
            obs_str = ", ".join(st_tight["colliding_obstacles"])
            lnk_str = ", ".join(LINK_NAMES[i] for i in st_tight["colliding_links"] if i < len(LINK_NAMES))
            return {
                "success": False, "direct_clear": False, "alternatives": [],
                "message": f"Điểm xuất phát đang va chạm ({lnk_str} chạm {obs_str})!",
            }
    if goal_chk["colliding"]:
        gt_tight = check_configuration_collision(
            goal_q, dh_table, prepared, tcp_offset,
            safety_margin_mm=endpoint_margin, link_radii=link_radii,
            floor_z_mm=floor_z_mm, sim_home_offsets=sim_home_offsets,
        )
        if gt_tight["colliding"]:
            obs_str = ", ".join(gt_tight["colliding_obstacles"])
            lnk_str = ", ".join(LINK_NAMES[i] for i in gt_tight["colliding_links"] if i < len(LINK_NAMES))
            return {
                "success": False, "direct_clear": False, "alternatives": [],
                "message": f"Điểm đích đang va chạm ({lnk_str} chạm {obs_str})!",
            }

    active_margin = safety_margin_mm if (not start_chk["colliding"] and not goal_chk["colliding"]) else endpoint_margin

    if not force_alternatives and is_segment_collision_free(
        start_q, goal_q, dh_table, prepared, tcp_offset,
        safety_margin_mm=active_margin, link_radii=link_radii,
        floor_z_mm=floor_z_mm, sim_home_offsets=sim_home_offsets,
    ):
        return {
            "success": True, "direct_clear": True, "alternatives": [],
            "message": "Đường đi thẳng hiện tại không chạm vật cản.",
        }

    from .forward import forward_kinematics_raw
    from .inverse import solve_numerical_ik

    pos_s, rot_s, _ = forward_kinematics_raw(start_q, tcp_offset, dh_table, sim_home_offsets)
    pos_g, rot_g, _ = forward_kinematics_raw(goal_q, tcp_offset, dh_table, sim_home_offsets)
    tool_r = float(link_radii[7]) if (link_radii and len(link_radii) > 7) else DEFAULT_LINK_RADII[7]
    obs_max_z = max(float(o["max"][2]) for o in prepared)
    min_clear_z = obs_max_z + active_margin + tool_r + 10.0

    def _try_ik(target_pos: np.ndarray, target_rot: np.ndarray, seed_q: list[float]):
        for t_rot in (0.05, 0.25):
            ok, q_sol = solve_numerical_ik(
                target_pos, target_rot, seed_q,
                tcp_offset=tcp_offset, max_iters=60, tol_pos=1.5, tol_rot=t_rot,
                dh_table=dh_table, sim_home_offsets=sim_home_offsets, respect_limits=True,
            )
            if ok and is_config_collision_free(
                q_sol, dh_table, prepared, tcp_offset,
                safety_margin_mm=active_margin, link_radii=link_radii,
                floor_z_mm=floor_z_mm, sim_home_offsets=sim_home_offsets,
            ):
                return q_sol
        return None

    def _seg_ok(qa_q: list[float], qb_q: list[float]) -> bool:
        return is_segment_collision_free(
            qa_q, qb_q, dh_table, prepared, tcp_offset,
            safety_margin_mm=active_margin, link_radii=link_radii,
            floor_z_mm=floor_z_mm, sim_home_offsets=sim_home_offsets,
        )

    alternatives: list[dict] = []
    seen_ids: set[str] = set()

    def _add_candidate(cid: str, title: str, badge: str, strategy: str, desc: str, jpath: list[list[float]]):
        if cid in seen_ids or len(jpath) < 3:
            return
        # Deduplicate near-identical intermediate paths
        rounded = [[round(float(v), 2) for v in pt] for pt in jpath]
        travel = round(_path_joint_length([np.array(p, dtype=np.float64) for p in rounded]), 1)
        preview, max_z, via_xyz = _sample_path_preview_points(rounded, dh_table, tcp_offset, sim_home_offsets)
        clr = _estimate_path_min_clearance(
            rounded, dh_table, prepared, tcp_offset, active_margin, link_radii, floor_z_mm, sim_home_offsets
        )
        seen_ids.add(cid)
        alternatives.append({
            "id": cid,
            "title": title,
            "badge": badge,
            "strategy": strategy,
            "description": desc,
            "extra_points": len(rounded) - 2,
            "joint_travel_deg": travel,
            "max_z_mm": max_z,
            "min_clearance_mm": clr,
            "path": rounded,
            "preview_points": preview,
            "via_points": via_xyz,
        })

    # --- Overhead / Top-Down candidates across safe Z levels ---
    z_levels = []
    min_req_z = max(float(pos_s[2]), float(pos_g[2])) + 10.0
    for z in (
        max(min_clear_z + 25.0, float(pos_s[2]) + 45.0, float(pos_g[2]) + 45.0),
        max(min_clear_z + 5.0, float(pos_s[2]) + 25.0, float(pos_g[2]) + 25.0),
        max(min_clear_z + 55.0, float(pos_s[2]) + 75.0, float(pos_g[2]) + 75.0),
        max(min_clear_z + 95.0, float(pos_s[2]) + 110.0, float(pos_g[2]) + 110.0),
    ):
        zf = round(float(z), 1)
        if zf >= min_req_z and all(abs(zf - sz) >= 12.0 for sz in z_levels):
            z_levels.append(zf)

    mid_xy = 0.5 * (pos_s + pos_g)
    for z_safe in z_levels:
        p_ab_g = np.array([pos_g[0], pos_g[1], z_safe], dtype=np.float64)
        p_ab_s = np.array([pos_s[0], pos_s[1], z_safe], dtype=np.float64)
        p_ab_m = np.array([mid_xy[0], mid_xy[1], z_safe], dtype=np.float64)

        q_ab_g = _try_ik(p_ab_g, rot_g, goal_q) if ("overhead_top_down" not in seen_ids or "overhead_u_arch" not in seen_ids) else None
        q_ab_s = _try_ik(p_ab_s, rot_s, start_q) if ("overhead_lift_first" not in seen_ids or "overhead_u_arch" not in seen_ids) else None

        if "overhead_u_arch" not in seen_ids and q_ab_s is not None and q_ab_g is not None:
            if _seg_ok(start_q, q_ab_s) and _seg_ok(q_ab_s, q_ab_g) and _seg_ok(q_ab_g, goal_q):
                _add_candidate(
                    "overhead_u_arch",
                    "⌒ Vòm chữ U (Nhấc → Bay qua → Hạ)",
                    "Chuẩn gắp–thả",
                    "overhead_top_down",
                    f"Nhấc thẳng lên Z≈{z_safe:.0f} mm, bay qua trên object rồi hạ thẳng từ trên xuống.",
                    [start_q, q_ab_s, q_ab_g, goal_q],
                )
        if "overhead_top_down" not in seen_ids and q_ab_g is not None:
            if _seg_ok(start_q, q_ab_g) and _seg_ok(q_ab_g, goal_q):
                _add_candidate(
                    "overhead_top_down",
                    "⬇ Tiếp cận từ trên xuống điểm đích",
                    "Ít điểm",
                    "overhead_top_down",
                    f"Đi lên phía trên điểm đích (Z≈{z_safe:.0f} mm) rồi hạ thẳng xuống.",
                    [start_q, q_ab_g, goal_q],
                )
        if "overhead_lift_first" not in seen_ids and q_ab_s is not None:
            if _seg_ok(start_q, q_ab_s) and _seg_ok(q_ab_s, goal_q):
                _add_candidate(
                    "overhead_lift_first",
                    "⬆ Nhấc thẳng lên trước rồi qua",
                    "Ít điểm",
                    "overhead_top_down",
                    f"Nhấc thẳng lên Z≈{z_safe:.0f} mm trước khi sang điểm đích.",
                    [start_q, q_ab_s, goal_q],
                )
        if "overhead_mid_arch" not in seen_ids:
            q_ab_m = _try_ik(p_ab_m, rot_s, start_q) or _try_ik(p_ab_m, rot_g, goal_q)
            if q_ab_m is not None and _seg_ok(start_q, q_ab_m) and _seg_ok(q_ab_m, goal_q):
                _add_candidate(
                    "overhead_mid_arch",
                    "⤢ Vòng cao qua giữa vật thể",
                    "Mượt",
                    "overhead_top_down",
                    f"Vòng qua đỉnh Z≈{z_safe:.0f} mm phía trên vật thể rồi tới đích.",
                    [start_q, q_ab_m, goal_q],
                )

    # --- Side-bypass Left / Right candidates in XY ---
    vec_xy = np.array([pos_g[0] - pos_s[0], pos_g[1] - pos_s[1]], dtype=np.float64)
    norm_xy = float(np.linalg.norm(vec_xy))
    if norm_xy > 15.0:
        perp = np.array([-vec_xy[1] / norm_xy, vec_xy[0] / norm_xy], dtype=np.float64)
        base_z = float(0.5 * (pos_s[2] + pos_g[2]))
        for sign, cid, title in ((1.0, "side_left_bypass", "↩ Vòng ngang bên trái"), (-1.0, "side_right_bypass", "↪ Vòng ngang bên phải")):
            for off in (85.0, 125.0, 165.0):
                p_side = np.array([mid_xy[0] + sign * perp[0] * off, mid_xy[1] + sign * perp[1] * off, base_z], dtype=np.float64)
                q_side = _try_ik(p_side, rot_s, start_q) or _try_ik(p_side, rot_g, goal_q)
                if q_side is not None and _seg_ok(start_q, q_side) and _seg_ok(q_side, goal_q):
                    _add_candidate(
                        cid,
                        title,
                        "Né ngang",
                        "side_bypass",
                        f"Vòng ngang sang {'trái' if sign > 0 else 'phải'} {off:.0f} mm giữ nguyên cao độ Z≈{base_z:.0f} mm.",
                        [start_q, q_side, goal_q],
                    )
                    break

    # --- RRT-Connect free joint-space fallback / extra option ---
    limits = [
        [float(dh_table[i].get("min_deg", -180.0)), float(dh_table[i].get("max_deg", 180.0))]
        for i in range(6)
    ]
    rrt_path = _run_rrt_connect(
        np.array(start_q, dtype=np.float64),
        np.array(goal_q, dtype=np.float64),
        limits, dh_table, prepared, tcp_offset,
        active_margin, link_radii, max_iters, min(1.8, time_budget_sec),
        floor_z_mm, sim_home_offsets,
    )
    if rrt_path is not None:
        _add_candidate(
            "rrt_connect",
            "🧭 Đường né tự do (RRT-Connect)",
            "Tối ưu khớp",
            "rrt",
            f"Tìm đường né 6 trục tự do trong không gian khớp (lề {active_margin:.0f} mm).",
            [p.tolist() for p in rrt_path],
        )

    if not alternatives:
        return {
            "success": False,
            "direct_clear": False,
            "alternatives": [],
            "message": "Không tìm được phương án né an toàn khả thi (thử giảm lề an toàn hoặc dời vật thể).",
        }

    return {
        "success": True,
        "direct_clear": False,
        "alternatives": alternatives,
        "used_margin_mm": active_margin,
        "message": f"Tìm được {len(alternatives)} phương án né an toàn. Di chuột để xem trước trên 3D, bấm để chọn.",
    }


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
            "strategy": "direct",
            "path": [start_q, goal_q],
            "used_margin_mm": active_margin,
            "message": "Đường đi thẳng không chạm vật cản.",
        }

    # Priority 1: Clean industrial overhead / top-down arch (lift up -> go over -> descend from above)
    overhead = _plan_overhead_arch_path(
        start_q, goal_q, dh_table, prepared, tcp_offset,
        active_margin, link_radii, floor_z_mm, sim_home_offsets,
    )
    if overhead is not None:
        ov_path, ov_msg, ov_z = overhead
        rounded_ov = [[round(float(v), 2) for v in pt] for pt in ov_path]
        return {
            "success": True,
            "direct_clear": False,
            "strategy": "overhead_top_down",
            "overhead_z_mm": ov_z,
            "path": rounded_ov,
            "used_margin_mm": active_margin,
            "message": ov_msg,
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
