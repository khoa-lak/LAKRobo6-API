"""
Post-Processor and G-code / STM32F103VET6 Stream Exporter for LAKRobo6 Robot System.
Matches LAKRobo6_STM32F103VET6_Firmware (72 MHz Cortex-M3, Protocol v2):
- Native commands: G21, G90, G91, M17, M18, M112, M999, M114, M115, M400, G28, G4 P<ms>,
  G0 J1=.. J2=.. J3=.. J4=.. J5=.. J6=.. F<pct>, $MJ,j1..j6,speed, $DWELL,<ms>, $CFG,...
- Since STM32F103VET6 has no hardware FPU or on-chip Cartesian IK (G1/G2), MoveL and MoveC are
  discretized on the PC using the active DH table & TCP offset into joint-space G0 / $MJ steps.
"""
import math
import time
import json
import hashlib
import threading
from collections import OrderedDict
from ..kinematics import dh_lakrobo6
from ..kinematics.forward import forward_kinematics
from ..kinematics.trajectory import plan_move_l, plan_move_c, plan_full_program

_STREAM_CACHE_LOCK = threading.Lock()
_STM32_STREAM_CACHE: OrderedDict[str, tuple[list[str], list[int]]] = OrderedDict()


def _map_joints(joints: list[float], apply_hw_sign: bool, hw_signs: list[float] | None) -> list[float]:
    q = [float(joints[i]) if i < len(joints) else 0.0 for i in range(6)]
    if not apply_hw_sign:
        return q
    signs = hw_signs if (hw_signs and len(hw_signs) >= 6) else dh_lakrobo6.get_app_to_hw_sign()
    return [q[i] * float(signs[i]) for i in range(6)]


def export_to_gcode(
    waypoints: list[dict],
    speed: float = 100.0,
    program_name: str = "LAKROBO6_JOB",
    apply_hw_sign: bool = False,
    hw_signs: list[float] | None = None
) -> str:
    timestamp = time.strftime("%Y-%m-%d %H:%M:%S")
    coord_note = "HARDWARE SIGNS APPLIED" if apply_hw_sign else "APP/SIM JOINT COORDINATES"
    safe_default_speed = max(5.0, float(speed))
    dh_table = dh_lakrobo6.get_dh_table_deg()
    sim_off = dh_lakrobo6.get_sim_home_offsets()

    lines = [
        "; ==========================================",
        f"; Program: {program_name}.gcode",
        "; Generated for LAKRobo6 6-DOF Robot",
        f"; Date: {timestamp}",
        "; Target: STM32F103VET6 (72 MHz, Protocol v2, USB CDC / UART)",
        f"; Sign Convention: {coord_note}",
        "; ==========================================",
        "G21          ; Units: millimeters / degrees",
        "G90          ; Absolute positioning mode",
        "M17          ; Enable all 6 stepper motors",
        ""
    ]

    prev_joints: list[float] | None = None
    prev_cart: dict | None = None
    prev_ori: dict | None = None

    for idx, wp in enumerate(waypoints):
        cmd_type = str(wp.get("type", "MoveJ")).upper()
        comment = wp.get("comment") or wp.get("note") or ""
        comment_suffix = f" ({comment})" if comment else ""
        f_rate = max(5.0, float(wp.get("speed", safe_default_speed) or safe_default_speed))

        if cmd_type == "MOVEJ":
            raw_q = wp.get("joints", [0, 0, 0, 0, 0, 0])[:6]
            q = _map_joints(raw_q, apply_hw_sign, hw_signs)
            lines.append(f"; Step {idx+1}: MoveJ{comment_suffix}")
            lines.append(f"G0 J1={q[0]:.2f} J2={q[1]:.2f} J3={q[2]:.2f} J4={q[3]:.2f} J5={q[4]:.2f} J6={q[5]:.2f} F{f_rate:.0f}")
            prev_joints = list(raw_q)
            fk = forward_kinematics(prev_joints, dh_table=dh_table, sim_home_offsets=sim_off)
            prev_cart = wp.get("cartesian") or fk["position"]
            prev_ori = wp.get("orientation") or fk["orientation"]

        elif cmd_type in ("MOVEL", "MOVEC"):
            raw_q = wp.get("joints", [0, 0, 0, 0, 0, 0])[:6]
            fk_end = forward_kinematics(raw_q, dh_table=dh_table, sim_home_offsets=sim_off)
            p = wp.get("cartesian") or fk_end["position"]
            o = wp.get("orientation") or fk_end["orientation"]

            if cmd_type == "MOVEL":
                lines.append(
                    f"; Step {idx+1}: MoveL -> X{p.get('x',0):.2f} Y{p.get('y',0):.2f} Z{p.get('z',0):.2f} "
                    f"R{o.get('roll',0):.1f} P{o.get('pitch',0):.1f} Yw{o.get('yaw',0):.1f}{comment_suffix}"
                )
            else:
                via = wp.get("via", {"x": 0, "y": 0, "z": 0})
                lines.append(
                    f"; Step {idx+1}: MoveC Arc (Via X{via.get('x',0):.1f} Y{via.get('y',0):.1f} Z{via.get('z',0):.1f}) "
                    f"-> X{p.get('x',0):.2f} Y{p.get('y',0):.2f} Z{p.get('z',0):.2f}{comment_suffix}"
                )

            if prev_joints is not None and prev_cart is not None and prev_ori is not None:
                dist = math.hypot(
                    float(p.get("x", 0)) - float(prev_cart.get("x", 0)),
                    float(p.get("y", 0)) - float(prev_cart.get("y", 0)),
                    float(p.get("z", 0)) - float(prev_cart.get("z", 0)),
                )
                n_steps = max(4, min(28, int(math.ceil(dist / 15.0))))
                if cmd_type == "MOVEL":
                    pts = plan_move_l(
                        prev_cart, prev_ori, p, o, prev_joints,
                        steps=n_steps, dh_table=dh_table, sim_home_offsets=sim_off, use_quintic=False,
                    )
                else:
                    via_pt = wp.get("via") or {
                        "x": 0.5 * (float(prev_cart.get("x", 0)) + float(p.get("x", 0))),
                        "y": 0.5 * (float(prev_cart.get("y", 0)) + float(p.get("y", 0))),
                        "z": 0.5 * (float(prev_cart.get("z", 0)) + float(p.get("z", 0))) + 40.0,
                    }
                    pts = plan_move_c(
                        prev_cart, prev_ori, via_pt, wp.get("via_orientation"), p, o, prev_joints,
                        steps=max(8, n_steps), dh_table=dh_table, sim_home_offsets=sim_off, use_quintic=False,
                    )
                for pt in pts[1:]:
                    sq = _map_joints(pt["joint_angles"], apply_hw_sign, hw_signs)
                    lines.append(
                        f"G0 J1={sq[0]:.2f} J2={sq[1]:.2f} J3={sq[2]:.2f} J4={sq[3]:.2f} J5={sq[4]:.2f} J6={sq[5]:.2f} F{f_rate:.0f}"
                    )
                prev_joints = list(pts[-1]["joint_angles"]) if pts else list(raw_q)
            else:
                q = _map_joints(raw_q, apply_hw_sign, hw_signs)
                lines.append(f"G0 J1={q[0]:.2f} J2={q[1]:.2f} J3={q[2]:.2f} J4={q[3]:.2f} J5={q[4]:.2f} J6={q[5]:.2f} F{f_rate:.0f}")
                prev_joints = list(raw_q)

            prev_cart = p
            prev_ori = o

        elif cmd_type == "GRIPPER":
            state = str(wp.get("state", "OPEN")).upper()
            default_mm = 0.0 if state == "CLOSE" else 60.0
            width_mm = max(0.0, min(300.0, float(wp.get("width_mm", default_mm) if wp.get("width_mm") is not None else default_mm)))
            dwell_ms = max(0, int(wp.get("dwell_ms", 350) if wp.get("dwell_ms") is not None else 350))
            lines.append(f"; Step {idx+1}: Servo S3003 Gripper PE12 ({state}: {width_mm:.1f} mm, wait {dwell_ms} ms){comment_suffix}")
            lines.append(f"$GRIP,{width_mm:.1f},{dwell_ms}")

        elif cmd_type == "SETIO":
            state = str(wp.get("state", "OPEN")).upper()
            pin = int(wp.get("pin", 1) or 1)
            val = 1 if state == "CLOSE" or wp.get("value") == 1 else 0
            lines.append(f"; Step {idx+1}: Digital IO (Pin {pin} = {val}){comment_suffix}")
            lines.append(f"$IO,{pin},{val}")

        elif cmd_type == "WAIT":
            delay_ms = max(0, int(wp.get("delay_ms", 500) or 0))
            lines.append(f"; Step {idx+1}: Dwell{comment_suffix}")
            lines.append(f"G4 P{delay_ms} ; Dwell for {delay_ms}ms")

    lines.extend([
        "",
        "; End of Program",
        "M2           ; Program Stop",
        "; =========================================="
    ])

    return "\n".join(lines)


def export_to_stm32_stream(
    waypoints: list[dict],
    apply_hw_sign: bool = True,
    hw_signs: list[float] | None = None,
    tcp_offset: list[float] | None = None,
    discretize_cartesian: bool = True,
) -> tuple[list[str], list[int]]:
    """
    Converts waypoints into STM32 command lines AND returns parallel `wp_indices` mapping each command
    back to its originating waypoint index (for real-time UI highlight & 3D synchronization).
    When `discretize_cartesian=True`, MoveL and MoveC are solved into smooth joint sub-steps using the
    App's exact DH table & TCP offset so hardware motion matches 3D simulation 1:1.
    """
    dh_table = dh_lakrobo6.get_dh_table_deg()
    sim_off = dh_lakrobo6.get_sim_home_offsets()
    eff_signs = hw_signs if (hw_signs and len(hw_signs) >= 6) else dh_lakrobo6.get_app_to_hw_sign()

    cache_raw = json.dumps(
        (waypoints, bool(apply_hw_sign), eff_signs, tcp_offset, bool(discretize_cartesian), dh_table, sim_off),
        sort_keys=True, separators=(",", ":"), ensure_ascii=False
    )
    cache_key = hashlib.sha1(cache_raw.encode("utf-8")).hexdigest()
    with _STREAM_CACHE_LOCK:
        cached_pair = _STM32_STREAM_CACHE.get(cache_key)
        if cached_pair is not None:
            _STM32_STREAM_CACHE.move_to_end(cache_key)
            return list(cached_pair[0]), list(cached_pair[1])

    commands = ["M17"]
    wp_indices = [-1]

    # Reuse the cached 24-step program plan already solved by the 3D preview (`plan_full_program`)
    # so even the VERY FIRST click on "Chạy Thực Tế" starts in < 1 ms with zero duplicate IK solving!
    seg_by_to_idx: dict[int, dict] = {}
    if discretize_cartesian:
        planned = plan_full_program(
            waypoints=waypoints,
            steps_per_segment=24,
            tcp_offset=tcp_offset,
            dh_table=dh_table,
            sim_home_offsets=sim_off,
            use_quintic=False,
        )
        for seg in planned.get("segments", []):
            seg_by_to_idx[int(seg["to_index"])] = seg

    for idx, wp in enumerate(waypoints):
        cmd_type = str(wp.get("type", "MoveJ")).upper()
        speed = max(1.0, float(wp.get("speed", 100) or 100))

        if cmd_type == "MOVEJ":
            raw_q = wp.get("joints", [0, 0, 0, 0, 0, 0])[:6]
            q = _map_joints(raw_q, apply_hw_sign, eff_signs)
            commands.append(f"$MJ,{q[0]:.2f},{q[1]:.2f},{q[2]:.2f},{q[3]:.2f},{q[4]:.2f},{q[5]:.2f},{speed:.0f}")
            wp_indices.append(idx)

        elif cmd_type in ("MOVEL", "MOVEC"):
            raw_q = wp.get("joints", [0, 0, 0, 0, 0, 0])[:6]
            seg = seg_by_to_idx.get(idx)
            pts = seg.get("points") if seg else None
            if discretize_cartesian and isinstance(pts, list) and len(pts) >= 2:
                p_start = pts[0]["cartesian"]
                p_end = pts[-1]["cartesian"]
                dist = math.hypot(
                    float(p_end.get("x", 0)) - float(p_start.get("x", 0)),
                    float(p_end.get("y", 0)) - float(p_start.get("y", 0)),
                    float(p_end.get("z", 0)) - float(p_start.get("z", 0)),
                )
                target_sub = max(4, min(len(pts) - 1, int(math.ceil(dist / 15.0)) if cmd_type == "MOVEL" else max(10, int(math.ceil(dist / 12.0)))))
                total_pts = len(pts) - 1
                chosen_indices = sorted({max(1, round(k * total_pts / target_sub)) for k in range(1, target_sub + 1)})
                for pi in chosen_indices:
                    sub_q = _map_joints(pts[pi]["joint_angles"], apply_hw_sign, eff_signs)
                    commands.append(
                        f"$MJ,{sub_q[0]:.2f},{sub_q[1]:.2f},{sub_q[2]:.2f},{sub_q[3]:.2f},{sub_q[4]:.2f},{sub_q[5]:.2f},{speed:.0f}"
                    )
                    wp_indices.append(idx)
            else:
                q = _map_joints(raw_q, apply_hw_sign, eff_signs)
                commands.append(f"$MJ,{q[0]:.2f},{q[1]:.2f},{q[2]:.2f},{q[3]:.2f},{q[4]:.2f},{q[5]:.2f},{speed:.0f}")
                wp_indices.append(idx)

        elif cmd_type == "GRIPPER":
            state = str(wp.get("state", "OPEN")).upper()
            default_mm = 0.0 if state == "CLOSE" else 60.0
            width_mm = max(0.0, min(300.0, float(wp.get("width_mm", default_mm) if wp.get("width_mm") is not None else default_mm)))
            dwell_ms = max(0, int(wp.get("dwell_ms", 350) if wp.get("dwell_ms") is not None else 350))
            commands.append(f"$GRIP,{width_mm:.1f},{dwell_ms}")
            wp_indices.append(idx)

        elif cmd_type == "SETIO":
            pin = int(wp.get("pin", 1) or 1)
            val = 1 if str(wp.get("state", "OPEN")).upper() == "CLOSE" or wp.get("value") == 1 else 0
            commands.append(f"$IO,{pin},{val}")
            wp_indices.append(idx)

        elif cmd_type == "WAIT":
            ms = max(0, int(wp.get("delay_ms", 500) or 0))
            commands.append(f"G4 P{ms}")
            wp_indices.append(idx)

    with _STREAM_CACHE_LOCK:
        _STM32_STREAM_CACHE[cache_key] = (list(commands), list(wp_indices))
        if len(_STM32_STREAM_CACHE) > 32:
            _STM32_STREAM_CACHE.popitem(last=False)
    return commands, wp_indices
