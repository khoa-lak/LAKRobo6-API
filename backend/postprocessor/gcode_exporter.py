"""
Post-Processor and G-code / STM32 Stream Exporter for LAKRobo6 Robot System.
Supports MoveJ, MoveL, MoveC (with dense joint-space discretization option so STM32 stepper firmware
executes true straight lines and circular arcs matching the 3D model's DH & TCP).
"""
import math
import time
from ..kinematics import dh_lakrobo6
from ..kinematics.forward import forward_kinematics
from ..kinematics.trajectory import plan_move_l, plan_move_c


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
    safe_default_speed = max(1.0, float(speed))
    lines = [
        "; ==========================================",
        f"; Program: {program_name}.gcode",
        "; Generated for LAKRobo6 6-DOF Robot",
        f"; Date: {timestamp}",
        "; Target: STM32F407VET6 (USB / SD Card)",
        f"; Sign Convention: {coord_note}",
        "; ==========================================",
        "G21          ; Set units to millimeters",
        "G90          ; Absolute positioning mode",
        f"F{safe_default_speed:.0f}       ; Default feedrate (% speed)",
        "M17          ; Enable all stepper motors",
        ""
    ]

    for idx, wp in enumerate(waypoints):
        cmd_type = str(wp.get("type", "MoveJ")).upper()
        comment = wp.get("comment") or wp.get("note") or ""
        comment_suffix = f" ({comment})" if comment else ""
        f_rate = max(1.0, float(wp.get("speed", safe_default_speed) or safe_default_speed))

        if cmd_type == "MOVEJ":
            q = _map_joints(wp.get("joints", []), apply_hw_sign, hw_signs)
            lines.append(f"; Step {idx+1}: MoveJ{comment_suffix}")
            lines.append(f"G0 J1={q[0]:.2f} J2={q[1]:.2f} J3={q[2]:.2f} J4={q[3]:.2f} J5={q[4]:.2f} J6={q[5]:.2f} F{f_rate:.0f}")

        elif cmd_type == "MOVEL":
            p = wp.get("cartesian", {"x": 0, "y": 0, "z": 0})
            o = wp.get("orientation", {"roll": 0, "pitch": 0, "yaw": 0})
            lines.append(f"; Step {idx+1}: MoveL{comment_suffix}")
            lines.append(f"G1 X{p.get('x',0):.2f} Y{p.get('y',0):.2f} Z{p.get('z',0):.2f} A{o.get('roll',0):.2f} B{o.get('pitch',0):.2f} C{o.get('yaw',0):.2f} F{f_rate:.0f}")

        elif cmd_type == "MOVEC":
            p = wp.get("cartesian", {"x": 0, "y": 0, "z": 0})
            via = wp.get("via", {"x": 0, "y": 0, "z": 0})
            o = wp.get("orientation", {"roll": 0, "pitch": 0, "yaw": 0})
            lines.append(f"; Step {idx+1}: MoveC 3-Point Arc{comment_suffix}")
            lines.append(
                f"G2 X{p.get('x',0):.2f} Y{p.get('y',0):.2f} Z{p.get('z',0):.2f} "
                f"I{via.get('x',0):.2f} J{via.get('y',0):.2f} K{via.get('z',0):.2f} "
                f"A{o.get('roll',0):.2f} B{o.get('pitch',0):.2f} C{o.get('yaw',0):.2f} F{f_rate:.0f}"
            )

        elif cmd_type in ("GRIPPER", "SETIO"):
            state = str(wp.get("state", "OPEN")).upper()
            pin = int(wp.get("pin", 1) or 1)
            lines.append(f"; Step {idx+1}: Gripper / IO {state} (Pin {pin}){comment_suffix}")
            if state == "CLOSE":
                lines.append(f"M3 S1000 P{pin} ; Gripper Clamped (IO Pin {pin}=1)")
            else:
                lines.append(f"M5 P{pin} ; Gripper Released (IO Pin {pin}=0)")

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
    commands = ["M17"]
    wp_indices = [-1]
    dh_table = dh_lakrobo6.get_dh_table_deg()
    sim_off = dh_lakrobo6.get_sim_home_offsets()

    prev_joints: list[float] | None = None
    prev_cart: dict | None = None
    prev_ori: dict | None = None

    for idx, wp in enumerate(waypoints):
        cmd_type = str(wp.get("type", "MoveJ")).upper()
        speed = max(1.0, float(wp.get("speed", 100) or 100))

        if cmd_type == "MOVEJ":
            raw_q = wp.get("joints", [0, 0, 0, 0, 0, 0])[:6]
            q = _map_joints(raw_q, apply_hw_sign, hw_signs)
            commands.append(f"$MJ,{q[0]:.2f},{q[1]:.2f},{q[2]:.2f},{q[3]:.2f},{q[4]:.2f},{q[5]:.2f},{speed:.0f}")
            wp_indices.append(idx)
            prev_joints = list(raw_q)
            fk = forward_kinematics(prev_joints, tcp_offset, dh_table=dh_table, sim_home_offsets=sim_off)
            prev_cart = wp.get("cartesian") or fk["position"]
            prev_ori = wp.get("orientation") or fk["orientation"]

        elif cmd_type in ("MOVEL", "MOVEC"):
            raw_q = wp.get("joints", [0, 0, 0, 0, 0, 0])[:6]
            fk_end = forward_kinematics(raw_q, tcp_offset, dh_table=dh_table, sim_home_offsets=sim_off)
            p_end = wp.get("cartesian") or fk_end["position"]
            o_end = wp.get("orientation") or fk_end["orientation"]

            if discretize_cartesian and prev_joints is not None and prev_cart is not None and prev_ori is not None:
                dist = math.hypot(
                    float(p_end.get("x", 0)) - float(prev_cart.get("x", 0)),
                    float(p_end.get("y", 0)) - float(prev_cart.get("y", 0)),
                    float(p_end.get("z", 0)) - float(prev_cart.get("z", 0)),
                )
                n_steps = max(4, min(30, int(math.ceil(dist / 15.0))))
                if cmd_type == "MOVEL":
                    pts = plan_move_l(
                        prev_cart, prev_ori, p_end, o_end, prev_joints,
                        steps=n_steps, tcp_offset=tcp_offset,
                        dh_table=dh_table, sim_home_offsets=sim_off, use_quintic=False,
                    )
                else:
                    via = wp.get("via") or {
                        "x": 0.5 * (float(prev_cart.get("x", 0)) + float(p_end.get("x", 0))),
                        "y": 0.5 * (float(prev_cart.get("y", 0)) + float(p_end.get("y", 0))),
                        "z": 0.5 * (float(prev_cart.get("z", 0)) + float(p_end.get("z", 0))) + 40.0,
                    }
                    pts = plan_move_c(
                        prev_cart, prev_ori, via, wp.get("via_orientation"), p_end, o_end, prev_joints,
                        steps=max(8, n_steps), tcp_offset=tcp_offset,
                        dh_table=dh_table, sim_home_offsets=sim_off, use_quintic=False,
                    )
                for pt in pts[1:]:
                    sub_q = _map_joints(pt["joint_angles"], apply_hw_sign, hw_signs)
                    commands.append(
                        f"$MJ,{sub_q[0]:.2f},{sub_q[1]:.2f},{sub_q[2]:.2f},{sub_q[3]:.2f},{sub_q[4]:.2f},{sub_q[5]:.2f},{speed:.0f}"
                    )
                    wp_indices.append(idx)
                prev_joints = list(pts[-1]["joint_angles"]) if pts else list(raw_q)
            else:
                q = _map_joints(raw_q, apply_hw_sign, hw_signs)
                commands.append(f"$MJ,{q[0]:.2f},{q[1]:.2f},{q[2]:.2f},{q[3]:.2f},{q[4]:.2f},{q[5]:.2f},{speed:.0f}")
                wp_indices.append(idx)
                prev_joints = list(raw_q)

            prev_cart = p_end
            prev_ori = o_end

        elif cmd_type in ("GRIPPER", "SETIO"):
            pin = int(wp.get("pin", 1) or 1)
            val = 1 if str(wp.get("state", "OPEN")).upper() == "CLOSE" or wp.get("value") == 1 else 0
            commands.append(f"$IO,{pin},{val}")
            wp_indices.append(idx)

        elif cmd_type == "WAIT":
            ms = max(0, int(wp.get("delay_ms", 500) or 0))
            commands.append(f"$DWELL,{ms}")
            wp_indices.append(idx)

    return commands, wp_indices
