"""
Post-Processor and G-code Exporter for LAKRobo6 Robot System.
"""
import time
from ..kinematics.dh_lakrobo6 import APP_TO_HW_SIGN


def _map_joints(joints: list[float], apply_hw_sign: bool, hw_signs: list[float] | None) -> list[float]:
    q = [float(joints[i]) if i < len(joints) else 0.0 for i in range(6)]
    if not apply_hw_sign:
        return q
    signs = hw_signs if (hw_signs and len(hw_signs) >= 6) else APP_TO_HW_SIGN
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
        cmd_type = wp.get("type", "MoveJ").upper()
        comment = wp.get("comment", "")
        f_rate = max(1.0, float(wp.get("speed", safe_default_speed) or safe_default_speed))

        if cmd_type == "MOVEJ":
            q = _map_joints(wp.get("joints", []), apply_hw_sign, hw_signs)
            lines.append(f"; Step {idx+1}: MoveJ {comment}")
            lines.append(f"G0 J1={q[0]:.2f} J2={q[1]:.2f} J3={q[2]:.2f} J4={q[3]:.2f} J5={q[4]:.2f} J6={q[5]:.2f} F{f_rate:.0f}")

        elif cmd_type == "MOVEL":
            p = wp.get("cartesian", {"x": 0, "y": 0, "z": 0})
            o = wp.get("orientation", {"roll": 0, "pitch": 0, "yaw": 0})
            lines.append(f"; Step {idx+1}: MoveL {comment}")
            lines.append(f"G1 X{p.get('x',0):.2f} Y{p.get('y',0):.2f} Z{p.get('z',0):.2f} A{o.get('roll',0):.2f} B{o.get('pitch',0):.2f} C{o.get('yaw',0):.2f} F{f_rate:.0f}")

        elif cmd_type == "MOVEC":
            p = wp.get("cartesian", {"x": 0, "y": 0, "z": 0})
            via = wp.get("via", {"x": 0, "y": 0, "z": 0})
            lines.append(f"; Step {idx+1}: MoveC Arc {comment}")
            lines.append(f"G2 X{p.get('x',0):.2f} Y{p.get('y',0):.2f} Z{p.get('z',0):.2f} I{via.get('x',0):.2f} J{via.get('y',0):.2f} K{via.get('z',0):.2f} F{f_rate:.0f}")

        elif cmd_type in ("GRIPPER", "SETIO"):
            state = wp.get("state", "OPEN")
            pin = int(wp.get("pin", 1))
            lines.append(f"; Step {idx+1}: Gripper / IO {state}")
            if state == "CLOSE":
                lines.append(f"M3 S1000 ; Gripper Clamped (IO Pin {pin}=1)")
            else:
                lines.append(f"M5 ; Gripper Released (IO Pin {pin}=0)")

        elif cmd_type == "WAIT":
            delay_ms = max(0, int(wp.get("delay_ms", 500)))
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
    hw_signs: list[float] | None = None
) -> list[str]:
    commands = ["M17"]  # Always enable stepper motors at start of trajectory
    for wp in waypoints:
        cmd_type = wp.get("type", "MoveJ").upper()
        speed = max(1.0, float(wp.get("speed", 100) or 100))

        if cmd_type == "MOVEJ":
            q = _map_joints(wp.get("joints", []), apply_hw_sign, hw_signs)
            commands.append(f"$MJ,{q[0]:.2f},{q[1]:.2f},{q[2]:.2f},{q[3]:.2f},{q[4]:.2f},{q[5]:.2f},{speed:.0f}")
        elif cmd_type == "MOVEL":
            p = wp.get("cartesian", {"x": 0, "y": 0, "z": 0})
            o = wp.get("orientation", {"roll": 0, "pitch": 0, "yaw": 0})
            commands.append(f"$ML,{p.get('x',0):.2f},{p.get('y',0):.2f},{p.get('z',0):.2f},{o.get('roll',0):.2f},{o.get('pitch',0):.2f},{o.get('yaw',0):.2f},{speed:.0f}")
        elif cmd_type in ("GRIPPER", "SETIO"):
            pin = int(wp.get("pin", 1))
            val = 1 if wp.get("state") == "CLOSE" or wp.get("value") == 1 else 0
            commands.append(f"$IO,{pin},{val}")
        elif cmd_type == "WAIT":
            ms = max(0, int(wp.get("delay_ms", 500)))
            commands.append(f"$DWELL,{ms}")
    return commands
