"""
FastAPI Server & WebSocket Hub for LAKRobo6 3D OLP Studio.
Supports Multi-Model Robot Arm Library (saving/loading complete robot mechanisms:
7 link STL files + DH table + per-link origin/rotation offsets + TCP offset).
Located inside LAKRobo6-API/backend/
"""
import os
import re
import sys
import json
import time
import shutil
import base64
import asyncio
import threading
import unicodedata
from contextlib import asynccontextmanager
from pathlib import Path
from fastapi import FastAPI, WebSocket, WebSocketDisconnect, Request, Response, HTTPException
from fastapi.staticfiles import StaticFiles
from fastapi.responses import FileResponse, JSONResponse
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel

from .kinematics import dh_lakrobo6
from .kinematics.dh_lakrobo6 import (
    DEFAULT_DH_TABLE_DEG,
    DEFAULT_LINK_OFFSETS,
    ROBOT_ARCHITECTURES,
    get_dh_table_deg,
    set_dh_table_deg,
    reset_dh_table_deg,
    get_link_offsets,
    set_link_offsets,
    reset_link_offsets,
    get_sim_home_offsets,
    set_sim_home_offsets,
    get_app_to_hw_sign,
    set_app_to_hw_sign,
    validate_joint_limits,
)
from .kinematics.forward import forward_kinematics
from .kinematics.inverse import inverse_kinematics
from .kinematics.trajectory import plan_move_j, plan_move_l, plan_move_c, plan_full_program
from .kinematics.collision_planner import (
    plan_collision_free_joint_path,
    plan_avoidance_alternatives,
    check_configuration_collision,
    check_trajectory_collision,
)
from .communication.serial_manager import serial_manager
from .postprocessor.gcode_exporter import export_to_gcode, export_to_stm32_stream

MAX_STL_BYTES = 100 * 1024 * 1024  # 100 MB safety cap
SAFE_MODEL_ID_RE = re.compile(r"^[a-zA-Z0-9_\-]+$")
runtime_lock = threading.RLock()
server_loop = None


@asynccontextmanager
async def lifespan(_app: FastAPI):
    global server_loop
    server_loop = asyncio.get_running_loop()
    yield


app = FastAPI(title="LAKRobo6 3D OLP Studio", version="3.2.0", lifespan=lifespan)

app.add_middleware(
    CORSMiddleware,
    allow_origin_regex=r"^https?://(127\.0\.0\.1|localhost)(:\d+)?$",
    allow_credentials=False,
    allow_methods=["*"],
    allow_headers=["*"],
)


@app.middleware("http")
async def disable_static_cache(request: Request, call_next):
    response = await call_next(request)
    if request.url.path == "/" or request.url.path.endswith((".html", ".js", ".css")):
        response.headers["Cache-Control"] = "no-store, no-cache, must-revalidate, max-age=0"
        response.headers["Pragma"] = "no-cache"
    return response

# ----------------- Persistent Multi-Model Robot Storage ----------------- #
def _resolve_resource_dir() -> Path:
    """Read-only bundled assets directory (works in dev and PyInstaller frozen mode)."""
    if getattr(sys, "frozen", False) and hasattr(sys, "_MEIPASS"):
        return Path(sys._MEIPASS)
    return Path(__file__).resolve().parent.parent


def _resolve_user_data_dir(resource_dir: Path) -> Path:
    """
    Writable persistent user data directory:
    - Env override: LAKROBO6_DATA_DIR
    - Portable frozen mode: <exe_dir>/user_data when <exe_dir>/portable.flag exists
    - Installed frozen mode: %APPDATA%/LAKRobo6/user_data (safe even under Program Files)
    - Dev mode: <repo_root>/user_data
    """
    env_dir = os.environ.get("LAKROBO6_DATA_DIR", "").strip()
    if env_dir:
        return Path(env_dir)

    if getattr(sys, "frozen", False):
        exe_dir = Path(sys.executable).resolve().parent
        if (exe_dir / "portable.flag").exists():
            return exe_dir / "user_data"
        appdata = os.environ.get("APPDATA")
        if appdata:
            return Path(appdata) / "LAKRobo6" / "user_data"
        return Path.home() / ".lakrobo6" / "user_data"

    return resource_dir / "user_data"


def _seed_default_user_data(resource_dir: Path, user_data_dir: Path):
    """On first launch of a frozen build, copy bundled default models/settings if absent."""
    if not getattr(sys, "frozen", False):
        return
    seed_dir = resource_dir / "default_user_data"
    if not seed_dir.exists():
        return
    try:
        for src in seed_dir.rglob("*"):
            rel = src.relative_to(seed_dir)
            dst = user_data_dir / rel
            if src.is_dir():
                dst.mkdir(parents=True, exist_ok=True)
            elif not dst.exists():
                dst.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(src, dst)
    except Exception:
        pass


APP_DIR = _resolve_resource_dir()
USER_DATA_DIR = _resolve_user_data_dir(APP_DIR)
MODELS_DIR = USER_DATA_DIR / "robot_models"
TOOLS_DIR = USER_DATA_DIR / "tools"
EXPORTS_DIR = USER_DATA_DIR / "exports"
STATE_FILE = USER_DATA_DIR / "active_state.json"
MOTOR_SETTINGS_FILE = USER_DATA_DIR / "motor_settings.json"
APP_SETTINGS_FILE = USER_DATA_DIR / "app_settings.json"

# Legacy paths for automatic migration
LEGACY_STL_DIR = USER_DATA_DIR / "robot_stls"
LEGACY_PROFILE_FILE = USER_DATA_DIR / "robot_profile.json"

USER_DATA_DIR.mkdir(parents=True, exist_ok=True)
_seed_default_user_data(APP_DIR, USER_DATA_DIR)
MODELS_DIR.mkdir(parents=True, exist_ok=True)
TOOLS_DIR.mkdir(parents=True, exist_ok=True)
EXPORTS_DIR.mkdir(parents=True, exist_ok=True)


def _slugify(name: str) -> str:
    txt = (name or "").strip().replace("đ", "d").replace("Đ", "D")
    txt = unicodedata.normalize("NFKD", txt).encode("ascii", "ignore").decode("ascii")
    s = re.sub(r"[^a-zA-Z0-9_\-]+", "_", txt).strip("_").lower()
    return s or f"robot_{int(time.time())}"


def _validate_model_id(model_id: str) -> str:
    clean = (model_id or "").strip()
    if not clean or not SAFE_MODEL_ID_RE.match(clean):
        raise HTTPException(status_code=400, detail=f"Invalid model_id: {model_id!r}")
    resolved = (MODELS_DIR / clean).resolve()
    try:
        resolved.relative_to(MODELS_DIR.resolve())
    except ValueError:
        raise HTTPException(status_code=400, detail="Path traversal detected in model_id")
    return clean


def _load_sim_home_offsets_from_disk():
    if MOTOR_SETTINGS_FILE.exists():
        try:
            data = json.loads(MOTOR_SETTINGS_FILE.read_text(encoding="utf-8"))
            if isinstance(data, dict) and isinstance(data.get("sim_home_offset"), list):
                set_sim_home_offsets(data["sim_home_offset"])
        except Exception:
            pass


def _ensure_default_models():
    """Ensure default model exists and migrate legacy profile if present."""
    default_dir = MODELS_DIR / "lakrobo6_default"
    if not default_dir.exists():
        default_dir.mkdir(parents=True, exist_ok=True)
        (default_dir / "stls").mkdir(exist_ok=True)
        meta = {
            "id": "lakrobo6_default",
            "name": "LAKRobo6 Mặc Định (Chuẩn)",
            "updated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
            "dh_table": DEFAULT_DH_TABLE_DEG,
            "link_offsets": DEFAULT_LINK_OFFSETS,
            "tcp_offset": {"x": 0, "y": 0, "z": 65, "roll": 0, "pitch": 0, "yaw": 0}
        }
        if LEGACY_PROFILE_FILE.exists():
            try:
                leg = json.loads(LEGACY_PROFILE_FILE.read_text(encoding="utf-8"))
                if "dh_table" in leg:
                    meta["dh_table"] = leg["dh_table"]
                if "link_offsets" in leg:
                    meta["link_offsets"] = leg["link_offsets"]
                if "tcp_offset" in leg:
                    meta["tcp_offset"] = leg["tcp_offset"]
            except Exception:
                pass
        if LEGACY_STL_DIR.exists():
            for i in range(7):
                old_stl = LEGACY_STL_DIR / f"link_{i}.stl"
                if old_stl.exists() and old_stl.stat().st_size > 0:
                    shutil.copy2(old_stl, default_dir / "stls" / f"link_{i}.stl")
        (default_dir / "model.json").write_text(
            json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8"
        )


_ensure_default_models()


def _set_model_unlisted_flag(model_id: str, unlisted: bool):
    meta_file = MODELS_DIR / model_id / "model.json"
    if not meta_file.exists():
        return
    try:
        m = json.loads(meta_file.read_text(encoding="utf-8"))
        m["unlisted"] = bool(unlisted)
        meta_file.write_text(json.dumps(m, indent=2, ensure_ascii=False), encoding="utf-8")
    except Exception:
        pass


def _list_visible_model_ids() -> list[str]:
    visible = []
    for d in sorted(MODELS_DIR.iterdir()):
        if d.is_dir() and (d / "model.json").exists():
            try:
                m = json.loads((d / "model.json").read_text(encoding="utf-8"))
                if not m.get("unlisted", False):
                    visible.append(d.name)
            except Exception:
                pass
    if not visible:
        _ensure_default_models()
        _set_model_unlisted_flag("lakrobo6_default", False)
        visible = ["lakrobo6_default"]
    return visible


def _get_active_model_id() -> str:
    visible = _list_visible_model_ids()
    if STATE_FILE.exists():
        try:
            st = json.loads(STATE_FILE.read_text(encoding="utf-8"))
            mid = st.get("active_model_id", "lakrobo6_default")
            if mid in visible and (MODELS_DIR / mid / "model.json").exists():
                return mid
        except Exception:
            pass
    return visible[0]


def _set_active_model_id(model_id: str):
    STATE_FILE.write_text(
        json.dumps({"active_model_id": model_id}, indent=2), encoding="utf-8"
    )


def _externalize_workcell_stls(model_id: str, workcell_objects: list[dict] | None) -> tuple[list[dict], bool]:
    """
    Extracts bulky inline `stl_b64` payloads from workcell_objects into `<model_dir>/workcell/*.stl`
    so `model.json` stays tiny (~5 KB instead of ~8 MB) for instant waypoint/offset saves.
    Returns (cleaned_list, changed_flag).
    """
    if not isinstance(workcell_objects, list):
        return [], False

    wc_dir = MODELS_DIR / model_id / "workcell"
    cleaned = []
    changed = False

    for idx, obj in enumerate(workcell_objects):
        if not isinstance(obj, dict):
            continue
        item = dict(obj)
        b64_str = item.get("stl_b64")
        if isinstance(b64_str, str) and len(b64_str) > 0:
            try:
                raw_bytes = base64.b64decode(b64_str)
                wc_dir.mkdir(parents=True, exist_ok=True)
                orig_name = re.sub(r"[^a-zA-Z0-9_.\-]+", "_", Path(str(item.get("name") or f"obj_{idx}.stl")).name)
                if not orig_name.lower().endswith(".stl"):
                    orig_name += ".stl"
                fname = f"wc_{idx}_{orig_name}"
                (wc_dir / fname).write_bytes(raw_bytes)
                item["stl_file"] = fname
                item["stl_b64"] = None
                changed = True
            except Exception:
                pass

        stl_file = item.get("stl_file")
        if stl_file:
            safe_fn = Path(str(stl_file)).name
            stl_p = wc_dir / safe_fn
            if stl_p.exists() and stl_p.stat().st_size > 0:
                item["stl_file"] = safe_fn
                item["stl_url"] = f"/api/models/{model_id}/workcell_stl/{safe_fn}?t={int(stl_p.stat().st_mtime)}"
        cleaned.append(item)

    return cleaned, changed


def _load_model_into_runtime(model_id: str) -> dict:
    model_dir = MODELS_DIR / model_id
    meta_file = model_dir / "model.json"
    if not meta_file.exists():
        model_id = "lakrobo6_default"
        model_dir = MODELS_DIR / model_id
        meta_file = model_dir / "model.json"

    try:
        data = json.loads(meta_file.read_text(encoding="utf-8"))
    except Exception:
        data = {
            "id": model_id,
            "name": model_id,
            "robot_type": "articulated_6dof",
            "dh_table": DEFAULT_DH_TABLE_DEG,
            "link_offsets": DEFAULT_LINK_OFFSETS,
            "tcp_offset": {"x": 0, "y": 0, "z": 65, "roll": 0, "pitch": 0, "yaw": 0}
        }

    if "dh_table" in data and isinstance(data["dh_table"], list) and len(data["dh_table"]) == 6:
        set_dh_table_deg(data["dh_table"])
    else:
        reset_dh_table_deg()

    if "link_offsets" in data and isinstance(data["link_offsets"], list) and len(data["link_offsets"]) == 7:
        set_link_offsets(data["link_offsets"])
    else:
        reset_link_offsets()

    if isinstance(data.get("sim_home_offsets"), list) and len(data["sim_home_offsets"]) >= 6:
        set_sim_home_offsets(data["sim_home_offsets"])
    else:
        _load_sim_home_offsets_from_disk()

    set_app_to_hw_sign(data.get("app_to_hw_sign"))

    # Migrate any bulky inline workcell stl_b64 to external files automatically
    workcell_objs, migrated_wc = _externalize_workcell_stls(model_id, data.get("workcell_objects", []))
    if migrated_wc:
        data["workcell_objects"] = workcell_objs
        try:
            meta_file.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")
        except Exception:
            pass

    saved_stls = {}
    stl_dir = model_dir / "stls"
    link_offsets = get_link_offsets()
    for i in range(7):
        stl_path = stl_dir / f"link_{i}.stl"
        if stl_path.exists() and stl_path.stat().st_size > 0:
            saved_stls[str(i)] = {
                "url": f"/api/models/{model_id}/stl/{i}?t={int(stl_path.stat().st_mtime)}",
                "filename": link_offsets[i].get("stl_file") or f"link_{i}.stl",
                "size": stl_path.stat().st_size
            }
        else:
            link_offsets[i]["stl_file"] = None
    set_link_offsets(link_offsets)

    _set_active_model_id(model_id)
    return {
        "model_id": model_id,
        "model_name": data.get("name", model_id),
        "external_path": data.get("external_path"),
        "robot_type": data.get("robot_type", "articulated_6dof"),
        "app_to_hw_sign": get_app_to_hw_sign(),
        "dh_table": get_dh_table_deg(),
        "link_offsets": get_link_offsets(),
        "joint_limits": dh_lakrobo6.JOINT_LIMITS_DEG,
        "saved_stls": saved_stls,
        "tcp_offset": data.get("tcp_offset", {"x": 0, "y": 0, "z": 65, "roll": 0, "pitch": 0, "yaw": 0}),
        "active_tool_id": data.get("active_tool_id", "gripper_s3003_mgn7c"),
        "sim_home_offsets": get_sim_home_offsets(),
        "has_custom_sim_home": isinstance(data.get("sim_home_offsets"), list) and len(data["sim_home_offsets"]) >= 6,
        "workcell_objects": workcell_objs,
        "waypoints": data.get("waypoints", []),
        "saved_trajectories": data.get("saved_trajectories", [])
    }


def _save_active_model_to_disk(extra_data: dict = None, model_id: str = None, model_name: str = None) -> str:
    if not model_id:
        model_id = _get_active_model_id()
    model_dir = MODELS_DIR / model_id
    model_dir.mkdir(parents=True, exist_ok=True)
    (model_dir / "stls").mkdir(exist_ok=True)
    meta_file = model_dir / "model.json"

    existing = {}
    if meta_file.exists():
        try:
            existing = json.loads(meta_file.read_text(encoding="utf-8"))
        except Exception:
            pass

    meta = {
        "id": model_id,
        "name": model_name or existing.get("name") or model_id,
        "robot_type": existing.get("robot_type", "articulated_6dof"),
        "app_to_hw_sign": existing.get("app_to_hw_sign", get_app_to_hw_sign()),
        "updated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "unlisted": bool(existing.get("unlisted", False)),
        "external_path": existing.get("external_path"),
        "dh_table": get_dh_table_deg(),
        "link_offsets": get_link_offsets(),
        "tcp_offset": existing.get("tcp_offset", {"x": 0, "y": 0, "z": 65, "roll": 0, "pitch": 0, "yaw": 0}),
        "active_tool_id": existing.get("active_tool_id", "gripper_s3003_mgn7c"),
        "workcell_objects": existing.get("workcell_objects", []),
        "waypoints": existing.get("waypoints", []),
        "saved_trajectories": existing.get("saved_trajectories", [])
    }
    if "sim_home_offsets" in existing:
        meta["sim_home_offsets"] = existing["sim_home_offsets"]
    if extra_data:
        meta.update(extra_data)

    # Always externalize any inline workcell STLs before writing model.json!
    meta["workcell_objects"], _ = _externalize_workcell_stls(model_id, meta.get("workcell_objects", []))

    meta_file.write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8")
    _set_active_model_id(model_id)
    return model_id


# Initialize active model and motor sim offsets on server startup
_load_sim_home_offsets_from_disk()
_load_model_into_runtime(_get_active_model_id())

active_websockets: list[WebSocket] = []


def on_serial_rx(line: str):
    if server_loop and server_loop.is_running():
        asyncio.run_coroutine_threadsafe(
            broadcast_ws({"type": "serial_rx", "data": line}),
            server_loop
        )


def on_serial_telemetry(hw_joints: list[float], state: str, raw_line: str, gripper_mm: float | None = None):
    if server_loop and server_loop.is_running():
        payload = {
            "type": "hw_live_pose",
            "hw_joints": hw_joints,
            "state": state,
        }
        if gripper_mm is not None:
            payload["gripper_mm"] = gripper_mm
        asyncio.run_coroutine_threadsafe(
            broadcast_ws(payload),
            server_loop
        )


def on_serial_disconnect(port: str | None):
    if server_loop and server_loop.is_running():
        asyncio.run_coroutine_threadsafe(
            broadcast_ws({"type": "serial_disconnected", "port": port}),
            server_loop
        )


async def broadcast_ws(message: dict):
    for ws in list(active_websockets):
        try:
            await ws.send_json(message)
        except Exception:
            if ws in active_websockets:
                active_websockets.remove(ws)


serial_manager.rx_callbacks.append(on_serial_rx)
serial_manager.telemetry_callbacks.append(on_serial_telemetry)
serial_manager.on_disconnect_callbacks.append(on_serial_disconnect)


# ----------------- USB & G-code REST Endpoints ----------------- #

@app.get("/api/paths")
def get_library_paths():
    active_id = _get_active_model_id()
    is_portable = getattr(sys, "frozen", False) and (Path(sys.executable).resolve().parent / "portable.flag").exists()
    return {
        "user_data_dir": str(USER_DATA_DIR.resolve()),
        "models_dir": str(MODELS_DIR.resolve()),
        "exports_dir": str(EXPORTS_DIR.resolve()),
        "active_model_dir": str((MODELS_DIR / active_id).resolve()),
        "active_model_stls_dir": str((MODELS_DIR / active_id / "stls").resolve()),
        "is_portable": is_portable,
    }


class OpenFolderRequest(BaseModel):
    target: str = "models"


@app.post("/api/open_folder")
def open_library_folder_api(req: OpenFolderRequest):
    active_id = _get_active_model_id()
    mapping = {
        "user_data": USER_DATA_DIR,
        "models": MODELS_DIR,
        "exports": EXPORTS_DIR,
        "active_model": MODELS_DIR / active_id,
    }
    folder = mapping.get((req.target or "models").lower(), MODELS_DIR).resolve()
    folder.mkdir(parents=True, exist_ok=True)
    try:
        os.startfile(str(folder))
        return {"success": True, "path": str(folder)}
    except Exception as e:
        return {"success": False, "error": str(e), "path": str(folder)}


@app.get("/api/status")
def get_system_status():
    return {
        "active_model_id": _get_active_model_id(),
        "serial": serial_manager.get_status(),
        "sim_home_offset": get_sim_home_offsets(),
        "joint_limits": dh_lakrobo6.JOINT_LIMITS_DEG,
        "user_data_dir": str(USER_DATA_DIR.resolve()),
        "models_dir": str(MODELS_DIR.resolve()),
    }


@app.get("/api/ports")
def get_ports():
    return {"ports": serial_manager.list_ports()}


class ConnectRequest(BaseModel):
    port: str
    baudrate: int = 115200


@app.post("/api/connect")
def connect_port(req: ConnectRequest):
    return serial_manager.connect(req.port, req.baudrate)


@app.post("/api/disconnect")
def disconnect_port():
    return serial_manager.disconnect()


class SendRequest(BaseModel):
    command: str


@app.post("/api/send")
def send_command(req: SendRequest):
    return {"success": serial_manager.send_line(req.command)}


@app.post("/api/emergency_stop")
def emergency_stop():
    serial_manager.emergency_stop()
    return {"success": True, "message": "Emergency Stop Triggered"}


@app.post("/api/abort_stream")
def abort_stream_endpoint():
    serial_manager.abort_stream()
    return {"success": True, "message": "Stream Aborted"}


class StreamRequest(BaseModel):
    waypoints: list[dict]
    mode: str = "stm32_ascii"
    apply_hw_sign: bool = True
    speed: float = 100.0
    tcp_offset: list[float] | None = None
    discretize_cartesian: bool = True


@app.post("/api/stream")
def stream_waypoints(req: StreamRequest):
    if serial_manager.estop_active:
        return {"success": False, "error": "E-STOP đang kích hoạt! Hãy tắt E-STOP (M999) trước khi truyền chương trình.", "lines_queued": 0}

    # Safety soft-limit validation on APP joint angles BEFORE applying hardware signs
    limit_errors = []
    for idx, wp in enumerate(req.waypoints):
        joints = wp.get("joints")
        if isinstance(joints, list) and len(joints) >= 6:
            ok, violations = validate_joint_limits(joints)
            if not ok:
                limit_errors.append(f"Điểm #{idx + 1}: " + ", ".join(violations))
    if limit_errors:
        return {
            "success": False,
            "error": "Phát hiện điểm vượt giới hạn khớp (Soft Limit): " + " | ".join(limit_errors[:5]),
            "violations": limit_errors,
            "lines_queued": 0
        }

    # Block streaming to physical hardware if any MoveL / MoveC segment crosses a singularity / wrist-flip / out-of-reach!
    if req.discretize_cartesian:
        planned_check = plan_full_program(
            waypoints=req.waypoints,
            steps_per_segment=24,
            tcp_offset=req.tcp_offset,
            use_quintic=False,
        )
        ik_errs = planned_check.get("ik_errors") or []
        if ik_errs:
            e0 = ik_errs[0]
            sample_v = (e0.get("sample_violation") or ["vượt tầm / kỳ dị xoắn cổ tay"])[0]
            return {
                "success": False,
                "error": (
                    f"Chặn an toàn: Đoạn #{e0['from_index'] + 1} → #{e0['to_index'] + 1} ({e0['type']}) "
                    f"bị lỗi ({sample_v}) — đường màu ĐỎ trên 3D! Hãy bấm ✎ đổi điểm #{e0['to_index'] + 1} sang MoveJ."
                ),
                "lines_queued": 0,
            }

    wp_indices: list[int] = []
    if req.mode == "stm32_ascii":
        cmds, wp_indices = export_to_stm32_stream(
            req.waypoints,
            apply_hw_sign=req.apply_hw_sign,
            tcp_offset=req.tcp_offset,
            discretize_cartesian=req.discretize_cartesian,
        )
    else:
        gcode_text = export_to_gcode(req.waypoints, speed=req.speed, apply_hw_sign=req.apply_hw_sign)
        cmds = [line for line in gcode_text.splitlines() if line.strip() and not line.strip().startswith(";")]
        wp_indices = [-1] * len(cmds)

    hw_signs = get_app_to_hw_sign()

    def _on_progress(step_idx: int, total: int, cmd_str: str, phase: str):
        if not (server_loop and server_loop.is_running()):
            return
        wp_idx = wp_indices[min(step_idx, len(wp_indices) - 1)] if wp_indices else -1
        app_joints = None
        if cmd_str.startswith("$MJ,"):
            parts = cmd_str.split(",")
            if len(parts) >= 7:
                try:
                    app_joints = [
                        round(float(parts[j + 1]) * (float(hw_signs[j]) if req.apply_hw_sign else 1.0), 2)
                        for j in range(6)
                    ]
                except Exception:
                    app_joints = None
        asyncio.run_coroutine_threadsafe(
            broadcast_ws({
                "type": "stream_progress",
                "step": step_idx,
                "total": total,
                "command": cmd_str,
                "phase": phase,
                "waypoint_index": wp_idx,
                "app_joints": app_joints,
            }),
            server_loop,
        )

    def _on_complete(ok_done: bool, reason: str):
        if server_loop and server_loop.is_running():
            asyncio.run_coroutine_threadsafe(
                broadcast_ws({"type": "stream_done", "success": ok_done, "reason": reason}),
                server_loop,
            )

    success = serial_manager.stream_program(
        cmds,
        progress_callback=_on_progress,
        complete_callback=_on_complete,
    )
    return {"success": success, "lines_queued": len(cmds)}


class ExportRequest(BaseModel):
    waypoints: list[dict]
    speed: float = 100.0
    program_name: str = "LAKROBO6_JOB"
    apply_hw_sign: bool = False


@app.post("/api/export_gcode")
def export_gcode_endpoint(req: ExportRequest):
    gcode = export_to_gcode(req.waypoints, req.speed, req.program_name, apply_hw_sign=req.apply_hw_sign)
    return {"gcode": gcode}


class AvoidanceRequest(BaseModel):
    start_joints: list[float]
    goal_joints: list[float]
    obstacles: list[dict]
    dh_table: list[dict] | None = None
    tcp_offset: list[float] | None = None
    sim_home_offsets: list[float] | None = None
    safety_margin_mm: float = 15.0
    link_radii: list[float] | None = None
    max_iters: int = 2000
    time_budget_sec: float = 4.0
    floor_z_mm: float = 5.0
    force_alternatives: bool = False


@app.post("/api/plan_avoidance")
def plan_avoidance_endpoint(req: AvoidanceRequest):
    dh = req.dh_table if req.dh_table else get_dh_table_deg()
    sim_off = req.sim_home_offsets if req.sim_home_offsets is not None else get_sim_home_offsets()
    res = plan_collision_free_joint_path(
        req.start_joints,
        req.goal_joints,
        dh,
        req.obstacles,
        req.tcp_offset,
        req.safety_margin_mm,
        max_iters=req.max_iters,
        link_radii=req.link_radii,
        time_budget_sec=req.time_budget_sec,
        floor_z_mm=req.floor_z_mm,
        sim_home_offsets=sim_off
    )
    return res


@app.post("/api/plan_avoidance_alternatives")
def plan_avoidance_alternatives_endpoint(req: AvoidanceRequest):
    dh = req.dh_table if req.dh_table else get_dh_table_deg()
    sim_off = req.sim_home_offsets if req.sim_home_offsets is not None else get_sim_home_offsets()
    return plan_avoidance_alternatives(
        req.start_joints,
        req.goal_joints,
        dh,
        req.obstacles,
        req.tcp_offset,
        req.safety_margin_mm,
        max_iters=min(req.max_iters, 1400),
        link_radii=req.link_radii,
        time_budget_sec=min(req.time_budget_sec, 2.2),
        floor_z_mm=req.floor_z_mm,
        sim_home_offsets=sim_off,
        force_alternatives=req.force_alternatives,
    )


class CollisionCheckRequest(BaseModel):
    joints: list[float] | None = None
    waypoints: list[dict] | None = None
    obstacles: list[dict]
    workpieces: list[dict] | None = None
    dh_table: list[dict] | None = None
    tcp_offset: list[float] | None = None
    sim_home_offsets: list[float] | None = None
    safety_margin_mm: float = 15.0
    link_radii: list[float] | None = None
    floor_z_mm: float = 5.0


@app.post("/api/check_collision")
def check_collision_endpoint(req: CollisionCheckRequest):
    dh = req.dh_table if req.dh_table else get_dh_table_deg()
    sim_off = req.sim_home_offsets if req.sim_home_offsets is not None else get_sim_home_offsets()
    if req.waypoints is not None:
        return check_trajectory_collision(
            waypoints=req.waypoints,
            dh_table=dh,
            obstacles=req.obstacles,
            workpieces=req.workpieces,
            tcp_offset=req.tcp_offset,
            safety_margin_mm=req.safety_margin_mm,
            link_radii=req.link_radii,
            floor_z_mm=req.floor_z_mm,
            sim_home_offsets=sim_off,
        )
    all_obs = list(req.obstacles or []) + list(req.workpieces or [])
    q = req.joints if req.joints is not None else [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    return check_configuration_collision(
        joints_deg=q,
        dh_table=dh,
        obstacles=all_obs,
        tcp_offset=req.tcp_offset,
        safety_margin_mm=req.safety_margin_mm,
        link_radii=req.link_radii,
        floor_z_mm=req.floor_z_mm,
        sim_home_offsets=sim_off,
    )


@app.get("/api/robot_types")
def get_robot_types():
    return {"architectures": ROBOT_ARCHITECTURES}


class PlanProgramRequest(BaseModel):
    waypoints: list[dict]
    steps_per_segment: int = 24
    tcp_offset: list[float] | None = None
    dh_table: list[dict] | None = None
    sim_home_offsets: list[float] | None = None
    use_quintic: bool = False


@app.post("/api/plan_trajectory")
def plan_trajectory_endpoint(req: PlanProgramRequest):
    return plan_full_program(
        waypoints=req.waypoints,
        steps_per_segment=req.steps_per_segment,
        tcp_offset=req.tcp_offset,
        dh_table=req.dh_table,
        sim_home_offsets=req.sim_home_offsets,
        use_quintic=req.use_quintic,
    )


class IKRequest(BaseModel):
    pose: dict
    current_joints: list[float] | None = None
    tcp_offset: list[float] | None = None
    sim_home_offsets: list[float] | None = None


@app.post("/api/ik")
def solve_ik_endpoint(req: IKRequest):
    pose = req.pose or {}
    cur_q = req.current_joints or [0, 0, 0, 0, 0, 0]
    tcp_off = req.tcp_offset or [0, 0, 0, 0, 0, 0]
    return inverse_kinematics(
        float(pose.get("x", 0)),
        float(pose.get("y", 0)),
        float(pose.get("z", 0)),
        float(pose.get("roll", 0)),
        float(pose.get("pitch", 0)),
        float(pose.get("yaw", 0)),
        cur_q,
        tcp_off,
        sim_home_offsets=req.sim_home_offsets,
    )


@app.get("/api/robot_info")
def get_robot_info():
    return {
        "model": _get_active_model_id(),
        "dof": 6,
        "joint_limits": dh_lakrobo6.JOINT_LIMITS_DEG,
        "dh_table": get_dh_table_deg(),
        "link_offsets": get_link_offsets(),
        "default_home": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    }


# ----------------- Multi-Model Robot Library Endpoints ----------------- #

@app.get("/api/models")
def list_robot_models():
    _list_visible_model_ids()
    models = []
    active_id = _get_active_model_id()
    for d in sorted(MODELS_DIR.iterdir()):
        if d.is_dir() and (d / "model.json").exists():
            try:
                m = json.loads((d / "model.json").read_text(encoding="utf-8"))
                if m.get("unlisted", False):
                    continue
                stl_dir = d / "stls"
                stl_count = sum(1 for i in range(7) if (stl_dir / f"link_{i}.stl").exists())
                models.append({
                    "id": d.name,
                    "name": m.get("name", d.name),
                    "stl_count": stl_count,
                    "external_path": m.get("external_path"),
                    "updated_at": m.get("updated_at", "")
                })
            except Exception:
                pass
    return {"active_model_id": active_id, "models": models}


@app.get("/api/models/{model_id}")
def get_and_activate_model(model_id: str):
    safe_id = _validate_model_id(model_id)
    with runtime_lock:
        profile = _load_model_into_runtime(safe_id)
    return {"success": True, **profile}


class SaveModelRequest(BaseModel):
    model_id: str | None = None
    model_name: str
    robot_type: str | None = None
    app_to_hw_sign: list[float] | None = None
    dh_table: list[dict]
    link_offsets: list[dict]
    tcp_offset: dict | None = None
    sim_home_offsets: list[float] | None = None
    copy_stls_from_active: bool = True
    workcell_objects: list[dict] | None = None
    waypoints: list[dict] | None = None
    saved_trajectories: list[dict] | None = None


@app.post("/api/models/save")
def save_robot_model(req: SaveModelRequest):
    with runtime_lock:
        prev_active_id = _get_active_model_id()
        if req.model_id and req.model_id.strip():
            target_id = _validate_model_id(req.model_id)
        else:
            base_id = _slugify(req.model_name)
            target_id = base_id
            suffix = 2
            while (MODELS_DIR / target_id / "model.json").exists():
                target_id = f"{base_id}_{suffix}"
                suffix += 1

        target_dir = MODELS_DIR / target_id
        target_stl_dir = target_dir / "stls"
        target_stl_dir.mkdir(parents=True, exist_ok=True)

        # Copy existing STL files & externalized workcell STLs from previous active model if saving as a new model
        if req.copy_stls_from_active and target_id != prev_active_id:
            src_stl_dir = MODELS_DIR / prev_active_id / "stls"
            if src_stl_dir.exists():
                for i in range(7):
                    s = src_stl_dir / f"link_{i}.stl"
                    d = target_stl_dir / f"link_{i}.stl"
                    if s.exists() and not d.exists():
                        shutil.copy2(s, d)
            src_wc_dir = MODELS_DIR / prev_active_id / "workcell"
            if src_wc_dir.exists():
                dst_wc_dir = target_dir / "workcell"
                dst_wc_dir.mkdir(parents=True, exist_ok=True)
                for wf in src_wc_dir.glob("*.stl"):
                    dw = dst_wc_dir / wf.name
                    if not dw.exists():
                        shutil.copy2(wf, dw)

        set_dh_table_deg(req.dh_table)
        set_link_offsets(req.link_offsets)
        extra = {"unlisted": False}
        if req.robot_type:
            extra["robot_type"] = req.robot_type
        if req.app_to_hw_sign is not None and len(req.app_to_hw_sign) >= 6:
            extra["app_to_hw_sign"] = set_app_to_hw_sign(req.app_to_hw_sign)
        if req.tcp_offset is not None:
            extra["tcp_offset"] = req.tcp_offset
        if req.sim_home_offsets is not None and len(req.sim_home_offsets) >= 6:
            extra["sim_home_offsets"] = [float(v) for v in req.sim_home_offsets[:6]]
            set_sim_home_offsets(extra["sim_home_offsets"])
        if req.workcell_objects is not None:
            extra["workcell_objects"] = req.workcell_objects
        if req.waypoints is not None:
            extra["waypoints"] = req.waypoints
        if req.saved_trajectories is not None:
            extra["saved_trajectories"] = req.saved_trajectories
        _save_active_model_to_disk(extra_data=extra or None, model_id=target_id, model_name=req.model_name)

        profile = _load_model_into_runtime(target_id)
    return {"success": True, **profile}


@app.post("/api/models/{model_id}/stl/{link_index}")
async def upload_model_stl(model_id: str, link_index: int, request: Request, filename: str = ""):
    safe_id = _validate_model_id(model_id)
    if link_index < 0 or link_index > 6:
        return {"success": False, "error": "Invalid link index (0..6)"}
    body = await request.body()
    if not body:
        return {"success": False, "error": "Empty STL body"}
    if len(body) > MAX_STL_BYTES:
        raise HTTPException(status_code=413, detail="STL file exceeds 100 MB limit")

    safe_filename = Path(filename).name if filename else f"link_{link_index}.stl"
    model_dir = MODELS_DIR / safe_id
    stl_dir = model_dir / "stls"
    stl_dir.mkdir(parents=True, exist_ok=True)

    stl_path = stl_dir / f"link_{link_index}.stl"
    stl_path.write_bytes(body)

    with runtime_lock:
        offsets = get_link_offsets()
        offsets[link_index]["stl_file"] = safe_filename
        offsets[link_index]["deleted"] = False
        set_link_offsets(offsets)
        _save_active_model_to_disk(model_id=safe_id)

    return {
        "success": True,
        "model_id": safe_id,
        "link_index": link_index,
        "filename": safe_filename,
        "size": len(body),
        "url": f"/api/models/{safe_id}/stl/{link_index}?t={int(stl_path.stat().st_mtime)}"
    }


@app.get("/api/models/{model_id}/workcell_stl/{filename}")
def get_model_workcell_stl(model_id: str, filename: str):
    safe_id = _validate_model_id(model_id)
    safe_fn = Path(filename).name
    wc_dir = (MODELS_DIR / safe_id / "workcell").resolve()
    stl_path = (wc_dir / safe_fn).resolve()
    try:
        stl_path.relative_to(wc_dir)
    except ValueError:
        raise HTTPException(status_code=400, detail="Invalid filename")
    if not stl_path.exists():
        return Response(status_code=404, content="Workcell STL not found")
    return FileResponse(str(stl_path), media_type="application/sla", filename=safe_fn)


@app.get("/api/models/{model_id}/stl/{link_index}")
def get_model_stl(model_id: str, link_index: int):
    safe_id = _validate_model_id(model_id)
    if link_index < 0 or link_index > 6:
        raise HTTPException(status_code=400, detail="Invalid link index (0..6)")
    stl_path = MODELS_DIR / safe_id / "stls" / f"link_{link_index}.stl"
    if not stl_path.exists():
        return Response(status_code=404, content="STL not found")
    return FileResponse(str(stl_path), media_type="application/sla", filename=f"link_{link_index}.stl")


@app.delete("/api/models/{model_id}/stl/{link_index}")
def delete_single_model_part(model_id: str, link_index: int):
    """Deletes a single Part (both its saved STL file on disk and hides/removes its 3D block)."""
    safe_id = _validate_model_id(model_id)
    if link_index < 0 or link_index > 6:
        return {"success": False, "error": "Invalid link index (0..6)"}
    stl_path = MODELS_DIR / safe_id / "stls" / f"link_{link_index}.stl"
    if stl_path.exists():
        try:
            stl_path.unlink()
        except Exception:
            pass
    # Also remove legacy STL if present
    leg_stl = LEGACY_STL_DIR / f"link_{link_index}.stl"
    if leg_stl.exists():
        try:
            leg_stl.unlink()
        except Exception:
            pass

    with runtime_lock:
        offsets = get_link_offsets()
        offsets[link_index]["stl_file"] = None
        offsets[link_index]["deleted"] = True
        offsets[link_index]["dx"] = 0.0
        offsets[link_index]["dy"] = 0.0
        offsets[link_index]["dz"] = 0.0
        offsets[link_index]["rx"] = 0.0
        offsets[link_index]["ry"] = 0.0
        offsets[link_index]["rz"] = 0.0
        offsets[link_index]["scale"] = 1.0
        set_link_offsets(offsets)
        _save_active_model_to_disk(model_id=safe_id)
        return {"success": True, **_load_model_into_runtime(safe_id)}


@app.post("/api/models/{model_id}/clear_all")
def clear_all_model_parts(model_id: str):
    """Deletes all pre-existing 3D blocks and imported STL files in the model, leaving a blank 3D workspace."""
    safe_id = _validate_model_id(model_id)
    stl_dir = MODELS_DIR / safe_id / "stls"
    if stl_dir.exists():
        shutil.rmtree(stl_dir, ignore_errors=True)
        stl_dir.mkdir(parents=True, exist_ok=True)
    if LEGACY_STL_DIR.exists():
        shutil.rmtree(LEGACY_STL_DIR, ignore_errors=True)

    with runtime_lock:
        offsets = reset_link_offsets()
        for i in range(7):
            offsets[i]["deleted"] = True
            offsets[i]["stl_file"] = None
        set_link_offsets(offsets)
        _save_active_model_to_disk(model_id=safe_id)
        return {"success": True, **_load_model_into_runtime(safe_id)}


@app.post("/api/models/{model_id}/restore_defaults")
def restore_default_model_blocks(model_id: str):
    """Restores the 7 sample LAKRobo6 3D blocks."""
    safe_id = _validate_model_id(model_id)
    with runtime_lock:
        offsets = get_link_offsets()
        for i in range(7):
            offsets[i]["deleted"] = False
        set_link_offsets(offsets)
        _save_active_model_to_disk(model_id=safe_id)
        return {"success": True, **_load_model_into_runtime(safe_id)}


class DeleteModelFileRequest(BaseModel):
    external_path: str | None = None


@app.post("/api/models/{model_id}/unlist")
def unlist_robot_model(model_id: str):
    """
    Removes the model from the UI dropdown list ONLY (sets unlisted=True in model.json).
    Does NOT delete model.json or any external .robot.json file on disk.
    """
    safe_id = _validate_model_id(model_id)
    with runtime_lock:
        visible = _list_visible_model_ids()
        other_visible = [mid for mid in visible if mid != safe_id]
        if not other_visible:
            if safe_id == "lakrobo6_default":
                return {
                    "success": False,
                    "is_last_default": True,
                    "error": "Model Mặc Định đang là mục cuối cùng trong danh sách (không xóa file .json nào)."
                }
            _ensure_default_models()
            _set_model_unlisted_flag("lakrobo6_default", False)
            other_visible = ["lakrobo6_default"]

        _set_model_unlisted_flag(safe_id, True)
        next_model_id = other_visible[0]
        profile = _load_model_into_runtime(next_model_id)
    return {"success": True, "mode": "unlisted", "unlisted_id": safe_id, **profile}


def _safe_unlink_external_json(raw_path: str | None, deleted_files: list[str]):
    if not raw_path or not isinstance(raw_path, str):
        return
    txt = raw_path.strip()
    if not txt:
        return
    try:
        p = Path(txt).resolve()
    except Exception:
        return
    if not p.exists() or not p.is_file():
        return
    if not p.name.lower().endswith(".json"):
        return
    # Never delete app runtime state or motor settings files
    protected = {STATE_FILE.resolve(), MOTOR_SETTINGS_FILE.resolve()}
    if p in protected:
        return
    # Do not delete another model's internal model.json
    try:
        rel_models = p.relative_to(MODELS_DIR.resolve())
        if len(rel_models.parts) >= 2 and p.name == "model.json":
            return
    except ValueError:
        pass
    try:
        p.unlink()
        deleted_files.append(str(p))
    except Exception:
        pass


@app.post("/api/models/{model_id}/delete_file")
def delete_robot_model_file_permanently(model_id: str, req: DeleteModelFileRequest | None = None):
    """
    Permanently deletes the model's .json file(s) from disk:
    - Any linked external .robot.json file on disk
    - Internal user_data/robot_models/<model_id>/ folder (or resets lakrobo6_default to clean defaults)
    """
    safe_id = _validate_model_id(model_id)
    deleted_files: list[str] = []

    with runtime_lock:
        target_dir = MODELS_DIR / safe_id
        meta_file = target_dir / "model.json"
        recorded_ext = None
        if meta_file.exists():
            try:
                m = json.loads(meta_file.read_text(encoding="utf-8"))
                recorded_ext = m.get("external_path")
            except Exception:
                pass

        _safe_unlink_external_json(req.external_path if req else None, deleted_files)
        if recorded_ext and recorded_ext != (req.external_path if req else None):
            _safe_unlink_external_json(recorded_ext, deleted_files)

        if safe_id == "lakrobo6_default":
            # Reset default model folder back to clean factory state (never leave system without default fallback)
            if target_dir.exists():
                shutil.rmtree(target_dir, ignore_errors=True)
            _ensure_default_models()
        else:
            if target_dir.exists():
                deleted_files.append(str(meta_file.resolve()))
                shutil.rmtree(target_dir, ignore_errors=True)

        remaining_visible = _list_visible_model_ids()
        next_model_id = remaining_visible[0]
        profile = _load_model_into_runtime(next_model_id)

    return {
        "success": True,
        "mode": "deleted_file",
        "deleted_id": safe_id,
        "deleted_files": deleted_files,
        **profile
    }


@app.delete("/api/models/{model_id}")
def delete_robot_model(model_id: str, delete_file: bool = False):
    if delete_file:
        return delete_robot_model_file_permanently(model_id, None)
    return unlist_robot_model(model_id)


def _build_model_bundle_dict(safe_id: str) -> dict | None:
    model_dir = MODELS_DIR / safe_id
    meta_file = model_dir / "model.json"
    if not meta_file.exists():
        return None

    meta = json.loads(meta_file.read_text(encoding="utf-8"))
    stls_b64 = {}
    stl_dir = model_dir / "stls"
    link_offsets_meta = meta.get("link_offsets", DEFAULT_LINK_OFFSETS)
    for i in range(7):
        p = stl_dir / f"link_{i}.stl"
        if p.exists() and p.stat().st_size > 0:
            fname = link_offsets_meta[i].get("stl_file") if i < len(link_offsets_meta) else None
            stls_b64[str(i)] = {
                "filename": fname or f"link_{i}.stl",
                "data_b64": base64.b64encode(p.read_bytes()).decode("ascii")
            }

    # Re-embed externalized workcell STL files into bundle so .robot.json stays 100% portable!
    wc_list = []
    wc_dir = model_dir / "workcell"
    for obj in meta.get("workcell_objects", []):
        if not isinstance(obj, dict):
            continue
        item = dict(obj)
        if not item.get("stl_b64") and item.get("stl_file"):
            p_wc = wc_dir / Path(str(item["stl_file"])).name
            if p_wc.exists() and p_wc.stat().st_size > 0:
                item["stl_b64"] = base64.b64encode(p_wc.read_bytes()).decode("ascii")
        item.pop("stl_url", None)
        wc_list.append(item)

    return {
        "format": "LAKROBO6_ROBOT_MODEL_BUNDLE_V1",
        "model_id": meta.get("id", safe_id),
        "model_name": meta.get("name", safe_id),
        "robot_type": meta.get("robot_type", "articulated_6dof"),
        "app_to_hw_sign": meta.get("app_to_hw_sign", get_app_to_hw_sign()),
        "dh_table": meta.get("dh_table", get_dh_table_deg()),
        "link_offsets": link_offsets_meta,
        "tcp_offset": meta.get("tcp_offset", {"x": 0, "y": 0, "z": 65, "roll": 0, "pitch": 0, "yaw": 0}),
        "stls_base64": stls_b64,
        "workcell_objects": wc_list,
        "waypoints": meta.get("waypoints", []),
        "saved_trajectories": meta.get("saved_trajectories", [])
    }


@app.get("/api/models/{model_id}/export_bundle")
def export_model_bundle(model_id: str):
    """Exports the complete robot model (including all 7 binary STL files encoded in base64 + DH + offsets) into a single .robot.json file."""
    safe_id = _validate_model_id(model_id)
    bundle = _build_model_bundle_dict(safe_id)
    if bundle is None:
        return Response(status_code=404, content="Model not found")
    return JSONResponse(content=bundle)


class ExportToPathRequest(BaseModel):
    path: str


@app.post("/api/models/{model_id}/export_to_path")
def export_model_bundle_to_path(model_id: str, req: ExportToPathRequest):
    """Writes the complete .robot.json bundle directly to the user-selected file path on disk (for native Save As dialog)."""
    safe_id = _validate_model_id(model_id)
    raw_path = (req.path or "").strip()
    if not raw_path:
        return {"success": False, "error": "Đường dẫn lưu file trống"}

    target = Path(raw_path)
    # If user selected an existing directory instead of a file path, place <safe_id>.robot.json inside it
    if target.exists() and target.is_dir():
        target = target / f"{safe_id}.robot.json"
    elif not str(target).lower().endswith((".robot.json", ".json")):
        target = target.with_name(target.name + ".robot.json")

    bundle = _build_model_bundle_dict(safe_id)
    if bundle is None:
        # Fallback: if the folder inside robot_models was renamed while the Save dialog was open,
        # save current active runtime state so the user's work is NEVER lost!
        with runtime_lock:
            fallback_id = _save_active_model_to_disk(model_id=safe_id)
            bundle = _build_model_bundle_dict(fallback_id)

    if bundle is None:
        return {"success": False, "error": f"Không tìm thấy dữ liệu model '{safe_id}'"}

    try:
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(json.dumps(bundle, indent=2, ensure_ascii=False), encoding="utf-8")
        resolved_str = str(target.resolve())
        meta_file = MODELS_DIR / safe_id / "model.json"
        if meta_file.exists():
            try:
                m = json.loads(meta_file.read_text(encoding="utf-8"))
                m["external_path"] = resolved_str
                m["unlisted"] = False
                meta_file.write_text(json.dumps(m, indent=2, ensure_ascii=False), encoding="utf-8")
            except Exception:
                pass
        return {"success": True, "path": resolved_str, "size": target.stat().st_size}
    except Exception as e:
        return {"success": False, "error": str(e)}


def _import_model_bundle_dict(body: dict, external_path: str | None = None) -> dict:
    if not isinstance(body, dict):
        raise HTTPException(status_code=400, detail="Bundle root must be a JSON object")

    model_name = str(body.get("model_name") or body.get("robot") or f"Robot Imported {time.strftime('%H:%M')}")
    model_id = _slugify(str(body.get("model_id") or model_name))
    # Avoid overwriting default if importing custom
    if model_id == "lakrobo6_default" and body.get("model_name"):
        model_id = _slugify(model_name)

    model_dir = MODELS_DIR / model_id
    stl_dir = model_dir / "stls"
    stl_dir.mkdir(parents=True, exist_ok=True)

    dh_table = body.get("dh_table", DEFAULT_DH_TABLE_DEG)
    link_offsets = body.get("link_offsets", DEFAULT_LINK_OFFSETS)
    tcp_offset = body.get("tcp_offset", {"x": 0, "y": 0, "z": 65, "roll": 0, "pitch": 0, "yaw": 0})
    if not isinstance(dh_table, list) or len(dh_table) != 6:
        raise HTTPException(status_code=400, detail="Invalid dh_table (must have 6 rows)")
    if not isinstance(link_offsets, list) or len(link_offsets) != 7:
        raise HTTPException(status_code=400, detail="Invalid link_offsets (must have 7 rows)")

    stls_b64 = body.get("stls_base64", {})
    if isinstance(stls_b64, dict):
        for idx_str, stl_obj in stls_b64.items():
            try:
                i = int(idx_str)
            except (TypeError, ValueError):
                continue
            if 0 <= i <= 6 and isinstance(stl_obj, dict) and "data_b64" in stl_obj:
                try:
                    raw_bytes = base64.b64decode(stl_obj["data_b64"])
                except Exception:
                    raise HTTPException(status_code=400, detail=f"Invalid base64 STL data for link {i}")
                if len(raw_bytes) > MAX_STL_BYTES:
                    raise HTTPException(status_code=413, detail=f"STL for link {i} exceeds 100 MB limit")
                (stl_dir / f"link_{i}.stl").write_bytes(raw_bytes)
                link_offsets[i]["stl_file"] = Path(str(stl_obj.get("filename", f"link_{i}.stl"))).name

    with runtime_lock:
        set_dh_table_deg(dh_table)
        set_link_offsets(link_offsets)
        extra_import = {
            "unlisted": False,
            "tcp_offset": tcp_offset,
            "workcell_objects": body.get("workcell_objects", []),
            "waypoints": body.get("waypoints", []),
            "saved_trajectories": body.get("saved_trajectories", [])
        }
        if external_path:
            extra_import["external_path"] = external_path
        _save_active_model_to_disk(
            extra_data=extra_import,
            model_id=model_id,
            model_name=model_name
        )
        profile = _load_model_into_runtime(model_id)
    return {"success": True, **profile}


@app.post("/api/models/import_bundle")
async def import_model_bundle(request: Request):
    """Imports a .robot.json bundle file containing embedded STL files, DH table, and link offsets."""
    try:
        body = await request.json()
    except Exception:
        raise HTTPException(status_code=400, detail="Invalid JSON bundle")
    return _import_model_bundle_dict(body)


class ImportFromPathRequest(BaseModel):
    path: str


@app.post("/api/models/import_from_path")
def import_model_bundle_from_path(req: ImportFromPathRequest):
    """Reads and imports a .robot.json (or model.json) file directly from disk."""
    raw_path = (req.path or "").strip()
    if not raw_path:
        raise HTTPException(status_code=400, detail="Empty path")
    p = Path(raw_path)
    if not p.exists() or not p.is_file():
        raise HTTPException(status_code=404, detail=f"File not found: {raw_path}")
    try:
        body = json.loads(p.read_text(encoding="utf-8"))
    except Exception as e:
        raise HTTPException(status_code=400, detail=f"Invalid JSON file: {e}")

    # Support opening a model.json directly from user_data/robot_models/<id>/model.json
    if "stls_base64" not in body and p.name == "model.json" and (p.parent / "stls").exists():
        model_id = p.parent.name
        try:
            safe_id = _validate_model_id(model_id)
            if (MODELS_DIR / safe_id / "model.json").resolve() == p.resolve():
                with runtime_lock:
                    _set_model_unlisted_flag(safe_id, False)
                    profile = _load_model_into_runtime(safe_id)
                return {"success": True, **profile}
        except Exception:
            pass
    return _import_model_bundle_dict(body, external_path=str(p.resolve()))


# ----------------- Legacy / Active Profile Endpoints ----------------- #

@app.get("/api/robot_profile")
def get_robot_profile():
    return _load_model_into_runtime(_get_active_model_id())


class WaypointsSaveRequest(BaseModel):
    model_id: str | None = None
    waypoints: list[dict]
    saved_trajectories: list[dict] | None = None


@app.post("/api/models/waypoints")
def save_model_waypoints(req: WaypointsSaveRequest):
    target_id = _validate_model_id(req.model_id) if req.model_id and req.model_id.strip() else _get_active_model_id()
    extra = {"waypoints": req.waypoints}
    if req.saved_trajectories is not None:
        extra["saved_trajectories"] = req.saved_trajectories
    with runtime_lock:
        _save_active_model_to_disk(extra_data=extra, model_id=target_id)
    return {"success": True, "model_id": target_id, "count": len(req.waypoints)}


class DHUpdateRequest(BaseModel):
    dh_table: list[dict]
    link_offsets: list[dict] | None = None
    tcp_offset: dict | None = None
    robot_type: str | None = None
    app_to_hw_sign: list[float] | None = None
    save_to_disk: bool = True
    model_id: str | None = None
    model_name: str | None = None
    workcell_objects: list[dict] | None = None


@app.post("/api/dh_config")
def update_dh_config(req: DHUpdateRequest):
    with runtime_lock:
        updated_dh = set_dh_table_deg(req.dh_table)
        if req.link_offsets is not None:
            set_link_offsets(req.link_offsets)
        if req.app_to_hw_sign is not None and len(req.app_to_hw_sign) >= 6:
            set_app_to_hw_sign(req.app_to_hw_sign)
        if req.save_to_disk:
            safe_target = _validate_model_id(req.model_id) if req.model_id and req.model_id.strip() else None
            extra = {}
            if req.robot_type:
                extra["robot_type"] = req.robot_type
            if req.app_to_hw_sign is not None and len(req.app_to_hw_sign) >= 6:
                extra["app_to_hw_sign"] = get_app_to_hw_sign()
            if req.tcp_offset is not None:
                extra["tcp_offset"] = req.tcp_offset
            if req.workcell_objects is not None:
                extra["workcell_objects"] = req.workcell_objects
            _save_active_model_to_disk(extra_data=extra or None, model_id=safe_target, model_name=req.model_name)
    return {
        "success": True,
        "model_id": _get_active_model_id(),
        "dh_table": updated_dh,
        "link_offsets": get_link_offsets(),
        "joint_limits": dh_lakrobo6.JOINT_LIMITS_DEG
    }


@app.post("/api/dh_reset")
def reset_dh_config():
    with runtime_lock:
        updated_dh = reset_dh_table_deg()
        _save_active_model_to_disk()
    return {
        "success": True,
        "dh_table": updated_dh,
        "link_offsets": get_link_offsets(),
        "joint_limits": dh_lakrobo6.JOINT_LIMITS_DEG
    }


@app.post("/api/robot_stl/{link_index}")
async def upload_robot_stl(link_index: int, request: Request, filename: str = "", model_id: str = ""):
    target_model = _validate_model_id(model_id) if model_id.strip() else _get_active_model_id()
    return await upload_model_stl(target_model, link_index, request, filename)


@app.get("/api/robot_stl/{link_index}")
def get_saved_robot_stl(link_index: int):
    return get_model_stl(_get_active_model_id(), link_index)


@app.delete("/api/robot_stl/all")
def delete_all_saved_stls():
    active_id = _get_active_model_id()
    stl_dir = MODELS_DIR / active_id / "stls"
    if stl_dir.exists():
        for i in range(7):
            p = stl_dir / f"link_{i}.stl"
            if p.exists():
                try:
                    p.unlink()
                except Exception:
                    pass
    offsets = reset_link_offsets()
    _save_active_model_to_disk(model_id=active_id)
    return {"success": True, "link_offsets": offsets}


@app.get("/api/tools")
def list_tools_library():
    lib_file = TOOLS_DIR / "library.json"
    tools = []
    if lib_file.exists():
        try:
            data = json.loads(lib_file.read_text(encoding="utf-8"))
            tools = data.get("tools", []) if isinstance(data, dict) else []
        except Exception:
            tools = []
    return {"success": True, "tools": tools}


@app.get("/api/tools/{tool_id}/stl/{filename}")
def get_tool_stl_file(tool_id: str, filename: str):
    safe_id = _validate_model_id(tool_id)
    safe_name = Path(filename).name
    stl_path = (TOOLS_DIR / safe_id / safe_name).resolve()
    try:
        stl_path.relative_to(TOOLS_DIR.resolve())
    except ValueError:
        raise HTTPException(status_code=400, detail="Invalid tool STL path")
    if not stl_path.exists():
        raise HTTPException(status_code=404, detail="Tool STL not found")
    return FileResponse(str(stl_path), media_type="application/octet-stream", filename=safe_name)


class SelectToolRequest(BaseModel):
    tool_id: str


@app.post("/api/tools/select")
def select_active_tool(req: SelectToolRequest):
    lib_file = TOOLS_DIR / "library.json"
    tools = []
    if lib_file.exists():
        try:
            data = json.loads(lib_file.read_text(encoding="utf-8"))
            tools = data.get("tools", []) if isinstance(data, dict) else []
        except Exception:
            tools = []
    matched = next((t for t in tools if t.get("id") == req.tool_id), None)
    if not matched:
        raise HTTPException(status_code=404, detail=f"Tool '{req.tool_id}' not found")
    tcp = matched.get("tcp_offset")
    with runtime_lock:
        extra = {"active_tool_id": req.tool_id}
        if isinstance(tcp, dict):
            extra["tcp_offset"] = tcp
        _save_active_model_to_disk(extra_data=extra)
    return {"success": True, "tool": matched}


class UpdateToolMountRequest(BaseModel):
    tool_id: str
    mount_offset: dict
    tcp_offset: dict | None = None


@app.post("/api/tools/update_mount")
def update_tool_mount_offset(req: UpdateToolMountRequest):
    lib_file = TOOLS_DIR / "library.json"
    if not lib_file.exists():
        raise HTTPException(status_code=404, detail="Tool library not found")
    data = json.loads(lib_file.read_text(encoding="utf-8"))
    tools = data.get("tools", []) if isinstance(data, dict) else []
    matched = next((t for t in tools if t.get("id") == req.tool_id), None)
    if not matched:
        raise HTTPException(status_code=404, detail=f"Tool '{req.tool_id}' not found")
    matched["mount_offset"] = req.mount_offset
    if isinstance(req.tcp_offset, dict):
        matched["tcp_offset"] = req.tcp_offset
    lib_file.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")
    if isinstance(req.tcp_offset, dict):
        with runtime_lock:
            _save_active_model_to_disk(extra_data={"active_tool_id": req.tool_id, "tcp_offset": req.tcp_offset})
    return {"success": True, "tool": matched}


@app.get("/api/motor_settings")
def get_motor_settings_api():
    if MOTOR_SETTINGS_FILE.exists():
        try:
            data = json.loads(MOTOR_SETTINGS_FILE.read_text(encoding="utf-8"))
            return {"success": True, "settings": data}
        except Exception as e:
            return {"success": False, "error": str(e)}
    return {"success": True, "settings": None}


@app.post("/api/motor_settings")
async def save_motor_settings_api(request: Request):
    try:
        data = await request.json()
        USER_DATA_DIR.mkdir(parents=True, exist_ok=True)
        MOTOR_SETTINGS_FILE.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
        if isinstance(data, dict) and isinstance(data.get("sim_home_offset"), list):
            set_sim_home_offsets(data["sim_home_offset"])
        return {"success": True}
    except Exception as e:
        return {"success": False, "error": str(e)}


@app.get("/api/app_settings")
def get_app_settings_api():
    if APP_SETTINGS_FILE.exists():
        try:
            data = json.loads(APP_SETTINGS_FILE.read_text(encoding="utf-8"))
            return {"success": True, "settings": data if isinstance(data, dict) else {}}
        except Exception as e:
            return {"success": False, "error": str(e), "settings": {}}
    return {"success": True, "settings": {}}


@app.post("/api/app_settings")
async def save_app_settings_api(request: Request):
    try:
        patch = await request.json()
        if not isinstance(patch, dict):
            return {"success": False, "error": "Payload must be a JSON object"}
        USER_DATA_DIR.mkdir(parents=True, exist_ok=True)
        existing = {}
        if APP_SETTINGS_FILE.exists():
            try:
                loaded = json.loads(APP_SETTINGS_FILE.read_text(encoding="utf-8"))
                if isinstance(loaded, dict):
                    existing = loaded
            except Exception:
                pass
        existing.update(patch)
        APP_SETTINGS_FILE.write_text(json.dumps(existing, ensure_ascii=False, indent=2), encoding="utf-8")
        return {"success": True, "settings": existing}
    except Exception as e:
        return {"success": False, "error": str(e)}


# ----------------- WebSocket Real-Time Kinematics ----------------- #

@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket):
    await websocket.accept()
    active_websockets.append(websocket)
    try:
        while True:
            data = await websocket.receive_json()
            msg_type = data.get("type")

            if msg_type == "fk":
                joints = data.get("joints", [0, 0, 0, 0, 0, 0])
                tcp_offset = data.get("tcp_offset", [0, 0, 0, 0, 0, 0])
                sim_off = data.get("sim_home_offsets")
                res = forward_kinematics(joints, tcp_offset, sim_home_offsets=sim_off)
                await websocket.send_json({"type": "fk_result", "data": res})

            elif msg_type == "ik":
                pose = data.get("pose", {"x": 0, "y": 250, "z": 200, "roll": 0, "pitch": 90, "yaw": 0})
                cur_q = data.get("current_joints", [0, 0, 0, 0, 0, 0])
                tcp_offset = data.get("tcp_offset", [0, 0, 0, 0, 0, 0])
                sim_off = data.get("sim_home_offsets")
                res = inverse_kinematics(
                    pose["x"], pose["y"], pose["z"],
                    pose["roll"], pose["pitch"], pose["yaw"],
                    cur_q, tcp_offset, sim_home_offsets=sim_off
                )
                await websocket.send_json({"type": "ik_result", "data": res})

            elif msg_type == "plan_trajectory":
                wps = data.get("waypoints", [])
                tcp_offset = data.get("tcp_offset", [0, 0, 0, 0, 0, 0])
                planned = plan_full_program(wps, steps_per_segment=28, tcp_offset=tcp_offset)
                sim_points = []
                for seg in planned.get("segments", []):
                    sim_points.extend(seg.get("points", []))
                await websocket.send_json({
                    "type": "trajectory_result",
                    "points": sim_points,
                    "segments": planned.get("segments", []),
                    "ik_errors": planned.get("ik_errors", []),
                })

    except WebSocketDisconnect:
        pass
    except Exception:
        pass
    finally:
        if websocket in active_websockets:
            active_websockets.remove(websocket)

# ----------------- Mount Static Frontend ----------------- #
frontend_path = APP_DIR / "frontend"
if frontend_path.exists():
    app.mount("/", StaticFiles(directory=str(frontend_path), html=True), name="frontend")
