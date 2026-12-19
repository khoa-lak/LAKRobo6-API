# -*- mode: python ; coding: utf-8 -*-
"""
PyInstaller spec for LAKRobo6 3D OLP Studio (--onedir, --noconsole).
Run via: packaging/build_exe.ps1
"""
from pathlib import Path

SPEC_DIR = Path(SPECPATH).resolve()
REPO_ROOT = SPEC_DIR.parent
FRONTEND_DIR = REPO_ROOT / "build" / "release_frontend"
DEFAULT_DATA_DIR = REPO_ROOT / "build" / "default_user_data"
ICON_PATH = SPEC_DIR / "app.ico"

if not FRONTEND_DIR.exists():
    FRONTEND_DIR = REPO_ROOT / "frontend"
if not DEFAULT_DATA_DIR.exists():
    DEFAULT_DATA_DIR = REPO_ROOT / "user_data"

datas = [
    (str(FRONTEND_DIR), "frontend"),
    (str(DEFAULT_DATA_DIR), "default_user_data"),
]

hiddenimports = [
    "uvicorn.logging",
    "uvicorn.loops",
    "uvicorn.loops.auto",
    "uvicorn.protocols",
    "uvicorn.protocols.http",
    "uvicorn.protocols.http.auto",
    "uvicorn.protocols.http.h11_impl",
    "uvicorn.protocols.websockets",
    "uvicorn.protocols.websockets.auto",
    "uvicorn.protocols.websockets.websockets_impl",
    "uvicorn.lifespan",
    "uvicorn.lifespan.on",
    "uvicorn.lifespan.off",
    "websockets.legacy",
    "websockets.legacy.server",
    "serial.tools.list_ports",
    "serial.tools.list_ports_windows",
    "webview.platforms.edgechromium",
    "webview.platforms.winforms",
    "pydantic_core",
    "backend.server",
    "backend.communication.serial_manager",
    "backend.kinematics.dh_lakrobo6",
    "backend.kinematics.forward",
    "backend.kinematics.inverse",
    "backend.kinematics.trajectory",
    "backend.kinematics.collision_planner",
    "backend.postprocessor.gcode_exporter",
]

a = Analysis(
    [str(REPO_ROOT / "main.py")],
    pathex=[str(REPO_ROOT)],
    binaries=[],
    datas=datas,
    hiddenimports=hiddenimports,
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=["tkinter", "matplotlib", "pytest", "IPython", "jupyter"],
    noarchive=False,
)

pyz = PYZ(a.pure)

exe = EXE(
    pyz,
    a.scripts,
    [],
    exclude_binaries=True,
    name="LAKRobo6Studio",
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=False,
    console=False,
    disable_windowed_traceback=False,
    icon=str(ICON_PATH) if ICON_PATH.exists() else None,
)

coll = COLLECT(
    exe,
    a.binaries,
    a.datas,
    strip=False,
    upx=False,
    name="LAKRobo6Studio",
)
