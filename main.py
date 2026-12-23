"""
Main Desktop Entrypoint for LAKRobo6 3D OLP Studio.
Supports both development mode (`python main.py`) and PyInstaller frozen `.exe` mode.
"""
import os
import sys
import time
import socket
import threading
import traceback
import webbrowser
from pathlib import Path

# Configure safe UTF-8 streams for Windows console (cp1252) and windowless mode (--noconsole / pythonw.exe)
if sys.stdout is None:
    sys.stdout = open(os.devnull, "w", encoding="utf-8", errors="replace")
elif hasattr(sys.stdout, "reconfigure"):
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

if sys.stderr is None:
    sys.stderr = open(os.devnull, "w", encoding="utf-8", errors="replace")
elif hasattr(sys.stderr, "reconfigure"):
    try:
        sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

import uvicorn
from backend.server import app, USER_DATA_DIR, MODELS_DIR

SERVER_HOST = "127.0.0.1"
PREFERRED_PORT = 8000
LOG_FILE = USER_DATA_DIR / "logs" / "lakrobo6.log"


def safe_print(msg: str):
    line = f"[{time.strftime('%Y-%m-%d %H:%M:%S')}] {msg}"
    try:
        print(msg, flush=True)
    except Exception:
        pass
    try:
        LOG_FILE.parent.mkdir(parents=True, exist_ok=True)
        with LOG_FILE.open("a", encoding="utf-8") as f:
            f.write(line + "\n")
    except Exception:
        pass


def find_free_port(host: str = SERVER_HOST, preferred: int = PREFERRED_PORT) -> int:
    """Use preferred port if free; otherwise ask OS for an available ephemeral port."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        try:
            s.bind((host, preferred))
            return preferred
        except OSError:
            pass
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind((host, 0))
        return int(s.getsockname()[1])


def wait_for_server(host: str, port: int, timeout_sec: float = 10.0) -> bool:
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.settimeout(0.25)
            try:
                s.connect((host, port))
                return True
            except OSError:
                time.sleep(0.1)
    return False


def main():
    port = find_free_port(SERVER_HOST, PREFERRED_PORT)
    app_url = f"http://{SERVER_HOST}:{port}"

    safe_print("=" * 65)
    safe_print("[LAKRobo6] 3D OLP Studio (LAKRobo6-API)")
    safe_print(f"[Server] Backend URL: {app_url}")
    safe_print(f"[Data]   User Data:   {USER_DATA_DIR}")
    safe_print(f"[Mode]   Frozen EXE:  {getattr(sys, 'frozen', False)}")
    safe_print("=" * 65)

    config = uvicorn.Config(
        app=app,
        host=SERVER_HOST,
        port=port,
        log_level="warning" if getattr(sys, "frozen", False) else "info",
        access_log=False
    )
    server = uvicorn.Server(config)

    def run_server():
        try:
            server.run()
        except Exception as e:
            safe_print(f"[Backend Error] {e}\n{traceback.format_exc()}")

    server_thread = threading.Thread(target=run_server, daemon=True)
    server_thread.start()

    if not wait_for_server(SERVER_HOST, port, timeout_sec=10.0):
        safe_print(f"[Warning] Server did not respond within 10s on {app_url}")

    try:
        import webview
        safe_print("[GUI] Starting Native Desktop Window (PyWebView)...")

        class DesktopAPI:
            def __init__(self):
                self._window = None

            def set_window(self, win):
                self._window = win

            def save_file_dialog(self, default_name: str = "robot_model.robot.json", directory: str = ""):
                if not self._window:
                    return None
                try:
                    init_dir = directory.strip() if directory and Path(directory.strip()).exists() else str(MODELS_DIR.resolve())
                    Path(init_dir).mkdir(parents=True, exist_ok=True)
                    save_dlg = getattr(getattr(webview, "FileDialog", None), "SAVE", getattr(webview, "SAVE_DIALOG", 30))
                    res = self._window.create_file_dialog(
                        save_dlg,
                        directory=init_dir,
                        save_filename=default_name,
                        file_types=("LAKRobo6 Robot Model (*.robot.json)", "JSON Files (*.json)", "All files (*.*)")
                    )
                    if not res:
                        return None
                    return res[0] if isinstance(res, (list, tuple)) else str(res)
                except Exception as exc:
                    safe_print(f"[Dialog Error] save_file_dialog: {exc}")
                    return None

            def open_file_dialog(self, directory: str = ""):
                if not self._window:
                    return None
                try:
                    init_dir = directory.strip() if directory and Path(directory.strip()).exists() else str(MODELS_DIR.resolve())
                    Path(init_dir).mkdir(parents=True, exist_ok=True)
                    open_dlg = getattr(getattr(webview, "FileDialog", None), "OPEN", getattr(webview, "OPEN_DIALOG", 10))
                    res = self._window.create_file_dialog(
                        open_dlg,
                        directory=init_dir,
                        allow_multiple=False,
                        file_types=("LAKRobo6 Robot Model (*.robot.json;*.json)", "All files (*.*)")
                    )
                    if not res:
                        return None
                    return res[0] if isinstance(res, (list, tuple)) else str(res)
                except Exception as exc:
                    safe_print(f"[Dialog Error] open_file_dialog: {exc}")
                    return None

            def open_library_folder(self):
                try:
                    target = str(MODELS_DIR.resolve())
                    Path(target).mkdir(parents=True, exist_ok=True)
                    os.startfile(target)
                    return target
                except Exception as exc:
                    safe_print(f"[Dialog Error] open_library_folder: {exc}")
                    return None

        api = DesktopAPI()
        window = webview.create_window(
            title="LAK ROBOTICS - Mo Phong & Lap Trinh Ngoai Tuyen 6-DOF",
            url=app_url,
            width=1440,
            height=900,
            min_size=(1024, 720),
            confirm_close=False,
            text_select=True,
            js_api=api
        )
        api.set_window(window)
        wv_storage = USER_DATA_DIR / "webview_storage"
        wv_storage.mkdir(parents=True, exist_ok=True)
        webview.start(
            debug=os.environ.get("LAKROBO6_DEBUG", "0") == "1",
            private_mode=False,
            storage_path=str(wv_storage.resolve()),
        )
        safe_print("[GUI] Application closed.")
        server.should_exit = True
        server_thread.join(timeout=2.0)
        sys.exit(0)

    except Exception as e:
        safe_print(f"[Fallback] Opening in default browser ({e})...")
        webbrowser.open(app_url)

        try:
            while server_thread.is_alive():
                time.sleep(0.5)
        except KeyboardInterrupt:
            safe_print("\n[Server] Stopped.")
            server.should_exit = True
            server_thread.join(timeout=2.0)
            sys.exit(0)


if __name__ == "__main__":
    try:
        main()
    except SystemExit:
        pass
    except Exception:
        err_msg = traceback.format_exc()
        safe_print(f"[Fatal Error]\n{err_msg}")
        try:
            import ctypes
            ctypes.windll.user32.MessageBoxW(
                0,
                f"Đã xảy ra lỗi khi khởi chạy LAKRobo6 Studio:\n\n{err_msg}\n\nLog: {LOG_FILE}",
                "LAKRobo6 Studio Lỗi",
                0x10
            )
        except Exception:
            pass
        sys.exit(1)
