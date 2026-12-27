"""
Prepares clean release assets under build/ before running PyInstaller:
1. build/release_frontend/ — copies frontend/ and rewrites CDN Three.js URLs to local vendor/
   when frontend/vendor/*.js are present (so the .exe works 100% offline).
2. build/default_user_data/ — copies default robot model STLs, DH table, link offsets,
   TCP offset, active_state.json, and motor_settings.json while stripping internal test
   waypoints, saved_trajectories, and bulky test workcell_objects.
"""
import argparse
import json
import shutil
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
FRONTEND_SRC = REPO_ROOT / "frontend"
USER_DATA_SRC = REPO_ROOT / "user_data"
BUILD_DIR = REPO_ROOT / "build"
FRONTEND_OUT = BUILD_DIR / "release_frontend"
DATA_OUT = BUILD_DIR / "default_user_data"

CDN_TO_VENDOR = {
    "https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js": "vendor/three.min.js",
    "https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/controls/OrbitControls.js": "vendor/OrbitControls.js",
    "https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/controls/TransformControls.js": "vendor/TransformControls.js",
    "https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/loaders/STLLoader.js": "vendor/STLLoader.js",
}


def prepare_frontend() -> bool:
    if FRONTEND_OUT.exists():
        shutil.rmtree(FRONTEND_OUT)
    shutil.copytree(FRONTEND_SRC, FRONTEND_OUT)

    vendor_dir = FRONTEND_OUT / "vendor"
    required_files = [Path(v).name for v in CDN_TO_VENDOR.values()]
    has_all_vendor = vendor_dir.exists() and all(
        (vendor_dir / name).exists() and (vendor_dir / name).stat().st_size > 1024
        for name in required_files
    )

    if has_all_vendor:
        index_file = FRONTEND_OUT / "index.html"
        html = index_file.read_text(encoding="utf-8")
        for cdn_url, local_rel in CDN_TO_VENDOR.items():
            html = html.replace(cdn_url, local_rel)
        index_file.write_text(html, encoding="utf-8")
        print("[Prepare] Frontend staged with LOCAL OFFLINE Three.js vendor files.")
        return True

    print("[Prepare] WARNING: frontend/vendor/*.js missing — staged frontend still uses CDN!")
    return False


def prepare_default_user_data(keep_test_data: bool = False):
    if DATA_OUT.exists():
        shutil.rmtree(DATA_OUT)
    DATA_OUT.mkdir(parents=True, exist_ok=True)

    # Copy active_state.json (always pointing to lakrobo6_default for clean install)
    (DATA_OUT / "active_state.json").write_text(
        json.dumps({"active_model_id": "lakrobo6_default"}, indent=2),
        encoding="utf-8",
    )

    # Copy motor_settings.json if present
    motor_src = USER_DATA_SRC / "motor_settings.json"
    if motor_src.exists():
        shutil.copy2(motor_src, DATA_OUT / "motor_settings.json")

    # Copy built-in Tool Library (library.json + tool STLs)
    tools_src = USER_DATA_SRC / "tools"
    if tools_src.exists():
        shutil.copytree(tools_src, DATA_OUT / "tools")
        print("[Prepare] Built-in Tool Library staged.")

    # Copy lakrobo6_default model (STLs + cleaned model.json)
    model_src = USER_DATA_SRC / "robot_models" / "lakrobo6_default"
    model_dst = DATA_OUT / "robot_models" / "lakrobo6_default"
    if model_src.exists():
        model_dst.mkdir(parents=True, exist_ok=True)
        stl_src = model_src / "stls"
        if stl_src.exists():
            shutil.copytree(stl_src, model_dst / "stls")
        wc_src = model_src / "workcell"
        if keep_test_data and wc_src.exists():
            shutil.copytree(wc_src, model_dst / "workcell")

        meta_src = model_src / "model.json"
        if meta_src.exists():
            meta = json.loads(meta_src.read_text(encoding="utf-8"))
            if not keep_test_data:
                meta["workcell_objects"] = []
                meta["waypoints"] = []
                meta["saved_trajectories"] = []
            (model_dst / "model.json").write_text(
                json.dumps(meta, indent=2, ensure_ascii=False),
                encoding="utf-8",
            )
            mode = "full (with test data)" if keep_test_data else "clean (no test waypoints/workcell)"
            print(f"[Prepare] Default robot model staged ({mode}).")


def main():
    parser = argparse.ArgumentParser(description="Prepare clean LAKRobo6 release assets.")
    parser.add_argument("--keep-test-data", action="store_true", help="Keep waypoints/workcell in default model.json")
    parser.add_argument("--require-offline", action="store_true", help="Fail if frontend/vendor/*.js are missing")
    args = parser.parse_args()

    has_vendor = prepare_frontend()
    if args.require_offline and not has_vendor:
        raise SystemExit("ERROR: Missing offline Three.js files. Run packaging/download_vendor.ps1 first.")

    prepare_default_user_data(keep_test_data=args.keep_test_data)
    print(f"[Prepare] Done.\n  Frontend: {FRONTEND_OUT}\n  Data:     {DATA_OUT}")


if __name__ == "__main__":
    main()
