"""Allowlisted, relocatable server bundle with vendored browser runtime.

Excludes logs, recordings, personal screenshots, credentials, virtualenvs,
Qt/control applications, test dependencies and unused hand models.
"""
import argparse
import hashlib
import io
import json
from pathlib import Path
import subprocess
import tarfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
DEPLOY_FILES = ("server.py", "package.py", "deploy.sh", "requirements-server.txt", "requirements-full.txt", "requirements-ubuntu.txt", "DEPLOY.md", "THIRD_PARTY_NOTICES.txt", "APACHE-2.0.txt")


def files(*, full=False):
    if (HERE / "manifest.json").exists() and (HERE / "app").is_dir():
        manifest = json.loads((HERE / "manifest.json").read_text(encoding="utf-8"))
        for relative, checksum in manifest["sha256"].items():
            path = (HERE / relative).resolve()
            if not path.is_relative_to(HERE) or not path.is_file():
                raise ValueError(f"Invalid bundle path: {relative}")
            if hashlib.sha256(path.read_bytes()).hexdigest() != checksum:
                raise ValueError(f"Bundle checksum mismatch: {relative}")
            yield path, relative
        return
    for name in DEPLOY_FILES:
        yield HERE / name, name
    for name in ("a32_platform_integration.md", "A32_NATIVE_SDK.md", "a32_motion_play.md", "a32_integration_validation.md",
                 "a32_motion_recording.md", "a32_connection_diagnostics.md", "a32_joint_ranges.md", "a32_gesture_control_policy.md",
                 "online_webxr_quest3.md", "webxr_quest3_input.md", "leapmotion2_input.md", "realsense_rgbd_input.md", "manus_glove_input.md", "online_control_latency.md", "motion_limits.md"):
        yield ROOT / "docs" / name, "docs/" + name
    for name in ('__init__.py', 'version.py', 'aluminum.js', 'ui-language.js', 'ui-translations.js'):
        path = ROOT / 'online_control/shared' / name
        yield path, 'app/' + path.relative_to(ROOT).as_posix()
    yield ROOT / 'online_control/__init__.py', 'app/online_control/__init__.py'
    shared = ["migration/ubuntu/install-retarget-sdk.sh",
              "src/hand_profiles.py", "src/config_path.py", "src/tracking/wuji_mediapipe.py",
              "src/tracking/webxr.py", "src/tracking/cloudxr.py",
              "src/utils/__init__.py", "src/utils/control_log_catalog.py", "src/utils/control_session_recorder.py", "src/utils/mediapipe_frame.py", "src/utils/comm_diag.py",
              "src/utils/log_control.py", "src/utils/tracker_config.py", "src/utils/control_clock.py", "src/utils/motion_limits.py",
              "online_control/online_motion_track/pipeline_v3_2/pipeline.py", "online_control/online_motion_track/pipeline_v3_2/recording.py",
              "online_control/online_motion_track/pipeline_v3_2/skeleton_angles.py", "hand_landmarker.task",
              "TsenseI_retargeting/__init__.py", "TsenseI_retargeting/toporetarget.py", "TsenseI_retargeting/landmarks.py",
              "tools/hand_control_log_viewer.html", "tools/keypoint_preview_solver.py",
              "tools/keypoint_pose_presets.py", "tools/keypoint_mediapipe_input.py"]
    for relative in shared:
        yield ROOT / relative, "app/" + relative
    for path in sorted((ROOT / "TsenseI_retargeting/fk").glob("*.py")):
        yield path, "app/" + path.relative_to(ROOT).as_posix()
    for name in ("__init__.py", "grouped_ruckig.py"):
        path = ROOT / "online_control/online_motion_track/a30" / name
        yield path, "app/" + path.relative_to(ROOT).as_posix()
    for path in sorted((ROOT / "online_control/online_motion_track/a32").glob("*.py")):
        yield path, "app/" + path.relative_to(ROOT).as_posix()
    for path in sorted((ROOT / "src/a32_driver").rglob("*")):
        if any(part in ("build", "build-linux", "staged", "__pycache__") for part in path.relative_to(ROOT / "src/a32_driver").parts):
            continue
        if path.is_file() and (path.suffix.lower() in (".py", ".json", ".cpp", ".cmake", ".h", ".hpp", ".so", ".sh", ".md") or path.name in ("CMakeLists.txt", "SDK_LICENSE.txt", "a32_tracker")) and "build" not in path.parts:
            yield path, "app/" + path.relative_to(ROOT).as_posix()
    # Native CMake resolves ../../../vendor/a3-cpp-sdk. Include only imported
    # source dependencies and test inputs, never the vendor CAD or binaries.
    sdk = ROOT / "vendor/a3-cpp-sdk"
    source_manifest = json.loads((sdk / "sdk-source.json").read_text(encoding="utf-8"))
    sdk_files = {"CMakeLists.txt", "LICENSE", "CHANGELOG.md", "COMPAT.md", "README.md", "README.en.md",
                 "examples/CommandJson.h", "examples/web_bridge.cpp", "linux/99-a3-h7-cdc.rules"}
    for relative in sorted(source_manifest["files"]):
        path = Path(relative)
        if path.is_absolute() or ".." in path.parts:
            raise ValueError(f"Invalid SDK source path: {relative}")
        if relative in sdk_files or path.parts[0] in ("include", "src", "cmake", "tests"):
            yield sdk / relative, "app/vendor/a3-cpp-sdk/" + relative
    yield sdk / "sdk-source.json", "app/vendor/a3-cpp-sdk/sdk-source.json"
    yield sdk / "README-migration.txt", "app/vendor/a3-cpp-sdk/README-migration.txt"
    # Manus is optional at runtime. Ship only the source/build allowlist; the
    # pinned customer libraries are restored explicitly on the deployment host.
    manus_files = (
        "requirements-manus.txt", "scripts/build_manus.sh", "tools/install_manus_runtime.py",
        "migration/ubuntu/70-manus-hid.rules", "vendor/manussdk/UPSTREAM.md",
        "vendor/manussdk/runtime-manifest.json", "vendor/manussdk/license/license.txt",
        "vendor/manussdk/bindings/python/CMakeLists.txt",
        "vendor/manussdk/bindings/python/src/ManusGlove.hpp",
        "vendor/manussdk/bindings/python/src/ManusGlove.cpp",
        "vendor/manussdk/bindings/python/src/bindings.cpp",
        "vendor/manussdk/bindings/python/tests/test_snapshot.cpp",
        "vendor/manussdk/bindings/python/tests/test_lifecycle.cpp",
        "vendor/manussdk/vendor/manus/include/ManusSDK.h",
        "vendor/manussdk/vendor/manus/include/ManusSDKTypes.h",
        "vendor/manussdk/vendor/manus/include/ManusSDKTypeInitializers.h",
    )
    for relative in manus_files:
        yield ROOT / relative, "app/" + relative
    if full:
        for name in ("__init__.py", "collision.py"):
            path = ROOT / "online_control/online_motion_track/pipeline_v3_0" / name
            yield path, "app/" + path.relative_to(ROOT).as_posix()
    for folder in ("TsenseI_hand_v3_2_withid", "TsenseI_A3.2_withid_piano"):
        for path in sorted((ROOT / "assets/hands" / folder).rglob("*")):
            if path.is_file() and path.suffix.lower() in (".urdf", ".stl", ".yaml", ".xml"):
                yield path, "app/" + path.relative_to(ROOT).as_posix()
    for path in sorted((ROOT / "src/a32_kinematics").glob("*.py")):
        yield path, "app/" + path.relative_to(ROOT).as_posix()
    for name in ("libtsensei_retarget_piano.so", "tinyxml2-LICENSE.txt"):
        path = ROOT / "src/a32_kinematics/piano_sdk" / name
        yield path, "app/" + path.relative_to(ROOT).as_posix()
    for name in ("geometry_inferred.mat",):
        path = ROOT / "src/a32_kinematics/model" / name
        yield path, "app/" + path.relative_to(ROOT).as_posix()
    web = "app/online_control/online_motion_track/"
    yield HERE / "main.py", web + "main.py"
    yield HERE / "feedback.py", web + "feedback.py"
    yield HERE / "command_compensation.py", web + "command_compensation.py"
    yield HERE / "optimized_skeleton.py", web + "optimized_skeleton.py"
    yield HERE / "calibration.py", web + "calibration.py"
    yield HERE / "landmark_filter.py", web + "landmark_filter.py"
    yield HERE / "direct_filter.py", web + "direct_filter.py"
    yield HERE / "safe_trajectory.py", web + "safe_trajectory.py"
    yield HERE / "collision_queries.py", web + "collision_queries.py"
    yield HERE / "webxr_input.py", web + "webxr_input.py"
    yield HERE / "quest_adb_input.py", web + "quest_adb_input.py"
    for name in ("wuji_input.py", "wuji_transport.py", "wuji_sdk_source.py", "source_worker.py", "leapmotion_input.py", "leapmotion_source.py", "leap_camera.py",
                 "realsense_source.py", "rgbd_fusion.py", "rgbd_input.py",
                 "manus_input.py", "manus_source.py", "metric_input.py"):
        yield HERE / name, web + name
    for path in sorted((ROOT / "vendor/realsense-hand-tracking").iterdir()):
        if path.is_file() and path.name not in {'serial-trace.js', 'stream-clock.js'}:
            yield path, "app/" + path.relative_to(ROOT).as_posix()
    yield HERE / "requirements-realsense.txt", "requirements-realsense.txt"
    yield ROOT / "migration/ubuntu/70-hand-realsense.rules", "migration/ubuntu/70-hand-realsense.rules"
    for path in sorted((HERE / "static").rglob("*")):
        if path.is_file():
            yield path, web + path.relative_to(HERE).as_posix()
    vendor = HERE / "node_modules"
    for name in ("three/LICENSE", "three/build/three.module.js", "three/build/three.core.js",
                 "three/examples/jsm/controls/OrbitControls.js", "three/examples/jsm/controls/TransformControls.js", "three/examples/jsm/loaders/STLLoader.js",
                 "@mediapipe/tasks-vision/vision_bundle.mjs", "@mediapipe/tasks-vision/package.json"):
        yield vendor / name, web + "node_modules/" + name
    for path in sorted((vendor / "@mediapipe/tasks-vision/wasm").glob("*")):
        if path.suffix in (".js", ".wasm"):
            yield path, web + "node_modules/" + path.relative_to(vendor).as_posix()
    if full:
        # Runtime-only allowlist: no Qt, user recordings, motion files or keys.
        extra = [
            "online_control/online_motion_track/mink_guard.py",
            "online_control/online_motion_track/pipeline_v2/collision_guard.py",
            "online_control/online_motion_track/pipeline_v2/moveit_style_planner.py",
            "src/physics/__init__.py", "src/physics/mujoco_filter.py",
        ]
        for relative in extra:
            yield ROOT / relative, "app/" + relative



def payloads(*, full=False):
    for path, relative in files(full=full):
        if not path.is_file():
            raise FileNotFoundError(f"Missing {path}; install browser runtime with npm ci first")
        data = path.read_bytes()
        if path.suffix == ".sh":
            data = data.replace(b"\r\n", b"\n")
        yield relative, data


def build(destination, archive=False, *, full=False):
    destination = Path(destination).resolve()
    if not archive and (destination == HERE or destination in HERE.parents or destination.exists()):
        raise ValueError("Stage directory must be new and must not replace source files")
    checksums = {}
    bundle = None
    if archive:
        if destination.exists():
            raise FileExistsError(f"Refusing to replace existing bundle: {destination}")
        destination.parent.mkdir(parents=True, exist_ok=True)
        bundle = tarfile.open(destination, "w:gz")
    else:
        destination.mkdir(parents=True)
    def write(relative, data):
        mode = 0o755 if relative.endswith((".sh", "/bin/a32_tracker")) else 0o644
        if bundle:
            info = tarfile.TarInfo("tsensei-hand-web/" + relative)
            info.size = len(data)
            info.mode = mode
            bundle.addfile(info, io.BytesIO(data))
        else:
            path = destination / relative
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)
            path.chmod(mode)
    try:
        for relative, data in payloads(full=full):
            checksums[relative] = hashlib.sha256(data).hexdigest()
            write(relative, data)
        features = ["v3.2_withid", "TsenseI_A3.2_withid_piano", "a32_native_sdk", "tsensei_retarget_1.1.0"]
        if full:
            features.append("mink")
        write("manifest.json", json.dumps({"application": "TsenseI Hand Web",
              "features": features, "sha256": checksums}, indent=2).encode())
    finally:
        if bundle:
            bundle.close()
    if not archive:
        # Install from the publisher at deployment time. Local staging can reuse
        # an already installed, verified SDK, including when the host is offline.
        app_root = HERE / "app" if (HERE / "manifest.json").is_file() else ROOT
        installed = app_root / "vendor/tsensei-retarget"
        command = ["bash", destination / "app/migration/ubuntu/install-retarget-sdk.sh"]
        if (installed / "README.md").is_file():
            command.append(installed)
        subprocess.run(command, check=True)
    return destination


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--stage", type=Path)
    group.add_argument("--output", type=Path)
    parser.add_argument("--full", action="store_true", help="Include A3.2 with ID Mink and sampled collision safety runtime")
    args = parser.parse_args()
    print(build(args.stage or args.output, archive=args.output is not None, full=args.full))
