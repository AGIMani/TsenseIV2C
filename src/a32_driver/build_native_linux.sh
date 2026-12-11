#!/usr/bin/env bash
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
build="${A32_NATIVE_BUILD_DIR:-$here/build-linux}"
mkdir -p "$build"
build="$(cd -- "$build" && pwd)"
staged="$build/artifacts"
track_python="${TRACK_PYTHON:-$here/../../.venvs/track/bin/python}"
if [[ -v TRACK_PYTHON && ( -z "$TRACK_PYTHON" || ! -x "$track_python" || ! -f "$track_python" ) ]]; then
    echo "TRACK_PYTHON must name an executable track Python interpreter: $TRACK_PYTHON" >&2
    exit 1
fi
build_tracker="${A32_BUILD_TRACKER:-AUTO}"
case "${build_tracker^^}" in
    AUTO)
        if [[ -x "$track_python" && -f "$track_python" ]]; then build_tracker=ON; else build_tracker=OFF; fi ;;
    ON|OFF) build_tracker="${build_tracker^^}" ;;
    *) echo "A32_BUILD_TRACKER must be ON, OFF or AUTO" >&2; exit 1 ;;
esac
artifacts=(liba32_native.so)
configure=(-S "$here/native_linux" -B "$build" -DCMAKE_BUILD_TYPE=Release
           -DBUILD_TESTING=ON -DA32_NATIVE_OUTPUT="$staged" -DA32_BUILD_TRACKER="$build_tracker")
if [[ "$build_tracker" == ON ]]; then
    if [[ ! -x "$track_python" || ! -f "$track_python" ]]; then
        echo "The native tracking controller requires the track Python environment: $track_python" >&2
        exit 1
    fi
    configure+=(-DTRACK_PYTHON="$track_python")
    artifacts+=(a32_tracker)
    track_mujoco="$("$track_python" -c 'import sysconfig; print(sysconfig.get_path("platlib") + "/mujoco")')"
    export LD_LIBRARY_PATH="$track_mujoco${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
cmake "${configure[@]}"
cmake --build "$build" --parallel
ctest --test-dir "$build" --output-on-failure
mkdir -p "$here/bin"
# Replace the inode only after tests pass. Processes already using the library
# retain their existing mapping instead of seeing a truncated shared object.
for artifact in "${artifacts[@]}"; do
    published="$(mktemp "$here/bin/.$artifact.XXXXXX")"
    trap 'rm -f -- "$published"' EXIT
    install -m 755 "$staged/$artifact" "$published"
    mv -f -- "$published" "$here/bin/$artifact"
done
printf 'Built and tested %s in %s/bin\n' "${artifacts[*]}" "$here"
