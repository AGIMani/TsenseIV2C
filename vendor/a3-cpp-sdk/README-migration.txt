A3.2 original CAD reference

This directory preserves the original left/right URDF files and all 44 STL
meshes referenced by them, plus the upstream SDK license. The bytes were copied
from the original SDK CAD source and verified against the model provenance
hashes before packaging. File hashes are recorded in
migration/ubuntu/vendor-cad-source.json.

The browser uses the reviewed, derived models in assets/hands. These original
CAD files support retained model preparation and independent provenance tests.
No prebuilt SDK executable, Python environment or historical CAD backup is
included here.

tools/prepare_hand_v3_2.py and prepare_hand_v3_2_withid.py use this directory by
default. A32_SDK_ROOT or the with-ID tool's --sdk-root can override it explicitly.
The native Linux hardware backend is in src/a32_driver/native_linux and
src/a32_driver/bin/liba32_native.so; it does not use a Windows SDK binary.

2026-12-11 SDK update: src/, include/, tests/, examples/, webui/ and the
build files are from AGIMani/a3.2_cpp_sdk_v2 version 2.0.0. sdk-source.json
pins the Git commit and records upstream and locally patched hashes. The
project keeps its CAD angle limits and links the SDK into the native adapter.
Upstream dist/ binaries are excluded. See docs/A32_NATIVE_SDK.md in the project.
