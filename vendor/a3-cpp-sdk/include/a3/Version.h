#pragma once

#define A3_SDK_VERSION_MAJOR 2
#define A3_SDK_VERSION_MINOR 0
#define A3_SDK_VERSION_PATCH 0
#define A3_SDK_VERSION "2.0.0"

namespace a3 {

/** This SDK release, not the H7 firmware version. CMake configure overwrites this header. */
inline const char *sdkVersion() noexcept { return A3_SDK_VERSION; }

} // namespace a3
