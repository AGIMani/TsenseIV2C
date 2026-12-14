# Keep MuJoCo/DAQP out of the hardware writer and the play-only build.
set(daqp_dir "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/daqp")
add_library(a32_daqp STATIC
    "${daqp_dir}/src/api.c" "${daqp_dir}/src/avi.c"
    "${daqp_dir}/src/auxiliary.c" "${daqp_dir}/src/bnb.c"
    "${daqp_dir}/src/daqp.c" "${daqp_dir}/src/daqp_prox.c"
    "${daqp_dir}/src/factorization.c" "${daqp_dir}/src/hierarchical.c"
    "${daqp_dir}/src/utils.c")
set_target_properties(a32_daqp PROPERTIES POSITION_INDEPENDENT_CODE ON C_VISIBILITY_PRESET hidden)
target_include_directories(a32_daqp PUBLIC "${daqp_dir}/include")

file(GLOB mj_lib "${_track_packages}/mujoco/libmujoco.so.*")
if(NOT mj_lib)
    message(FATAL_ERROR "MuJoCo missing in the track environment")
endif()
add_library(a32_mink SHARED api.cpp geometry.cpp projection.cpp sweep.cpp trajectory.cpp)
target_compile_options(a32_mink PRIVATE -Wall -Wextra -Wpedantic -ffp-contract=off)
target_include_directories(a32_mink PRIVATE "${_track_packages}/mujoco/include")
target_link_libraries(a32_mink PRIVATE a32_daqp tracker_ruckig "${mj_lib}")
target_link_options(a32_mink PRIVATE -Wl,--exclude-libs,ALL -Wl,-z,defs)
# Python imports its installed mujoco first, resolving the versioned SONAME.
set_target_properties(a32_mink PROPERTIES LIBRARY_OUTPUT_DIRECTORY "${A32_NATIVE_OUTPUT}"
    CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN YES SKIP_BUILD_RPATH TRUE)

if(BUILD_TESTING)
    add_test(NAME a32_native_mink COMMAND "${CMAKE_COMMAND}" -E env
        "A32_MINK_LIBRARY=$<TARGET_FILE:a32_mink>" "${TRACK_PYTHON}" -B
        "${CMAKE_CURRENT_SOURCE_DIR}/../tests/mink_parity.py")
endif()
