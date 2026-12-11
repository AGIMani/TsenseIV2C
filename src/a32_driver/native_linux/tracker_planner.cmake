# Both C++ interfaces are provided by the pinned track wheels; the play venv
# has a different dependency set. Building here does not initialize Python or
# load extension modules in the motor process.
set(TRACK_PYTHON "${CMAKE_CURRENT_LIST_DIR}/../../../.venvs/track/bin/python" CACHE FILEPATH "Python interpreter of the track environment")
execute_process(COMMAND "${TRACK_PYTHON}" -c
  "import sysconfig; print(sysconfig.get_path('platlib'))"
  RESULT_VARIABLE _track_status OUTPUT_VARIABLE _track_packages OUTPUT_STRIP_TRAILING_WHITESPACE)
if(NOT _track_status EQUAL 0)
  message(FATAL_ERROR "Install the track environment before building the A3.2 control service, or set TRACK_PYTHON")
endif()
# The wheel's exported ruckig::ruckig enables its optional cloud waypoint
# client. This process only uses the local fixed-DOF position OTG.
find_library(_track_ruckig NAMES ruckig PATHS "${_track_packages}/lib64" "${_track_packages}/lib" NO_DEFAULT_PATH)
if(NOT _track_ruckig OR NOT EXISTS "${_track_packages}/include/ruckig/ruckig.hpp")
  message(FATAL_ERROR "The track Ruckig wheel must provide its local headers and static library")
endif()
add_library(tracker_ruckig STATIC IMPORTED)
set_target_properties(tracker_ruckig PROPERTIES IMPORTED_LOCATION "${_track_ruckig}"
  INTERFACE_INCLUDE_DIRECTORIES "${_track_packages}/include" INTERFACE_COMPILE_FEATURES cxx_std_20)
set(TRACK_MUJOCO_DIR "${_track_packages}/mujoco")
file(GLOB _track_mujoco_libraries "${TRACK_MUJOCO_DIR}/libmujoco.so.*")
list(LENGTH _track_mujoco_libraries _track_nlibs)
if(NOT _track_nlibs EQUAL 1 OR NOT EXISTS "${TRACK_MUJOCO_DIR}/include/mujoco/mujoco.h")
  message(FATAL_ERROR "The track MuJoCo wheel must provide headers and its matching Linux library")
endif()
add_library(tracker_mujoco SHARED IMPORTED)
set_target_properties(tracker_mujoco PROPERTIES
  IMPORTED_LOCATION "${_track_mujoco_libraries}" INTERFACE_INCLUDE_DIRECTORIES "${TRACK_MUJOCO_DIR}/include")
add_library(tracker_planner STATIC "${CMAKE_CURRENT_LIST_DIR}/tracker_planner.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/tracker_planner_clearance.cpp")
target_link_libraries(tracker_planner PRIVATE tracker_ruckig tracker_mujoco A3::a3_sdk)
target_compile_options(tracker_planner PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(tracker_planner PUBLIC "${CMAKE_CURRENT_LIST_DIR}")

if(BUILD_TESTING)
  add_executable(tracker_planner_probe "${CMAKE_CURRENT_LIST_DIR}/tests/tracker_planner_probe.cpp")
  target_link_libraries(tracker_planner_probe PRIVATE tracker_planner)
  add_test(NAME tracker_planner_parity COMMAND "${TRACK_PYTHON}"
    "${CMAKE_CURRENT_LIST_DIR}/tests/tracker_planner_parity.py" "$<TARGET_FILE:tracker_planner_probe>")
endif()
