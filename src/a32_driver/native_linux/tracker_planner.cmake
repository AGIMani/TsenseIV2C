# Both the tracker and its separate Mink planner use the local track Ruckig wheel.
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
add_library(tracker_planner STATIC "${CMAKE_CURRENT_LIST_DIR}/tracker_planner.cpp")
target_link_libraries(tracker_planner PRIVATE tracker_ruckig A3::a3_sdk)
target_compile_options(tracker_planner PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(tracker_planner PUBLIC "${CMAKE_CURRENT_LIST_DIR}")

if(BUILD_TESTING)
  add_executable(tracker_planner_probe "${CMAKE_CURRENT_LIST_DIR}/tests/tracker_planner_probe.cpp")
  target_link_libraries(tracker_planner_probe PRIVATE tracker_planner)
  add_test(NAME tracker_planner_parity COMMAND "${TRACK_PYTHON}"
    "${CMAKE_CURRENT_LIST_DIR}/tests/tracker_planner_parity.py" "$<TARGET_FILE:tracker_planner_probe>")
endif()
