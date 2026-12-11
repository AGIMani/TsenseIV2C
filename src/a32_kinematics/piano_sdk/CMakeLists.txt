cmake_minimum_required(VERSION 3.22)
project(TsenseIRetargetPiano VERSION 1.1.0 LANGUAGES C CXX ASM)
if(POLICY CMP0135)
  cmake_policy(SET CMP0135 NEW)
endif()
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_C_VISIBILITY_PRESET hidden)
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_VISIBILITY_INLINES_HIDDEN ON)
find_package(Eigen3 3.4 REQUIRED NO_MODULE)
include(FetchContent)

# Use the native C kernels from the same releases as the Python reference.
# FetchContent's source-directory overrides allow offline builds.
FetchContent_Declare(daqp_source
  URL https://files.pythonhosted.org/packages/91/2d/fd713bbd3660d5c5306599dd138a341ff70cff246c7ccffc7a8d586e7004/daqp-0.8.7.tar.gz
  URL_HASH SHA256=62cfd3208a9841ffb6a87d145bce930a0e87ecea802a5ffed5d0146c4b133a54
  SOURCE_SUBDIR _no_project)
FetchContent_Declare(scipy_source
  URL https://files.pythonhosted.org/packages/7a/97/5a3609c4f8d58b039179648e62dd220f89864f56f7357f5d4f45c29eb2cc/scipy-1.17.1.tar.gz
  URL_HASH SHA256=95d8e012d8cb8816c226aef832200b1d45109ed4464303e997c5b13122b297c0
  SOURCE_SUBDIR _no_project)
FetchContent_Declare(yaml_source
  URL https://pyyaml.org/download/libyaml/yaml-0.2.5.tar.gz
  URL_HASH SHA256=c642ae9b75fee120b2d96c712538bd2cf283228d2337df2cf2988e3c02678ef4
  SOURCE_SUBDIR _no_project)
FetchContent_MakeAvailable(daqp_source scipy_source yaml_source)
# The reference daqp 0.8.7 wheel used Red Hat GCC 14.2.1-11. A separately
# built, position-independent archive lets the application use another compiler.
set(TSR_DAQP_ARCHIVE "" CACHE FILEPATH "Optional DAQP 0.8.7 PIC archive built with the reference compiler")
if(TSR_DAQP_ARCHIVE)
  add_library(tsr_daqp STATIC IMPORTED)
  set_target_properties(tsr_daqp PROPERTIES IMPORTED_LOCATION "${TSR_DAQP_ARCHIVE}"
    INTERFACE_INCLUDE_DIRECTORIES "${daqp_source_SOURCE_DIR}/csrc/include")
else()
  file(GLOB daqp_files "${daqp_source_SOURCE_DIR}/csrc/src/*.c")
  add_library(tsr_daqp STATIC ${daqp_files})
  target_include_directories(tsr_daqp PUBLIC "${daqp_source_SOURCE_DIR}/csrc/include")
  target_compile_definitions(tsr_daqp PRIVATE PROFILING)
  if(CMAKE_C_COMPILER_ID STREQUAL "GNU")
    target_compile_options(tsr_daqp PRIVATE -O3 -mtune=generic -march=x86-64 -fno-strict-overflow
      -fassociative-math -fno-signed-zeros -fno-trapping-math)
  endif()
endif()
set(qhull_root "${scipy_source_SOURCE_DIR}/subprojects/qhull_r")
file(GLOB qhull_files "${qhull_root}/libqhull_r/*.c")
add_library(tsr_qhull STATIC ${qhull_files})
target_include_directories(tsr_qhull PUBLIC "${qhull_root}")

file(GLOB yaml_files "${yaml_source_SOURCE_DIR}/src/*.c")
add_library(tsr_yaml STATIC ${yaml_files})
target_include_directories(tsr_yaml PUBLIC "${yaml_source_SOURCE_DIR}/include")
target_compile_definitions(tsr_yaml PUBLIC YAML_DECLARE_STATIC
  PRIVATE YAML_VERSION_STRING="0.2.5" YAML_VERSION_MAJOR=0 YAML_VERSION_MINOR=2 YAML_VERSION_PATCH=5)

# The installed SDK provides the pinned BLAS runtime.
# The two native math kernels reproduce NumPy's x86-64 SIMD dispatch.
FetchContent_Declare(numpy_source
  URL https://files.pythonhosted.org/packages/d7/9f/b8cef5bffa569759033adda9481211426f12f53299629b410340795c2514/numpy-2.4.4.tar.gz
  URL_HASH SHA256=2d390634c5182175533585cc89f3608a4682ccb173cc9bb940b2881c8d6f8fa0
  SOURCE_SUBDIR _no_project)
FetchContent_Declare(tinyxml_source
  URL https://codeload.github.com/leethomason/tinyxml2/tar.gz/refs/tags/10.0.0
  URL_HASH SHA256=3bdf15128ba16686e69bce256cc468e76c7b94ff2c7f391cc5ec09e40bff3839
  SOURCE_SUBDIR _no_project)
FetchContent_MakeAvailable(numpy_source tinyxml_source)
set(svml_dir "${numpy_source_SOURCE_DIR}/numpy/_core/src/umath/svml/linux/avx512")
set(blas_dir "${CMAKE_CURRENT_SOURCE_DIR}/../../../vendor/tsensei-retarget/lib")
add_library(tsensei_retarget_piano SHARED
  "${svml_dir}/svml_z0_exp_d_ha.s" "${svml_dir}/svml_z0_pow_d_ha.s"
  "${tinyxml_source_SOURCE_DIR}/tinyxml2.cpp" urdf.cpp
  numpy_math.cpp c_api.cpp calibration.cpp model.cpp solver.cpp solver_geometry.cpp solver_graph.cpp)
target_compile_features(tsensei_retarget_piano PRIVATE cxx_std_17)
target_compile_definitions(tsensei_retarget_piano PRIVATE TSR_BUILDING_LIBRARY EIGEN_MPL2_ONLY)
target_include_directories(tsensei_retarget_piano PRIVATE "${tinyxml_source_SOURCE_DIR}")
target_link_libraries(tsensei_retarget_piano PRIVATE Eigen3::Eigen tsr_daqp tsr_qhull tsr_yaml
  "${blas_dir}/libscipy_openblas64_-32a4b2a6.so")
target_link_options(tsensei_retarget_piano PRIVATE
  "LINKER:--version-script=${CMAKE_CURRENT_SOURCE_DIR}/exports.map" "LINKER:-z,defs")
set_target_properties(tsensei_retarget_piano PROPERTIES BUILD_WITH_INSTALL_RPATH TRUE
  INSTALL_RPATH "$ORIGIN/../../../vendor/tsensei-retarget/lib")
install(TARGETS tsensei_retarget_piano LIBRARY DESTINATION .)
