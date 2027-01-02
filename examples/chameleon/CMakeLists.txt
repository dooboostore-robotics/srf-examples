cmake_minimum_required(VERSION 3.25)
project(chameleon LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# srf libraries: libs/ of this folder (your own repository, git submodules), or ../../libs (this folder inside srf-examples)
set(_libs ${CMAKE_CURRENT_SOURCE_DIR}/libs)
if(NOT EXISTS ${_libs})
  set(_libs ${CMAKE_CURRENT_SOURCE_DIR}/../../libs)
endif()
set(SRF_BUILD_TESTS OFF)
set(SRF_BUILD_BENCH OFF)
set(SRF_BUILD_EXAMPLES OFF)
set(SRF_BUILD_VIZ OFF)      # Qt viewer: not used, the web viewer is
set(SRF_BUILD_VIZ_TUI OFF)
foreach(lib srf-engine srf-mux srf-control srf-tf srf-imu srf-viz srf-teleop srf-map srf-localization srf-point-cloud-reconstruction srf-cartographer srf-nav srf-manipulation opencr-srf lds03-srf realsense-srf srf)
  add_subdirectory(${_libs}/${lib} ${CMAKE_CURRENT_BINARY_DIR}/${lib})
endforeach()

# engine/: every node of the app. real/ and simulator/ run the same one and only plug in different devices
add_library(chameleon_engine STATIC engine/engine.cpp engine/hardware/legs.cpp engine/devices/control/legs_control.cpp engine/devices/sensor/leg_board_imu_sensor.cpp engine/hardware/opencr_leg_board.cpp engine/policy/onnx_policy.cpp engine/policy/policy_folder.cpp engine/nodes/floor/floor_node.cpp engine/nodes/legs/legs_node.cpp engine/nodes/pick/pick_node.cpp engine/nodes/poses/dances.cpp engine/nodes/poses/poses_node.cpp engine/walk/leg.cpp engine/walk/gait.cpp engine/walk/climb.cpp engine/walk/learned_walk.cpp engine/nodes/walk/walk_controller_node.cpp)
target_include_directories(chameleon_engine PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(chameleon_engine PUBLIC srf_engine::srf_engine srf_control::srf_control opencr_srf::opencr_srf lds03_srf::lds03_srf realsense_srf::realsense_srf
  PRIVATE srf_mux::srf_mux srf_imu::srf_imu srf_tf::srf_tf srf_map::srf_map srf_localization::srf_localization srf_cartographer::srf_cartographer srf_nav::srf_nav srf_manipulation::srf_manipulation srf_point_cloud_reconstruction::srf_point_cloud_reconstruction)
target_compile_options(chameleon_engine PRIVATE -Wall -Wextra -Wpedantic)
# ONNX Runtime runs the walk that ml/rl_walk has learned. Without it everything else is built, and only "gait" can be chosen
if(APPLE)
  set(_onnx_root /opt/homebrew/opt/onnxruntime)
else()
  set(_onnx_root "")
endif()
set(ONNXRUNTIME_ROOT "${_onnx_root}" CACHE PATH "the folder of ONNX Runtime (include, lib)")
find_path(CHAMELEON_ONNX_INCLUDE onnxruntime_cxx_api.h HINTS "${ONNXRUNTIME_ROOT}" PATH_SUFFIXES include include/onnxruntime)
find_library(CHAMELEON_ONNX_LIBRARY onnxruntime HINTS "${ONNXRUNTIME_ROOT}" PATH_SUFFIXES lib)
if(CHAMELEON_ONNX_INCLUDE AND CHAMELEON_ONNX_LIBRARY)
  target_include_directories(chameleon_engine PRIVATE ${CHAMELEON_ONNX_INCLUDE})
  target_link_libraries(chameleon_engine PRIVATE ${CHAMELEON_ONNX_LIBRARY})
  target_compile_definitions(chameleon_engine PRIVATE CHAMELEON_HAS_ONNXRUNTIME=1)
else()
  message(STATUS "chameleon: no ONNX Runtime, the learned walk cannot be chosen (tell where it is with ONNXRUNTIME_ROOT)")
endif()

add_executable(chameleon_real real/main.cpp)
target_link_libraries(chameleon_real PRIVATE chameleon_engine)
target_compile_options(chameleon_real PRIVATE -Wall -Wextra -Wpedantic)
if(TARGET realsense_srf::hardware)  # only where librealsense2 is installed
  target_link_libraries(chameleon_real PRIVATE realsense_srf::hardware)
  target_compile_definitions(chameleon_real PRIVATE CHAMELEON_HAS_REALSENSE=1)
endif()

# From here on: the PC. Not built on the robot (ARM Linux)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|armv.*)$")
  return()
endif()
add_subdirectory(${_libs}/srf-simulator ${CMAKE_CURRENT_BINARY_DIR}/srf-simulator)  # the first build fetches and builds MuJoCo (minutes)
find_package(Qt6 6.4 REQUIRED COMPONENTS Core Gui Widgets Xml OPTIONAL_COMPONENTS OpenGLWidgets Multimedia)
if(APPLE AND TARGET WrapOpenGL::WrapOpenGL)  # the macOS SDK has no AGL.framework, but Qt still asks for it
  get_target_property(_gl WrapOpenGL::WrapOpenGL INTERFACE_LINK_LIBRARIES)
  if(_gl)
    list(FILTER _gl EXCLUDE REGEX "AGL")
    set_target_properties(WrapOpenGL::WrapOpenGL PROPERTIES INTERFACE_LINK_LIBRARIES "${_gl}")
  endif()
endif()
foreach(lib realsense-srf lds03-srf opencr-srf)  # the simulated camera and lidar, and the sound of the buzzers (after srf-simulator and Qt)
  add_subdirectory(${_libs}/${lib}/simulator ${CMAKE_CURRENT_BINARY_DIR}/${lib}_simulator)
endforeach()
add_executable(chameleon_simulator simulator/main.cpp simulator/chameleon_body.cpp simulator/hardware/simulated_leg_board.cpp)
target_link_libraries(chameleon_simulator PRIVATE chameleon_engine srf_simulator::robots srf_simulator::assets srf_simulator::scene lds03_srf::simulator realsense_srf::simulator realsense_srf::simulator_qt opencr_srf::simulator_audio Qt6::Widgets Qt6::Xml)
target_compile_options(chameleon_simulator PRIVATE -Wall -Wextra -Wpedantic)

# the web viewer: panels come from the viz/ folder of each library
foreach(lib srf-teleop srf-map srf-tf srf-localization srf-nav realsense-srf lds03-srf)
  add_subdirectory(${_libs}/${lib}/viz ${CMAKE_CURRENT_BINARY_DIR}/${lib}_viz)
endforeach()
add_executable(chameleon_viz_web viz/web/main.cpp)
target_link_libraries(chameleon_viz_web PRIVATE srf_viz::web srf_teleop::viz_web srf_map::viz_web srf_tf::viz_web srf_localization::viz_web srf_nav::viz_web realsense_srf::viz_web lds03_srf::viz_web)
target_include_directories(chameleon_viz_web PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_definitions(chameleon_viz_web PRIVATE CHAMELEON_VIZ_WEB_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/viz/web")
srf_viz_web_library(chameleon_viz_web "${CMAKE_CURRENT_SOURCE_DIR}")  # viz/web/front/*.ts → artifacts/viz/web/chameleon.js
target_compile_options(chameleon_viz_web PRIVATE -Wall -Wextra -Wpedantic)

# tests: ./build.sh tests
get_target_property(SRF_ENGINE_SOURCE_DIR srf_engine SOURCE_DIR)  # the test frame of the engine
add_executable(chameleon_tests tests/test_walk.cpp tests/test_climb.cpp tests/test_learned_walk.cpp tests/test_firmware.cpp tests/test_chameleon_in_simulator.cpp simulator/chameleon_body.cpp simulator/hardware/simulated_leg_board.cpp ${SRF_ENGINE_SOURCE_DIR}/tests/test_main.cpp)
target_include_directories(chameleon_tests PRIVATE ${SRF_ENGINE_SOURCE_DIR}/tests tests/arduino)  # tests/arduino: what the firmware needs of Arduino
target_link_libraries(chameleon_tests PRIVATE chameleon_engine srf_nav::srf_nav srf_manipulation::srf_manipulation srf_simulator::robots lds03_srf::simulator realsense_srf::simulator)
target_compile_definitions(chameleon_tests PRIVATE CHAMELEON_ROOT="${CMAKE_CURRENT_SOURCE_DIR}")
target_compile_options(chameleon_tests PRIVATE -Wall -Wextra -Wpedantic)
