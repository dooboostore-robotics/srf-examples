# openarm: OpenArm 의 두 팔을 srf 로 보고 움직인다. ROS 노드는 없다: 진짜 팔은 CAN 으로 (openarm-srf)
#   robot/ 진짜 팔   simulator/ 물리 속의 팔   engine/ 둘이 같이 쓰는 노드들과 충돌 검사, 와이파이로 붙는 아이폰 (phones/) 과 폰으로 팔 움직이기 (teleop/)   viz/ 화면 셋 (web · qt · tui) 과 같이 쓰는 것 (core)   tools/ 관절 옮기기 (move)   tests/ 시험
#   독립 프로젝트: tests/CMakeLists.txt 에 넣지 않고 이 폴더만으로 빌드한다 (./build.sh)
cmake_minimum_required(VERSION 3.25)
project(openarm LANGUAGES C CXX)  # C: 물리 (MuJoCo)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(_libs ${CMAKE_CURRENT_SOURCE_DIR}/../../libs)

option(OPENARM_BUILD_VIZ_QT "Qt 화면 (viz/qt)" OFF)
option(OPENARM_BUILD_VIZ_TUI "터미널 화면 (viz/tui)" OFF)
set(SRF_BUILD_TESTS OFF)
set(SRF_BUILD_BENCH OFF)
set(SRF_BUILD_EXAMPLES OFF)
set(SRF_BUILD_VIZ ${OPENARM_BUILD_VIZ_QT})
set(SRF_BUILD_VIZ_TUI ${OPENARM_BUILD_VIZ_TUI})
set(SRF_BUILD_TOOLS OFF)
set(BUILD_TESTING OFF)
foreach(lib srf-engine srf-tf srf-viz srf-control srf-manipulation opencr-srf openarm-srf iphone-srf srf-simulator)  # opencr-srf: E-STOP 노드만
  add_subdirectory(${_libs}/${lib} ${CMAKE_CURRENT_BINARY_DIR}/${lib})
endforeach()

# 로봇의 노드들과 충돌 검사: 진짜 팔과 시뮬레이터가 같이 쓴다
add_library(openarm_engine STATIC engine/nodes/arm_controller_node.cpp engine/robot.cpp)
target_include_directories(openarm_engine PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(openarm_engine PUBLIC openarm_srf::arms srf_control::srf_control PRIVATE opencr_srf::opencr_srf srf_tf::srf_tf)
target_compile_options(openarm_engine PRIVATE -Wall -Wextra -Wpedantic)

# 아이폰: 받는 것 (engine/teleop/phones.hpp) 과 그것으로 팔을 움직이는 것 (engine/nodes/iphone_imu_arm_teleop_node.hpp). robot 과 simulator 의 App 안에서 돈다
add_library(openarm_teleop STATIC engine/teleop/phones.cpp engine/teleop/phone_calibration.cpp engine/teleop/phone_push.cpp engine/teleop/phone_turn.cpp engine/teleop/phone_arm.cpp engine/nodes/iphone_imu_arm_teleop_node.cpp engine/teleop/phone_teleop.cpp)
target_link_libraries(openarm_teleop PUBLIC openarm_engine iphone_srf::iphone_srf)
target_compile_options(openarm_teleop PRIVATE -Wall -Wextra -Wpedantic)

if(TARGET openarm_srf::hardware)  # 진짜 팔 (리눅스)
  add_executable(robot robot/main.cpp)
  target_link_libraries(robot PRIVATE openarm_teleop openarm_srf::hardware)
  target_compile_options(robot PRIVATE -Wall -Wextra -Wpedantic)
endif()

# 화면: 두 팔의 것은 openarm-srf/viz, 여기는 폰으로 팔 움직이기 (viz/core/phone_teleop_model.hpp) 와 main 뿐
add_subdirectory(${_libs}/openarm-srf/viz ${CMAKE_CURRENT_BINARY_DIR}/openarm-srf_viz)
add_library(openarm_viz STATIC viz/core/phone_teleop_model.cpp)
target_include_directories(openarm_viz PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(openarm_viz PUBLIC openarm_srf::viz_core)
target_compile_options(openarm_viz PRIVATE -Wall -Wextra -Wpedantic)

# 시험: ./run-tests.sh
get_target_property(SRF_ENGINE_SOURCE_DIR srf_engine SOURCE_DIR)  # 엔진의 시험 틀
add_executable(openarm_tests tests/test_arm_check.cpp tests/test_arm_mover.cpp tests/test_arm_controller.cpp tests/test_arm_teleop.cpp tests/test_iphone_imu_arm_teleop.cpp tests/test_phones.cpp tests/test_phone_teleop_model.cpp ${SRF_ENGINE_SOURCE_DIR}/tests/test_main.cpp)
target_include_directories(openarm_tests PRIVATE ${SRF_ENGINE_SOURCE_DIR}/tests)
target_link_libraries(openarm_tests PRIVATE openarm_teleop openarm_viz openarm_srf::viz_web)
target_compile_options(openarm_tests PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(openarm_tests PRIVATE OPENARM_LANG="${CMAKE_CURRENT_SOURCE_DIR}/configs/lang")
add_subdirectory(${_libs}/openarm-srf/simulator ${CMAKE_CURRENT_BINARY_DIR}/openarm-srf_simulator)
add_executable(simulator simulator/main.cpp simulator/truth_window.cpp)
target_link_libraries(simulator PRIVATE openarm_teleop openarm_srf::simulator srf_simulator::robots srf_simulator::scene)
target_compile_options(simulator PRIVATE -Wall -Wextra -Wpedantic)

foreach(tool move lifecycle)
  add_executable(${tool} tools/${tool}.cpp)
  target_link_libraries(${tool} PRIVATE srf_engine::srf_engine)
  target_compile_options(${tool} PRIVATE -Wall -Wextra -Wpedantic)
endforeach()
target_link_libraries(move PRIVATE openarm_srf::arms)  # configs/arms.yaml

add_subdirectory(${_libs}/srf-tf/viz ${CMAKE_CURRENT_BINARY_DIR}/srf-tf_viz)
add_subdirectory(${_libs}/iphone-srf/viz ${CMAKE_CURRENT_BINARY_DIR}/iphone-srf_viz)
add_subdirectory(${_libs}/browser-srf/viz ${CMAKE_CURRENT_BINARY_DIR}/browser-srf_viz)
add_executable(viz_web viz/web/main.cpp viz/web/iphone_imu_arm_teleop_web_plugin.cpp)
target_include_directories(viz_web PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(viz_web PRIVATE openarm_viz openarm_srf::viz_web srf_viz::web srf_tf::viz_web iphone_srf::viz_web browser_srf::viz_web)
target_compile_definitions(viz_web PRIVATE OPENARM_VIZ_WEB_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/viz/web")
srf_viz_web_library(viz_web "${CMAKE_CURRENT_SOURCE_DIR}")  # viz/web/front/*.ts → artifacts/viz/web/openarm.js
target_compile_options(viz_web PRIVATE -Wall -Wextra -Wpedantic)
if(OPENARM_BUILD_VIZ_QT AND TARGET srf_viz::qt)
  add_library(openarm_viz_qt STATIC viz/qt/teleop/teleop_qt_plugin.cpp
    viz/qt/teleop/teleop_view.cpp viz/qt/teleop/teleop_arms.cpp viz/qt/teleop/phone_motion_view.cpp viz/qt/teleop/calibration_guide.cpp viz/qt/teleop/calibration_figure.cpp viz/qt/teleop/dial_slider.cpp)
  target_link_libraries(openarm_viz_qt PUBLIC openarm_viz openarm_srf::viz_qt)
  add_executable(viz_qt viz/qt/main.cpp)
  target_link_libraries(viz_qt PRIVATE openarm_viz_qt srf_viz::qt_plugins srf_tf::viz_qt iphone_srf::viz_qt)
  target_sources(openarm_tests PRIVATE tests/test_arms_panel.cpp tests/test_arm_handle.cpp)
  target_link_libraries(openarm_tests PRIVATE openarm_viz_qt)
  foreach(target openarm_viz_qt viz_qt)
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
  endforeach()
endif()
if(OPENARM_BUILD_VIZ_TUI AND TARGET srf_viz::features_tui)
  add_executable(viz_tui viz/tui/main.cpp)
  target_link_libraries(viz_tui PRIVATE openarm_viz openarm_srf::viz_tui srf_tf::viz_tui iphone_srf::viz_tui)
  target_sources(openarm_tests PRIVATE tests/test_arms_page.cpp)
  target_link_libraries(openarm_tests PRIVATE openarm_srf::viz_tui)
  target_compile_options(viz_tui PRIVATE -Wall -Wextra -Wpedantic)
endif()
