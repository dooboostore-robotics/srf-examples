cmake_minimum_required(VERSION 3.25)
project(physical_ai_ws LANGUAGES CXX)

# 리더 (사람이 손으로 움직이는 로봇) → 팔로워. multi-control-ws 와 같은 짜임이고 라이브러리는 ../../libs 만 쓴다
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(SRF_BUILD_TESTS OFF)
set(SRF_BUILD_BENCH OFF)
set(SRF_BUILD_EXAMPLES OFF)
set(SRF_BUILD_VIZ OFF)
set(SRF_BUILD_VIZ_TUI OFF)
set(SRF_BUILD_TOOLS OFF)  # srf::bag 만 (srf 명령은 default-ws 의 ./build.sh tools)
set(_libs ${PROJECT_SOURCE_DIR}/../../libs)
foreach(lib srf-engine srf-mux srf-control srf-tf srf-viz srf-map srf-localization srf-nav srf-manipulation srf opencr-srf lds03-srf realsense-srf)
  add_subdirectory(${_libs}/${lib} ${lib}_build)
endforeach()

# 로봇 스택 (engine/): 실기 · 시뮬이 같이 쓴다 (장치만 바꿔 끼운다)
add_library(physical_ai_engine STATIC engine/engine.cpp engine/nodes/torque/torque_node.cpp engine/nodes/leader_follower/leader_follower_node.cpp)
target_include_directories(physical_ai_engine PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/engine)
target_link_libraries(physical_ai_engine PUBLIC srf_engine::srf_engine srf_control::srf_control opencr_srf::opencr_srf PRIVATE srf_tf::srf_tf srf_mux::srf_mux srf_nav::srf_nav lds03_srf::lds03_srf realsense_srf::realsense_srf)
target_compile_options(physical_ai_engine PRIVATE -Wall -Wextra -Wpedantic)

# 실기 로봇 프로그램
set(PHYSICAL_AI_URDF "${CMAKE_CURRENT_SOURCE_DIR}/../../libs/srf-simulator/data/robots/robotis/turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf")
add_executable(physical_ai_robot engine/main.cpp)
target_link_libraries(physical_ai_robot PRIVATE physical_ai_engine lds03_srf::lds03_srf realsense_srf::realsense_srf srf::bag)
target_compile_definitions(physical_ai_robot PRIVATE PHYSICAL_AI_URDF="${PHYSICAL_AI_URDF}")
target_compile_options(physical_ai_robot PRIVATE -Wall -Wextra -Wpedantic)
if(TARGET realsense_srf::device)  # librealsense2 가 있을 때만
  target_link_libraries(physical_ai_robot PRIVATE realsense_srf::device)
  target_compile_definitions(physical_ai_robot PRIVATE PHYSICAL_AI_HAS_REALSENSE=1)
endif()

# 토크 · 따라가기 켜고 끄기 (SetBool 서비스)
add_executable(physical_ai_set tools/set.cpp)
target_link_libraries(physical_ai_set PRIVATE srf_engine::srf_engine)
target_compile_options(physical_ai_set PRIVATE -Wall -Wextra -Wpedantic)

# PC: 시뮬레이터 · 시험 · 되틀기 · 웹 viz. Pi (ARM) 에서는 만들지 않는다
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|armv.*)$")
  return()
endif()
add_subdirectory(${_libs}/srf-simulator srf_simulator_build)  # 첫 빌드는 MuJoCo 를 받아 빌드한다 (몇 분)
find_package(Qt6 6.4 REQUIRED COMPONENTS Core Gui Widgets OPTIONAL_COMPONENTS OpenGLWidgets)
foreach(lib realsense-srf lds03-srf opencr-srf)  # 시뮬 장치 (srf-simulator · Qt 뒤에)
  add_subdirectory(${_libs}/${lib}/sim ${lib}_sim_build)
endforeach()

add_library(physical_ai_sim STATIC simulator/simulation.cpp simulator/operator.cpp simulator/trial.cpp simulator/replay.cpp simulator/world/physical_ai_world.cpp)
target_include_directories(physical_ai_sim PUBLIC simulator)
target_link_libraries(physical_ai_sim PUBLIC physical_ai_engine srf_simulator::robots srf_simulator::render opencr_srf::sim lds03_srf::sim realsense_srf::sim lds03_srf::lds03_srf
  PRIVATE srf_manipulation::srf_manipulation srf::bag)
target_compile_options(physical_ai_sim PRIVATE -Wall -Wextra -Wpedantic)

foreach(tool trial replay)  # 숫자 표 · 녹화 되틀기
  add_executable(physical_ai_${tool} tools/${tool}.cpp)
  target_link_libraries(physical_ai_${tool} PRIVATE physical_ai_sim)
  target_compile_options(physical_ai_${tool} PRIVATE -Wall -Wextra -Wpedantic)
endforeach()

# 시험 (./run-tests.sh)
add_executable(physical_ai_tests tests/test_leader_follower.cpp tests/test_simulation.cpp ${_libs}/srf-engine/tests/test_main.cpp)
target_include_directories(physical_ai_tests PRIVATE ${_libs}/srf-engine/tests)
target_link_libraries(physical_ai_tests PRIVATE physical_ai_sim)
target_compile_options(physical_ai_tests PRIVATE -Wall -Wextra -Wpedantic)

# 시뮬레이터 (진실 화면 창, --headless 면 창 없이)
add_executable(physical_ai_simulator simulator/main.cpp)
target_link_libraries(physical_ai_simulator PRIVATE physical_ai_sim srf_simulator::scene realsense_srf::sim_qt Qt6::Widgets)
target_compile_definitions(physical_ai_simulator PRIVATE PHYSICAL_AI_ARTIFACTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts")
target_compile_options(physical_ai_simulator PRIVATE -Wall -Wextra -Wpedantic)

# 웹 viz (App 이름 viz)
foreach(lib srf-tf srf-localization realsense-srf lds03-srf opencr-srf)  # 라이브러리마다의 viz/ (두 번 더해도 된다)
  add_subdirectory(${_libs}/${lib}/viz ${lib}_viz_build)
endforeach()
add_executable(physical_ai_viz_web viz/web/main.cpp)
target_link_libraries(physical_ai_viz_web PRIVATE srf_viz::web srf_tf::viz_web srf_localization::viz_web realsense_srf::viz_web lds03_srf::viz_web opencr_srf::viz_web)
target_compile_options(physical_ai_viz_web PRIVATE -Wall -Wextra -Wpedantic)
