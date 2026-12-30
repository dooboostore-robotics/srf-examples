# rl_recycling ws: 분리수거 로봇의 시뮬레이터 + 엔진 (창 없이). 팔 (move_action) 과 주행 (follow_path) 서버 자리에 학습한 정책을 끼운다
#   (설계: libs/srf-gym/docs/design.md 6절). 앱 (rl_recycling), 물체 검출기 (rl_recycling_object_detector), 채점 도구 (rl_recycling_trial), 테스트 (rl_recycling_tests)
#   engine · simulator · object-detector 는 examples/recycling-ws 에서 복사해 왔다 (README.md)
cmake_minimum_required(VERSION 3.25)
project(rl_recycling_ws LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(_libs ${CMAKE_CURRENT_SOURCE_DIR}/../../libs)

set(SRF_BUILD_TESTS OFF)
set(SRF_BUILD_BENCH OFF)
set(SRF_BUILD_EXAMPLES OFF)
set(SRF_BUILD_VIZ OFF)  # 웹 뷰어만 쓴다
set(SRF_BUILD_VIZ_TUI OFF)
foreach(lib srf-engine srf-mux srf-control srf-tf srf-viz srf-teleop srf-map srf-localization srf-nav srf-point-cloud srf-point-cloud-reconstruction srf-cartographer srf-system-agent srf-manipulation opencr-srf lds03-srf realsense-srf srf-simulator)  # srf-simulator: 첫 빌드는 MuJoCo 를 받아 빌드한다 (몇 분)
  add_subdirectory(${_libs}/${lib} ${CMAKE_CURRENT_BINARY_DIR}/${lib})
endforeach()
enable_testing()
find_package(Qt6 6.4 REQUIRED COMPONENTS Core Gui Widgets)
find_package(Qt6 QUIET COMPONENTS OpenGL OpenGLWidgets)
# 드라이버의 시뮬 장치 (srf-simulator 뒤에 더해야 그 타깃을 본다)
foreach(lib realsense-srf lds03-srf opencr-srf)
  add_subdirectory(${_libs}/${lib}/simulator ${CMAKE_CURRENT_BINARY_DIR}/${lib}_simulator)
endforeach()

# ONNX Runtime: default-ws 와 같은 것 (없으면 정책 없이 — PolicyFolder 가 켜지 않는다)
set(RL_RECYCLING_ONNXRUNTIME_ROOT "$ENV{HOME}/opt/onnxruntime-gpu/1.26.0" CACHE PATH "ONNX Runtime vendor root (include/, lib/)")
find_path(RL_RECYCLING_ORT_INCLUDE onnxruntime_cxx_api.h HINTS "${RL_RECYCLING_ONNXRUNTIME_ROOT}" PATH_SUFFIXES include include/onnxruntime)
find_library(RL_RECYCLING_ORT_LIBRARY onnxruntime HINTS "${RL_RECYCLING_ONNXRUNTIME_ROOT}" PATH_SUFFIXES lib)

add_library(rl_recycling_nodes STATIC
  engine/policy/policy_folder.cpp
  engine/policy/nav_observation.cpp
  engine/controllers/rl_nav_controller.cpp
  engine/nodes/rl_pick/rl_pick_node.cpp
  engine/policy/onnx_policy.cpp)
target_include_directories(rl_recycling_nodes PUBLIC engine)
target_link_libraries(rl_recycling_nodes PUBLIC srf_engine::srf_engine srf_nav::srf_nav srf_manipulation::srf_manipulation srf_simulator::robots)
target_compile_options(rl_recycling_nodes PRIVATE -Wall -Wextra -Wpedantic)
if(RL_RECYCLING_ORT_INCLUDE AND RL_RECYCLING_ORT_LIBRARY)
  target_include_directories(rl_recycling_nodes PRIVATE ${RL_RECYCLING_ORT_INCLUDE})
  target_link_libraries(rl_recycling_nodes PUBLIC ${RL_RECYCLING_ORT_LIBRARY})
  target_compile_definitions(rl_recycling_nodes PUBLIC RL_RECYCLING_HAS_ONNXRUNTIME=1)
  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")  # LD_LIBRARY_PATH 의 다른 ONNX Runtime (ROS 2) 이 이기지 않게 (default-ws 와 같다)
    target_link_options(rl_recycling_nodes PUBLIC -Wl,--disable-new-dtags)
  endif()
endif()

add_library(rl_recycling_world STATIC
  simulator/world/recycling_world.cpp
  simulator/world/recycling_facility_world.cpp
  simulator/world/items.cpp)
target_include_directories(rl_recycling_world PUBLIC simulator)
target_link_libraries(rl_recycling_world PUBLIC srf_engine::srf_engine srf_map::srf_map srf_simulator::srf_simulator srf_simulator::render srf_simulator::assets srf_simulator::robots Qt6::Gui)
target_compile_definitions(rl_recycling_world PRIVATE RL_RECYCLING_APP_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/configs/app.yaml")  # 그 옆의 worlds/ = 월드 파일
target_compile_options(rl_recycling_world PRIVATE -Wall -Wextra -Wpedantic)

set(_description ${CMAKE_CURRENT_SOURCE_DIR}/engine/description/rl_recycling_description)
add_library(rl_recycling_engine STATIC
  engine/engine.cpp
  engine/robot_body.cpp
  engine/nodes/status/robot_status_node.cpp
  engine/nodes/mission/mission_manager_node.cpp
  engine/nodes/mission/skills/skills.cpp
  engine/nodes/mission/skills/track.cpp
  engine/nodes/mission/skills/pose.cpp
  engine/nodes/mission/skills/goto.cpp
  engine/nodes/mission/skills/look_around.cpp
  engine/nodes/mission/skills/approach.cpp
  engine/nodes/mission/skills/pick.cpp
  engine/nodes/mission/skills/reorder.cpp
  engine/nodes/mission/skills/recycle.cpp
  engine/nodes/mission/skills/action.cpp
  engine/nodes/mission/skills/drive_track.cpp
  engine/nodes/mission/skills/grip.cpp
  engine/nodes/mission/mission_policy.cpp
  engine/nodes/vla/vla_pilot_node.cpp
  engine/nodes/camera/gripper_mask.cpp
  engine/nodes/nav/nav_cell_planner_node.cpp)
target_include_directories(rl_recycling_engine PUBLIC engine)
target_link_libraries(rl_recycling_engine PUBLIC srf_engine::srf_engine srf_mux::srf_mux srf_control::srf_control srf_nav::srf_nav srf_map::srf_map
  srf_cartographer::srf_cartographer srf_point_cloud_reconstruction::srf_point_cloud_reconstruction srf_localization::srf_localization
  srf_system_agent::srf_system_agent srf_manipulation::srf_manipulation opencr_srf::opencr_srf lds03_srf::lds03_srf realsense_srf::realsense_srf)
target_compile_definitions(rl_recycling_engine PUBLIC
  RL_RECYCLING_URDF_PATH="${_description}/urdf/turtlebot3_manipulation.urdf"
  RL_RECYCLING_SRDF_PATH="${_description}/srdf/turtlebot3_manipulation.srdf"
  RL_RECYCLING_ARTIFACTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts"
  RL_RECYCLING_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/rl_recycling/configs")
target_compile_options(rl_recycling_engine PRIVATE -Wall -Wextra -Wpedantic)

add_executable(rl_recycling simulator/main.cpp)
target_link_libraries(rl_recycling PRIVATE rl_recycling_nodes rl_recycling_world rl_recycling_engine opencr_srf::simulator lds03_srf::simulator realsense_srf::simulator)
target_compile_definitions(rl_recycling PRIVATE
  RL_RECYCLING_PARAMS="${CMAKE_CURRENT_SOURCE_DIR}/configs/rl_recycling.yaml"
  RL_RECYCLING_APP_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/configs/app.yaml")
target_compile_options(rl_recycling PRIVATE -Wall -Wextra -Wpedantic)

# 물체 검출기: 로봇 (앱) 에 붙어 YOLO 종류 · 3D 형태 마커를 낸다 (PC)
add_executable(rl_recycling_object_detector
  object-detector/main.cpp
  object-detector/scene_view_node.cpp
  object-detector/object_detector_node.cpp
  object-detector/object_marks.cpp
  object-detector/perception.cpp
  engine/nodes/camera/gripper_mask.cpp
  engine/robot_body.cpp)
target_include_directories(rl_recycling_object_detector PRIVATE object-detector engine)
target_link_libraries(rl_recycling_object_detector PRIVATE rl_recycling_world srf_tf::srf_tf srf_map::srf_map
  srf_point_cloud_reconstruction::srf_point_cloud_reconstruction srf_simulator::srf_simulator srf_simulator::scene Qt6::Widgets)
if(TARGET Qt6::OpenGLWidgets)
  target_link_libraries(rl_recycling_object_detector PRIVATE Qt6::OpenGLWidgets)
  target_compile_definitions(rl_recycling_object_detector PRIVATE RL_RECYCLING_HAS_OPENGL=1)
endif()
target_compile_definitions(rl_recycling_object_detector PRIVATE
  RL_RECYCLING_URDF_PATH="${_description}/urdf/turtlebot3_manipulation.urdf"
  RL_RECYCLING_CALIBRATION_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/rl_recycling/configs"
  RL_RECYCLING_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/rl_recycling/configs")
target_compile_options(rl_recycling_object_detector PRIVATE -Wall -Wextra -Wpedantic)

# 재는 도구 (ctest 가 아니다): 떠 있는 앱 (원래 recycling-ws 시뮬레이터 · rl_recycling 둘 다) 에 붙어 같은 물건 자리로 집기를 시킨다
add_executable(rl_recycling_trial tools/trial.cpp)
target_include_directories(rl_recycling_trial PRIVATE engine)
target_link_libraries(rl_recycling_trial PRIVATE srf_engine::srf_engine srf_map::srf_map srf_tf::srf_tf srf_nav::srf_nav srf_manipulation::srf_manipulation)
target_compile_options(rl_recycling_trial PRIVATE -Wall -Wextra -Wpedantic)

add_executable(rl_recycling_tests ${_libs}/srf-engine/tests/test_main.cpp tests/test_policy_folder.cpp tests/test_rl_pick_node.cpp tests/test_rl_nav_controller.cpp
  tests/test_mission_manager.cpp tests/test_mission_policy.cpp tests/test_nav_cell_planner.cpp tests/test_skills.cpp tests/test_vla_pilot.cpp tests/test_robot_body.cpp tests/test_robot_status_node.cpp tests/test_items.cpp)
target_include_directories(rl_recycling_tests PRIVATE ${_libs}/srf-engine/tests)
target_compile_options(rl_recycling_tests PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME rl_recycling_tests COMMAND rl_recycling_tests)
target_link_libraries(rl_recycling_tests PRIVATE rl_recycling_nodes rl_recycling_engine rl_recycling_world)
# CPU 로: ONNX Runtime 1.26.0 의 CUDA 장치를 쓴 프로세스는 끝날 때 (exit) 자주 죽는다 (corrupted double-linked list)
set_tests_properties(rl_recycling_tests PROPERTIES ENVIRONMENT "CUDA_VISIBLE_DEVICES=")
target_compile_definitions(rl_recycling_tests PRIVATE
  RL_RECYCLING_POLICY_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/rl_recycling/configs/policy/mission"
  RL_RECYCLING_FIXTURES="${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures"
  RL_RECYCLING_URDF="${_description}/urdf/turtlebot3_manipulation.urdf"
  RL_RECYCLING_APP_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/configs/app.yaml"
  RL_RECYCLING_SRDF="${_description}/srdf/turtlebot3_manipulation.srdf")

add_subdirectory(viz/web)  # 웹 화면 (run-viz-web.sh)
srf_engine_translations(rl_recycling_viz_web)  # artifacts/lang
