cmake_minimum_required(VERSION 3.25)
project(srf_recycling_ws VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# srf core는 프레임워크/노드만 빌드한다 (sim/viz/Qt 없음).
set(SRF_BUILD_TESTS OFF)
set(SRF_BUILD_BENCH OFF)
set(SRF_BUILD_VIZ OFF)
set(SRF_BUILD_EXAMPLES OFF)
add_subdirectory(../../libs/srf-engine engine_build)
add_subdirectory(../../libs/srf-mux srf_mux_build)
add_subdirectory(../../libs/srf-control srf_control_build)
# 주행 (nav2 · navigator · velocity_smoother · collision_monitor) 과 팔 (moveit · arm_servo · arm_chain) 은 엔진 밖 레포 (하위 모듈)
add_subdirectory(../../libs/srf-tf srf_tf_build)
add_subdirectory(../../libs/srf-localization srf_localization_build)
add_subdirectory(../../libs/srf-map srf_map_build)
add_subdirectory(../../libs/srf-point-cloud-reconstruction srf_point_cloud_reconstruction_build)
add_subdirectory(../../libs/srf-nav srf_nav_build)
add_subdirectory(../../libs/srf-cartographer srf_cartographer_build)
add_subdirectory(../../libs/srf-system-agent srf_system_agent_build)
add_subdirectory(../../libs/srf-manipulation srf_manipulation_build)

# 하드웨어 드라이버 (각자 레포 · 하위 모듈): 장치 + 그 장치의 센서/제어 노드
set(SRF_RECYCLING_WS_OPENCR_SRF_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../libs/opencr-srf" CACHE PATH "opencr-srf checkout")
set(SRF_RECYCLING_WS_LDS03_SRF_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../libs/lds03-srf" CACHE PATH "lds03-srf checkout")
set(SRF_RECYCLING_WS_REALSENSE_SRF_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../libs/realsense-srf" CACHE PATH "realsense-srf checkout")
add_subdirectory(${SRF_RECYCLING_WS_OPENCR_SRF_DIR} opencr_srf_build)
add_subdirectory(${SRF_RECYCLING_WS_LDS03_SRF_DIR} lds03_srf_build)
add_subdirectory(${SRF_RECYCLING_WS_REALSENSE_SRF_DIR} realsense_srf_build)  # librealsense2 가 있으면 realsense_srf::hardware 도


set(SRF_RECYCLING_WS_REAL_SOURCES
  real/main.cpp
  real/run.cpp
  engine/engine.cpp
  engine/nodes/status/robot_status_node.cpp
  engine/nodes/mission/mission_manager_node.cpp
  engine/nodes/mission/skills/skills.cpp
  engine/nodes/mission/skills/track.cpp
  engine/nodes/mission/skills/clear.cpp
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
  engine/nodes/nav/nav_cell_planner_node.cpp
)

add_executable(srf_recycling_ws_real ${SRF_RECYCLING_WS_REAL_SOURCES})

target_include_directories(srf_recycling_ws_real PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/engine
  ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(srf_recycling_ws_real PRIVATE srf_engine::srf_engine srf_mux::srf_mux srf_control::srf_control srf_nav::srf_nav srf_cartographer::srf_cartographer srf_point_cloud_reconstruction::srf_point_cloud_reconstruction srf_localization::srf_localization srf_system_agent::srf_system_agent srf_manipulation::srf_manipulation opencr_srf::opencr_srf lds03_srf::lds03_srf realsense_srf::realsense_srf)
# RealSense 장치는 librealsense2 가 있을 때만 (없으면 카메라 없이 빌드 — --no-camera 와 같다)
if(TARGET realsense_srf::hardware)
  target_link_libraries(srf_recycling_ws_real PRIVATE realsense_srf::hardware)
  target_compile_definitions(srf_recycling_ws_real PRIVATE SRF_RECYCLING_WS_HAS_REALSENSE=1)
endif()

# bag 녹화 (--record PATH). srf::bag (libs/srf)은 엔진에만 의존한다.
set(SRF_BUILD_TOOLS OFF)  # srf::bag 만 (srf 명령은 srf 워크스페이스 빌드가 만든다)
add_subdirectory(../../libs/srf srf_build)
target_link_libraries(srf_recycling_ws_real PRIVATE srf::bag)

# ROS 2 브리지 (선택). ROS 2 환경(source /opt/ros/<distro>/setup.bash)에서만 켠다.
option(SRF_RECYCLING_WS_WITH_ROS2 "srf_recycling_ws_real에 ROS 2 브리지를 넣는다 (--ros2로 켬)" OFF)
if(SRF_RECYCLING_WS_WITH_ROS2)
  # ROS 2 브리지는 srf-examples 하위 모듈이 아니다 — 따로 받은 ros2-bridge-srf (기본: srf-examples 옆)
  set(SRF_RECYCLING_WS_ROS2_BRIDGE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../ros2-bridge-srf" CACHE PATH "ros2-bridge-srf checkout")
  if(NOT EXISTS "${SRF_RECYCLING_WS_ROS2_BRIDGE_DIR}/CMakeLists.txt")
    message(FATAL_ERROR "SRF_RECYCLING_WS_WITH_ROS2: git clone https://github.com/dooboostore-robotics/ros2-bridge-srf 를 srf-examples 옆에 두거나 -DSRF_RECYCLING_WS_ROS2_BRIDGE_DIR= 로 위치를 준다")
  endif()
  add_subdirectory(${SRF_RECYCLING_WS_ROS2_BRIDGE_DIR} ros2_bridge_build)
  target_link_libraries(srf_recycling_ws_real PRIVATE ros2_bridge_srf::ros2_bridge_srf)
  target_compile_definitions(srf_recycling_ws_real PRIVATE SRF_RECYCLING_WS_WITH_ROS2=1)
  message(STATUS "srf_recycling_ws: ROS 2 브리지 포함 (--ros2로 켠다)")
endif()
target_compile_definitions(srf_recycling_ws_real PRIVATE
  SRF_RECYCLING_WS_URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/configs/robots/srf_recycling_ws_description/urdf/turtlebot3_manipulation.urdf"
    SRF_RECYCLING_WS_SRDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/configs/robots/srf_recycling_ws_description/srdf/turtlebot3_manipulation.srdf"
  SRF_RECYCLING_WS_ARTIFACTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts"  # App 파일 뿌리 — 로봇 App 폴더 = artifacts/<App 이름>/ (configs · maps · schedule)
  SRF_RECYCLING_WS_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/srf_recycling_ws/configs"
  SRF_RECYCLING_WS_MODELS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/models"
)
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  target_compile_options(srf_recycling_ws_real PRIVATE -Wno-psabi)
endif()
target_compile_options(srf_recycling_ws_real PRIVATE -Wall -Wextra -Wpedantic)

# data-maker Pi 엔진: 같은 engine 라이브러리 소스를 쓰고 main 만 data-maker/engines/engine-pi/main.cpp.
# run_engine(..., true) 가 EngineOptions 노드 조합을 데이터 수집용으로 바꾼다.
set(SRF_RECYCLING_WS_ENGINE_SOURCES ${SRF_RECYCLING_WS_REAL_SOURCES})
list(REMOVE_ITEM SRF_RECYCLING_WS_ENGINE_SOURCES real/main.cpp)
add_executable(srf_recycling_ws_data_engine
  data-maker/engines/engine-pi/main.cpp
  ${SRF_RECYCLING_WS_ENGINE_SOURCES})
foreach(_prop INCLUDE_DIRECTORIES COMPILE_DEFINITIONS COMPILE_OPTIONS LINK_LIBRARIES LINK_OPTIONS)
  get_target_property(_value srf_recycling_ws_real ${_prop})
  if(_value)
    set_target_properties(srf_recycling_ws_data_engine PROPERTIES ${_prop} "${_value}")
  endif()
endforeach()

target_include_directories(srf_recycling_ws_data_engine PRIVATE real)  # run.hpp

# PC 전용 시뮬레이터. Pi(ARM)에서는 타깃을 만들지 않는다.
if(NOT (CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|armv.*)$"))
  # 시뮬레이터 코어는 따로 레포 (srf-simulator, 하위 모듈)
  set(SRF_RECYCLING_WS_SIMULATOR_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../libs/srf-simulator" CACHE PATH "srf-simulator checkout")
  add_subdirectory(${SRF_RECYCLING_WS_SIMULATOR_DIR} simulator_build)
  # 시뮬레이터 버저 소리: Qt Multimedia가 있으면 실제 스피커로 낸다.
  find_package(Qt6 QUIET COMPONENTS Core Gui Widgets OpenGL OpenGLWidgets Multimedia)
  # macOS SDK에는 AGL.framework가 없다. Qt가 WrapOpenGL에 다시 넣는 경우가 있어
  # Multimedia find 이후 한 번 더 걷어낸다 (srf-simulator 쪽 필터와 같은 처리).
  if(APPLE AND TARGET WrapOpenGL::WrapOpenGL)
    get_target_property(_srf_recycling_ws_wrap_libs WrapOpenGL::WrapOpenGL INTERFACE_LINK_LIBRARIES)
    if(_srf_recycling_ws_wrap_libs)
      list(FILTER _srf_recycling_ws_wrap_libs EXCLUDE REGEX "AGL")
      set_target_properties(WrapOpenGL::WrapOpenGL PROPERTIES
        INTERFACE_LINK_LIBRARIES "${_srf_recycling_ws_wrap_libs}")
    endif()
  endif()
  # 하드웨어 레포의 시뮬 플러그인 (srf-simulator · Qt Multimedia 뒤에 더해야 그 타깃을 본다):
  #   RealSense (+ 화면 탭) · LDS-03 · OpenCR (+ 부저 소리)
  add_subdirectory(${SRF_RECYCLING_WS_REALSENSE_SRF_DIR}/simulator realsense_srf_simulator_build)
  add_subdirectory(${SRF_RECYCLING_WS_LDS03_SRF_DIR}/simulator lds03_srf_simulator_build)
  add_subdirectory(${SRF_RECYCLING_WS_OPENCR_SRF_DIR}/simulator opencr_srf_simulator_build)

  # 분리수거 미로 월드 + 3D 카메라 렌더러 (시뮬레이터·테스트·스냅샷 도구가 같이 쓴다)
  add_library(srf_recycling_ws_sim_world STATIC
    simulator/world/recycling_facility_world.cpp
    simulator/world/recycling_world.cpp
    simulator/world/items.cpp)
  target_include_directories(srf_recycling_ws_sim_world PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/simulator)
  # 3D 렌더러 · 텍스처는 srf-simulator (srf_simulator::render — CPU 래스터 + GPU EGL/CGL). 텍스처 생성에 QImage/QPainter 를 쓴다
  target_link_libraries(srf_recycling_ws_sim_world PUBLIC srf_engine::srf_engine srf_map::srf_map srf_simulator::srf_simulator srf_simulator::render srf_simulator::assets srf_simulator::robots Qt6::Gui)  # robots: ArmRobot (WafflePiArm 의 부모) · ArmCollision, assets: 물품 · 벽 · 카펫 (srf-simulator 의 물건 · 월드 파일)
  target_compile_definitions(srf_recycling_ws_sim_world PRIVATE SRF_RECYCLING_WS_APP_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/configs/app.yaml")  # 그 옆의 worlds/ = 월드 파일
  target_compile_options(srf_recycling_ws_sim_world PRIVATE -Wall -Wextra -Wpedantic)
  # SLAM 시험: 떠 있는 시뮬레이터에 붙어 텔레옵으로 돌며 자세 오차 · 지도를 적는다 (simulator/tools/slam_trial_report.py 가 센다)
  add_executable(srf_recycling_ws_slam_trial simulator/tools/slam_trial.cpp)
  target_link_libraries(srf_recycling_ws_slam_trial PRIVATE srf_engine::srf_engine srf_tf::srf_tf srf_map::srf_map srf_nav::srf_nav)
  target_compile_options(srf_recycling_ws_slam_trial PRIVATE -Wall -Wextra -Wpedantic)

  # cartographer (PC): 로봇에 붙어 SLAM 노드만 이 PC 에서 돌린다 — 로봇은 SRF_RECYCLING_WS_SLAM_REMOTE=1 (run-cartographer.sh)
  add_executable(srf_recycling_ws_cartographer cartographer/main.cpp)
  target_include_directories(srf_recycling_ws_cartographer PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/engine)
  target_link_libraries(srf_recycling_ws_cartographer PRIVATE srf_engine::srf_engine srf_tf::srf_tf srf_cartographer::srf_cartographer)
  target_compile_definitions(srf_recycling_ws_cartographer PRIVATE
    SRF_RECYCLING_WS_URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/configs/robots/srf_recycling_ws_description/urdf/turtlebot3_manipulation.urdf")
  target_compile_options(srf_recycling_ws_cartographer PRIVATE -Wall -Wextra -Wpedantic)

  # 헤드리스 스냅샷: 시드·장면 → 카메라 RGB/깊이, 전경, 진실 JSON
  if(TARGET Qt6::Gui)
    add_executable(srf_recycling_ws_snapshot simulator/tools/snapshot.cpp)
    target_include_directories(srf_recycling_ws_snapshot PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/engine)
    target_link_libraries(srf_recycling_ws_snapshot PRIVATE srf_recycling_ws_sim_world Qt6::Gui realsense_srf::realsense_srf realsense_srf::simulator)
    target_compile_definitions(srf_recycling_ws_snapshot PRIVATE
      SRF_RECYCLING_WS_URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/configs/robots/srf_recycling_ws_description/urdf/turtlebot3_manipulation.urdf"
    SRF_RECYCLING_WS_SRDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/configs/robots/srf_recycling_ws_description/srdf/turtlebot3_manipulation.srdf")
    # 헤드리스 학습 데이터 생성기 (VLM): 이미지 + 물품·지도 마커·구역 정답
    add_executable(srf_recycling_ws_dataset simulator/tools/dataset.cpp)
    target_include_directories(srf_recycling_ws_dataset PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/engine)
    target_link_libraries(srf_recycling_ws_dataset PRIVATE srf_recycling_ws_sim_world Qt6::Gui realsense_srf::realsense_srf realsense_srf::simulator)
    target_compile_definitions(srf_recycling_ws_dataset PRIVATE
      SRF_RECYCLING_WS_URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/configs/robots/srf_recycling_ws_description/urdf/turtlebot3_manipulation.urdf"
    SRF_RECYCLING_WS_SRDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/configs/robots/srf_recycling_ws_description/srdf/turtlebot3_manipulation.srdf")
  endif()

  # 헤드리스 VLA 시범 데이터: 조교가 진실값으로 바퀴·팔·그리퍼·부저를 움직이고 관측·행동을 기록
  add_executable(srf_recycling_ws_vla_demos
    simulator/tools/vla_demos.cpp
    engine/nodes/vla/vla_pilot_node.cpp  # --vla: 엔진과 같은 요청 (vla_request · parse_vla_reply)
    engine/nodes/mission/mission_policy.cpp)
  target_link_libraries(srf_recycling_ws_vla_demos PRIVATE opencr_srf::opencr_srf opencr_srf::simulator realsense_srf::realsense_srf realsense_srf::simulator)
  target_include_directories(srf_recycling_ws_vla_demos PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/engine ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/simulator)
  target_link_libraries(srf_recycling_ws_vla_demos PRIVATE srf_engine::srf_engine srf_nav::srf_nav srf_cartographer::srf_cartographer srf_point_cloud_reconstruction::srf_point_cloud_reconstruction srf_localization::srf_localization srf_system_agent::srf_system_agent srf_manipulation::srf_manipulation srf_simulator::srf_simulator srf_simulator::assets
    srf_recycling_ws_sim_world Qt6::Gui Qt6::Widgets)
  target_compile_definitions(srf_recycling_ws_vla_demos PRIVATE
    SRF_RECYCLING_WS_POLICY_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/srf_recycling_ws/configs/policy/mission"
    SRF_RECYCLING_WS_URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/configs/robots/srf_recycling_ws_description/urdf/turtlebot3_manipulation.urdf"
    SRF_RECYCLING_WS_SRDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/configs/robots/srf_recycling_ws_description/srdf/turtlebot3_manipulation.srdf")

  add_executable(srf_recycling_ws_simulator
    simulator/main.cpp
    simulator/panels/arm_panel.cpp
    engine/engine.cpp
    engine/nodes/status/robot_status_node.cpp
    engine/nodes/mission/mission_manager_node.cpp
    engine/nodes/mission/skills/skills.cpp
    engine/nodes/mission/skills/track.cpp
    engine/nodes/mission/skills/clear.cpp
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
    engine/nodes/nav/nav_cell_planner_node.cpp
  )
  # 실기와 같은 드라이버의 센서·제어 노드에 시뮬 대역 장치 (각 하드웨어 레포의 simulator/) 를 끼운다
  target_link_libraries(srf_recycling_ws_simulator PRIVATE opencr_srf::opencr_srf lds03_srf::lds03_srf realsense_srf::realsense_srf realsense_srf::simulator realsense_srf::simulator_qt lds03_srf::simulator opencr_srf::simulator opencr_srf::simulator_audio srf_simulator::scene)
  target_include_directories(srf_recycling_ws_simulator PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/engine
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/simulator)
  if(NOT TARGET srf_simulator::qt)
    message(FATAL_ERROR "srf_recycling_ws_simulator: Qt6 simulator window가 필요하다")
  endif()
  target_link_libraries(srf_recycling_ws_simulator PRIVATE
    srf_engine::srf_engine srf_mux::srf_mux srf_control::srf_control srf_nav::srf_nav srf_cartographer::srf_cartographer srf_point_cloud_reconstruction::srf_point_cloud_reconstruction srf_localization::srf_localization srf_system_agent::srf_system_agent srf_manipulation::srf_manipulation srf_simulator::assets srf_simulator::srf_simulator srf_simulator::qt srf_recycling_ws_sim_world)
  if(TARGET Qt6::OpenGLWidgets)
    target_link_libraries(srf_recycling_ws_simulator PRIVATE Qt6::OpenGLWidgets)
    target_compile_definitions(srf_recycling_ws_simulator PRIVATE SRF_RECYCLING_WS_HAS_OPENGL=1)
    message(STATUS "srf_recycling_ws: GPU(OpenGL) 진실 화면 활성 — GPU가 없으면 CPU로 자동 대체")
  else()
    message(STATUS "srf_recycling_ws: Qt6OpenGLWidgets 없음 — CPU 소프트웨어 렌더러만 사용")
  endif()
  if(TARGET Qt6::Multimedia)  # 부저 소리는 opencr_srf::simulator_audio 가 Qt Multimedia 로 낸다
    message(STATUS "srf_recycling_ws: 시뮬레이터 버저 소리 활성 (Qt6Multimedia)")
  else()
    message(STATUS "srf_recycling_ws: Qt6Multimedia 없음 — 시뮬레이터 버저 소리 비활성")
  endif()
  target_compile_definitions(srf_recycling_ws_simulator PRIVATE
    SRF_RECYCLING_WS_URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/configs/robots/srf_recycling_ws_description/urdf/turtlebot3_manipulation.urdf"
    SRF_RECYCLING_WS_SRDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/configs/robots/srf_recycling_ws_description/srdf/turtlebot3_manipulation.srdf"
    SRF_RECYCLING_WS_ARTIFACTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts"
    SRF_RECYCLING_WS_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/srf_recycling_ws/configs"
    SRF_RECYCLING_WS_MODELS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/models")
  target_compile_options(srf_recycling_ws_simulator PRIVATE -Wall -Wextra -Wpedantic)

  # object-detector: 로봇에 PeerNetwork 로 붙어 토픽만으로 세계를 다시 만든다 (시뮬 ↔ 실기 괴리). PC 전용, 시뮬레이터와 같은 렌더러 · 뷰
  add_executable(srf_recycling_ws_object_detector
    object-detector/main.cpp
    object-detector/scene_view_node.cpp
    object-detector/object_detector_node.cpp
    object-detector/object_marks.cpp
    object-detector/perception.cpp
    engine/nodes/camera/gripper_mask.cpp
    )
  target_include_directories(srf_recycling_ws_object_detector PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/object-detector ${CMAKE_CURRENT_SOURCE_DIR}/simulator ${CMAKE_CURRENT_SOURCE_DIR}/engine)
  target_link_libraries(srf_recycling_ws_object_detector PRIVATE
    srf_recycling_ws_sim_world srf_tf::srf_tf srf_map::srf_map srf_point_cloud_reconstruction::srf_point_cloud_reconstruction srf_simulator::srf_simulator srf_simulator::scene Qt6::Widgets)
  if(TARGET Qt6::OpenGLWidgets)
    target_link_libraries(srf_recycling_ws_object_detector PRIVATE Qt6::OpenGLWidgets)
    target_compile_definitions(srf_recycling_ws_object_detector PRIVATE SRF_RECYCLING_WS_HAS_OPENGL=1)
  endif()
  target_compile_definitions(srf_recycling_ws_object_detector PRIVATE
    SRF_RECYCLING_WS_URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/configs/robots/srf_recycling_ws_description/urdf/turtlebot3_manipulation.urdf"
    SRF_RECYCLING_WS_CALIBRATION_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/srf_recycling_ws/configs")
  target_compile_options(srf_recycling_ws_object_detector PRIVATE -Wall -Wextra -Wpedantic)


  # 데이터 수집기 (Qt): 로봇을 스텝으로 움직이며 D435 color/depth + Pi color 저장.
  add_subdirectory(data-maker data_maker_build)
endif()

# 화면 (viz/web): PC 에서만
if(NOT (CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|armv.*)$"))
  set(SRF_BUILD_VIZ_WEB ON)
  add_subdirectory(../../libs/srf-viz srf_viz_build)
  add_subdirectory(viz/web)
endif()

option(SRF_RECYCLING_WS_BUILD_TESTS "Build srf_recycling_ws tests" ON)
if(SRF_RECYCLING_WS_BUILD_TESTS)
  # 2v: 테스트는 다시 만들면서 하나씩 tests/ 에 더한다 (파일과 그 테스트가 쓰는 소스를 여기에)
  enable_testing()
  add_executable(srf_recycling_ws_tests
    tests/test_nav_cell_planner.cpp
    engine/nodes/nav/nav_cell_planner_node.cpp
    tests/test_mission_manager.cpp
    tests/test_mission_policy.cpp
    tests/test_skills.cpp
    tests/test_vla_pilot.cpp
    engine/nodes/mission/mission_manager_node.cpp
    engine/nodes/mission/skills/skills.cpp
    engine/nodes/mission/skills/track.cpp
    engine/nodes/mission/skills/clear.cpp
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
    ${CMAKE_CURRENT_SOURCE_DIR}/../../libs/srf-engine/tests/test_main.cpp
  )
  target_include_directories(srf_recycling_ws_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/engine
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../../libs/srf-engine/tests
  )
  target_link_libraries(srf_recycling_ws_tests PRIVATE srf_engine::srf_engine srf_nav::srf_nav srf_cartographer::srf_cartographer srf_point_cloud_reconstruction::srf_point_cloud_reconstruction srf_localization::srf_localization srf_system_agent::srf_system_agent srf_manipulation::srf_manipulation realsense_srf::realsense_srf)
  target_compile_definitions(srf_recycling_ws_tests PRIVATE SRF_RECYCLING_WS_POLICY_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/srf_recycling_ws/configs/policy/mission"
    SRF_RECYCLING_WS_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/srf_recycling_ws/configs")
  target_compile_options(srf_recycling_ws_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME srf_recycling_ws_tests COMMAND srf_recycling_ws_tests)
endif()
