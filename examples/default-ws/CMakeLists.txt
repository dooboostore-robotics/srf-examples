cmake_minimum_required(VERSION 3.25)
project(srf_default_ws VERSION 0.1.0 LANGUAGES CXX)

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
add_subdirectory(../../libs/srf-nav srf_nav_build)
add_subdirectory(../../libs/srf-cartographer srf_cartographer_build)
add_subdirectory(../../libs/srf-manipulation srf_manipulation_build)

# 하드웨어 드라이버 (각자 레포 · 하위 모듈): 장치 + 그 장치의 센서/제어 노드
set(SRF_DEFAULT_WS_OPENCR_SRF_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../libs/opencr-srf" CACHE PATH "opencr-srf checkout")
set(SRF_DEFAULT_WS_LDS03_SRF_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../libs/lds03-srf" CACHE PATH "lds03-srf checkout")
set(SRF_DEFAULT_WS_REALSENSE_SRF_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../libs/realsense-srf" CACHE PATH "realsense-srf checkout")
add_subdirectory(${SRF_DEFAULT_WS_OPENCR_SRF_DIR} opencr_srf_build)
add_subdirectory(${SRF_DEFAULT_WS_LDS03_SRF_DIR} lds03_srf_build)
add_subdirectory(${SRF_DEFAULT_WS_REALSENSE_SRF_DIR} realsense_srf_build)  # librealsense2 가 있으면 realsense_srf::hardware 도

# 실기 D435 물체 검출. OpenCV가 없으면 GraspDetectorNode는 no-op으로 빌드된다.
find_package(OpenCV QUIET COMPONENTS core imgproc imgcodecs)

set(SRF_DEFAULT_WS_REAL_SOURCES
  real/main.cpp
  engine/engine.cpp
  engine/nodes/robot_status/robot_status_node.cpp
  engine/nodes/llm_input/llm_input_node.cpp
  engine/nodes/llm_input/llm_client.cpp
  engine/nodes/llm_input/llm_plan.cpp
  engine/nodes/llm_input/command_rules.cpp
  engine/nodes/vla/vla_node.cpp
  engine/nodes/vlm/vlm_node.cpp
  engine/nodes/pick_place/pick_place_node.cpp
  engine/nodes/nav_behavior/nav_behavior_node.cpp
  engine/nodes/grasp_detector/grasp_detector_node.cpp
  engine/nodes/ai_context/ai_context_node.cpp
)


# RL nav: ONNX Runtime을 찾으면 GPU(CUDA/CoreML) → CPU 순으로 쓴다.
# 못 찾아도 RL 컨트롤러 플러그인은 빌드한다. 정책 없이 fallback 컨트롤러로 주행하고
# diagnostics에 onnxruntime=false를 남긴다.
option(SRF_DEFAULT_WS_BUILD_RL_NAV "Build ONNX RL navigation controller" ON)
if(DEFINED ENV{ONNXRUNTIME_ROOT} AND EXISTS "$ENV{ONNXRUNTIME_ROOT}")
  set(_srf_default_ws_ort_default "$ENV{ONNXRUNTIME_ROOT}")
elseif(EXISTS "$ENV{HOME}/opt/onnxruntime-gpu/1.26.0")
  set(_srf_default_ws_ort_default "$ENV{HOME}/opt/onnxruntime-gpu/1.26.0")
else()
  set(_srf_default_ws_ort_default "")
endif()
set(SRF_DEFAULT_WS_ONNXRUNTIME_ROOT "${_srf_default_ws_ort_default}" CACHE PATH
    "ONNX Runtime vendor root (include/, lib/)")
set(SRF_DEFAULT_WS_RL_NAV_FOUND OFF)
if(SRF_DEFAULT_WS_BUILD_RL_NAV)
  list(APPEND SRF_DEFAULT_WS_REAL_SOURCES
    engine/policy/onnx_policy.cpp
    engine/nodes/rl_nav/rl_nav_controller.cpp)
  find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h
    HINTS "${SRF_DEFAULT_WS_ONNXRUNTIME_ROOT}" ENV ONNXRUNTIME_ROOT ENV HOMEBREW_PREFIX
    PATH_SUFFIXES include include/onnxruntime)
  find_library(ONNXRUNTIME_LIBRARY onnxruntime
    HINTS "${SRF_DEFAULT_WS_ONNXRUNTIME_ROOT}" ENV ONNXRUNTIME_ROOT ENV HOMEBREW_PREFIX
    PATH_SUFFIXES lib)
  if(ONNXRUNTIME_INCLUDE_DIR AND ONNXRUNTIME_LIBRARY)
    set(SRF_DEFAULT_WS_RL_NAV_FOUND ON)
  else()
    message(STATUS "srf_default_ws: ONNX Runtime 없음 — RL은 CPU fallback 컨트롤러로만 동작한다")
  endif()
endif()

add_executable(srf_default_ws_real ${SRF_DEFAULT_WS_REAL_SOURCES})

target_include_directories(srf_default_ws_real PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/engine
  ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(srf_default_ws_real PRIVATE srf_engine::srf_engine srf_mux::srf_mux srf_control::srf_control srf_nav::srf_nav srf_cartographer::srf_cartographer srf_localization::srf_localization srf_manipulation::srf_manipulation opencr_srf::opencr_srf lds03_srf::lds03_srf realsense_srf::realsense_srf)
# RealSense 장치는 librealsense2 가 있을 때만 (없으면 카메라 없이 빌드 — --no-camera 와 같다)
if(TARGET realsense_srf::hardware)
  target_link_libraries(srf_default_ws_real PRIVATE realsense_srf::hardware)
  target_compile_definitions(srf_default_ws_real PRIVATE SRF_DEFAULT_WS_HAS_REALSENSE=1)
endif()

# bag 녹화 (--record PATH). srf::bag (libs/srf)은 엔진에만 의존한다.
set(SRF_BUILD_TOOLS OFF)  # srf::bag 만 (srf 명령은 srf 워크스페이스 빌드가 만든다)
add_subdirectory(../../libs/srf srf_build)
target_link_libraries(srf_default_ws_real PRIVATE srf::bag)

# ROS 2 브리지 (선택). ROS 2 환경(source /opt/ros/<distro>/setup.bash)에서만 켠다.
option(SRF_DEFAULT_WS_WITH_ROS2 "srf_default_ws_real에 ROS 2 브리지를 넣는다 (--ros2로 켬)" OFF)
if(SRF_DEFAULT_WS_WITH_ROS2)
  # ROS 2 브리지는 srf-examples 하위 모듈이 아니다 — 따로 받은 ros2-bridge-srf (기본: srf-examples 옆)
  set(SRF_DEFAULT_WS_ROS2_BRIDGE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../ros2-bridge-srf" CACHE PATH "ros2-bridge-srf checkout")
  if(NOT EXISTS "${SRF_DEFAULT_WS_ROS2_BRIDGE_DIR}/CMakeLists.txt")
    message(FATAL_ERROR "SRF_DEFAULT_WS_WITH_ROS2: git clone https://github.com/dooboostore-robotics/ros2-bridge-srf 를 srf-examples 옆에 두거나 -DSRF_DEFAULT_WS_ROS2_BRIDGE_DIR= 로 위치를 준다")
  endif()
  add_subdirectory(${SRF_DEFAULT_WS_ROS2_BRIDGE_DIR} ros2_bridge_build)
  target_link_libraries(srf_default_ws_real PRIVATE ros2_bridge_srf::ros2_bridge_srf)
  target_compile_definitions(srf_default_ws_real PRIVATE SRF_DEFAULT_WS_WITH_ROS2=1)
  message(STATUS "srf_default_ws: ROS 2 브리지 포함 (--ros2로 켠다)")
endif()
if(OpenCV_FOUND)
  target_include_directories(srf_default_ws_real PRIVATE ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(srf_default_ws_real PRIVATE ${OpenCV_LIBS})
  target_compile_definitions(srf_default_ws_real PRIVATE SRF_DEFAULT_WS_HAS_OPENCV=1)
  message(STATUS "srf_default_ws: OpenCV ${OpenCV_VERSION} — 실기 D435 grasp detector 활성")
else()
  message(STATUS "srf_default_ws: OpenCV 없음 — 실기 grasp detector 비활성")
endif()
target_compile_definitions(srf_default_ws_real PRIVATE
  SRF_DEFAULT_WS_URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/configs/robots/default_ws_description/urdf/turtlebot3_manipulation.urdf"
  SRF_DEFAULT_WS_ARTIFACTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts"  # App 파일 뿌리 — 로봇 App 폴더 = artifacts/<App 이름>/ (maps · models)
  SRF_DEFAULT_WS_MODELS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/srf_default_ws/models"
)
if(SRF_DEFAULT_WS_BUILD_RL_NAV)
  target_compile_definitions(srf_default_ws_real PRIVATE SRF_DEFAULT_WS_ENABLE_RL_NAV=1)
  if(SRF_DEFAULT_WS_RL_NAV_FOUND)
    target_include_directories(srf_default_ws_real PRIVATE ${ONNXRUNTIME_INCLUDE_DIR})
    target_link_libraries(srf_default_ws_real PRIVATE ${ONNXRUNTIME_LIBRARY})
    if(UNIX AND NOT APPLE)
      target_link_options(srf_default_ws_real PRIVATE -Wl,--disable-new-dtags)
    endif()
    target_compile_definitions(srf_default_ws_real PRIVATE SRF_DEFAULT_WS_HAS_ONNXRUNTIME=1)
    get_filename_component(ONNXRUNTIME_LIBRARY_DIR "${ONNXRUNTIME_LIBRARY}" DIRECTORY)
    set_target_properties(srf_default_ws_real PROPERTIES
      BUILD_RPATH "${ONNXRUNTIME_LIBRARY_DIR}"
      INSTALL_RPATH "${ONNXRUNTIME_LIBRARY_DIR}")
  endif()
endif()
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  target_compile_options(srf_default_ws_real PRIVATE -Wno-psabi)
endif()
target_compile_options(srf_default_ws_real PRIVATE -Wall -Wextra -Wpedantic)

# PC 전용 시뮬레이터. Pi(ARM)에서는 타깃을 만들지 않는다.
if(NOT (CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|armv.*)$"))
  # 시뮬레이터 코어는 따로 레포 (srf-simulator, 하위 모듈)
  set(SRF_DEFAULT_WS_SIMULATOR_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../libs/srf-simulator" CACHE PATH "srf-simulator checkout")
  add_subdirectory(${SRF_DEFAULT_WS_SIMULATOR_DIR} simulator_build)
  # 시뮬레이터 버저 소리: Qt Multimedia가 있으면 실제 스피커로 낸다 (opencr_srf::simulator_audio).
  find_package(Qt6 QUIET COMPONENTS Core OPTIONAL_COMPONENTS Multimedia)  # Core: opencr_srf/simulator 가 이 폴더에서 Qt6::Core 를 본다
  # macOS SDK에는 AGL.framework가 없다. Qt가 WrapOpenGL에 다시 넣는 경우가 있어
  # Multimedia find 이후 한 번 더 걷어낸다 (srf-simulator 쪽 필터와 같은 처리).
  if(APPLE AND TARGET WrapOpenGL::WrapOpenGL)
    get_target_property(_srf_default_ws_wrap_libs WrapOpenGL::WrapOpenGL INTERFACE_LINK_LIBRARIES)
    if(_srf_default_ws_wrap_libs)
      list(FILTER _srf_default_ws_wrap_libs EXCLUDE REGEX "AGL")
      set_target_properties(WrapOpenGL::WrapOpenGL PROPERTIES
        INTERFACE_LINK_LIBRARIES "${_srf_default_ws_wrap_libs}")
    endif()
  endif()

  # 하드웨어 레포의 시뮬 플러그인 (srf-simulator · Qt Multimedia 뒤에 더해야 그 타깃을 본다): RealSense (+ 화면 탭) · LDS-03 · OpenCR (+ 부저)
  add_subdirectory(${SRF_DEFAULT_WS_REALSENSE_SRF_DIR}/simulator realsense_srf_simulator_build)
  add_subdirectory(${SRF_DEFAULT_WS_LDS03_SRF_DIR}/simulator lds03_srf_simulator_build)
  add_subdirectory(${SRF_DEFAULT_WS_OPENCR_SRF_DIR}/simulator opencr_srf_simulator_build)

  add_executable(srf_default_ws_simulator
    simulator/main.cpp
    simulator/panels/arm_panel.cpp
    engine/engine.cpp
    engine/nodes/robot_status/robot_status_node.cpp
    engine/nodes/llm_input/llm_input_node.cpp
    engine/nodes/llm_input/llm_client.cpp
    engine/nodes/llm_input/llm_plan.cpp
    engine/nodes/llm_input/command_rules.cpp
    engine/nodes/vla/vla_node.cpp
    engine/nodes/vlm/vlm_node.cpp
    engine/nodes/pick_place/pick_place_node.cpp
    engine/nodes/nav_behavior/nav_behavior_node.cpp
    engine/nodes/grasp_detector/grasp_detector_node.cpp
    engine/nodes/ai_context/ai_context_node.cpp
  )
  # 실기와 같은 드라이버의 센서·제어 노드에 시뮬 대역 장치 (각 하드웨어 레포의 simulator/) 를 끼운다
  target_link_libraries(srf_default_ws_simulator PRIVATE opencr_srf::opencr_srf lds03_srf::lds03_srf realsense_srf::realsense_srf
    opencr_srf::simulator opencr_srf::simulator_audio lds03_srf::simulator realsense_srf::simulator realsense_srf::simulator_qt srf_simulator::scene)
  target_include_directories(srf_default_ws_simulator PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/engine
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/simulator)
  if(NOT TARGET srf_simulator::qt)
    message(FATAL_ERROR "srf_default_ws_simulator: Qt6 simulator window가 필요하다")
  endif()
  target_link_libraries(srf_default_ws_simulator PRIVATE
    srf_engine::srf_engine srf_mux::srf_mux srf_control::srf_control srf_nav::srf_nav srf_cartographer::srf_cartographer srf_localization::srf_localization srf_manipulation::srf_manipulation srf_simulator::assets srf_simulator::robots srf_simulator::srf_simulator srf_simulator::qt)
  if(OpenCV_FOUND)
    target_include_directories(srf_default_ws_simulator PRIVATE ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(srf_default_ws_simulator PRIVATE ${OpenCV_LIBS})
    target_compile_definitions(srf_default_ws_simulator PRIVATE SRF_DEFAULT_WS_HAS_OPENCV=1)
  endif()
  if(TARGET Qt6::Multimedia)  # 부저 소리는 opencr_srf::simulator_audio 가 Qt Multimedia 로 낸다
    message(STATUS "srf_default_ws: 시뮬레이터 버저 소리 활성 (Qt6Multimedia)")
  else()
    message(STATUS "srf_default_ws: Qt6Multimedia 없음 — 시뮬레이터 버저 소리 비활성")
  endif()
  target_compile_definitions(srf_default_ws_simulator PRIVATE
    SRF_DEFAULT_WS_CONFIGS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/configs"
    SRF_DEFAULT_WS_URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/configs/robots/default_ws_description/urdf/turtlebot3_manipulation.urdf"
    SRF_DEFAULT_WS_ARTIFACTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts"  # App 파일 뿌리 — 로봇 App 폴더 = artifacts/<App 이름>/ (maps · models)
    SRF_DEFAULT_WS_MODELS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/srf_default_ws/models")
  target_compile_options(srf_default_ws_simulator PRIVATE -Wall -Wextra -Wpedantic)
  if(SRF_DEFAULT_WS_BUILD_RL_NAV)
    target_sources(srf_default_ws_simulator PRIVATE
      engine/policy/onnx_policy.cpp
      engine/nodes/rl_nav/rl_nav_controller.cpp)
    target_compile_definitions(srf_default_ws_simulator PRIVATE SRF_DEFAULT_WS_ENABLE_RL_NAV=1)
    if(SRF_DEFAULT_WS_RL_NAV_FOUND)
      target_include_directories(srf_default_ws_simulator PRIVATE ${ONNXRUNTIME_INCLUDE_DIR})
      target_link_libraries(srf_default_ws_simulator PRIVATE ${ONNXRUNTIME_LIBRARY})
      if(UNIX AND NOT APPLE)
        target_link_options(srf_default_ws_simulator PRIVATE -Wl,--disable-new-dtags)
      endif()
      target_compile_definitions(srf_default_ws_simulator PRIVATE SRF_DEFAULT_WS_HAS_ONNXRUNTIME=1)
      get_filename_component(ONNXRUNTIME_LIBRARY_DIR "${ONNXRUNTIME_LIBRARY}" DIRECTORY)
      set_target_properties(srf_default_ws_simulator PROPERTIES
        BUILD_RPATH "${ONNXRUNTIME_LIBRARY_DIR}"
        INSTALL_RPATH "${ONNXRUNTIME_LIBRARY_DIR}")
    endif()
  endif()
endif()

# 화면 (viz/): 웹은 PC 면 늘, Qt · 터미널은 부를 때만 (./build.sh viz-qt · viz-tui 가 켠다). Pi 에서는 웹 · Qt 를 만들지 않는다
option(SRF_DEFAULT_WS_BUILD_VIZ_QT "Qt viz (viz/qt)" OFF)
option(SRF_DEFAULT_WS_BUILD_VIZ_TUI "터미널 viz (viz/tui)" OFF)
if(NOT (CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|armv.*)$"))
  set(_viz_web ON)
else()
  set(_viz_web OFF)
endif()
if(_viz_web OR SRF_DEFAULT_WS_BUILD_VIZ_TUI)
  set(SRF_BUILD_VIZ ${SRF_DEFAULT_WS_BUILD_VIZ_QT})
  set(SRF_BUILD_VIZ_WEB ${_viz_web})
  set(SRF_BUILD_VIZ_TUI ${SRF_DEFAULT_WS_BUILD_VIZ_TUI})
  add_subdirectory(../../libs/srf-viz srf_viz_build)
endif()
if(_viz_web)
  add_subdirectory(viz/web)
endif()
if(SRF_DEFAULT_WS_BUILD_VIZ_QT)
  add_subdirectory(viz/qt)
endif()
if(SRF_DEFAULT_WS_BUILD_VIZ_TUI)
  add_subdirectory(viz/tui)
endif()

option(SRF_DEFAULT_WS_BUILD_TESTS "Build srf_default_ws tests" ON)
if(SRF_DEFAULT_WS_BUILD_TESTS)
  enable_testing()
  add_executable(srf_default_ws_tests
    tests/test_protocol.cpp
    tests/test_moveit_stack.cpp
    tests/test_models.cpp
    tests/test_rl_nav_plugin.cpp
    tests/test_llm.cpp
    tests/test_commands.cpp
    engine/nodes/llm_input/llm_plan.cpp
    engine/nodes/llm_input/command_rules.cpp
    engine/policy/onnx_policy.cpp
    engine/nodes/rl_nav/rl_nav_controller.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../libs/srf-engine/tests/test_main.cpp
  )
  target_include_directories(srf_default_ws_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/engine
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../../libs/srf-engine/tests
  )
  target_link_libraries(srf_default_ws_tests PRIVATE srf_engine::srf_engine srf_control::srf_control srf_nav::srf_nav srf_cartographer::srf_cartographer srf_localization::srf_localization srf_manipulation::srf_manipulation opencr_srf::opencr_srf lds03_srf::lds03_srf realsense_srf::realsense_srf)
  if(NOT (CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|armv.*)$"))
    target_sources(srf_default_ws_tests PRIVATE
      tests/test_sim_robot.cpp
      tests/test_sim_realsense.cpp)
    target_include_directories(srf_default_ws_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/simulator)
    target_link_libraries(srf_default_ws_tests PRIVATE srf_simulator::assets srf_simulator::robots realsense_srf::simulator)
  endif()
  target_compile_definitions(srf_default_ws_tests PRIVATE
    SRF_DEFAULT_WS_CONFIGS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/configs"
    SRF_DEFAULT_WS_URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/configs/robots/default_ws_description/urdf/turtlebot3_manipulation.urdf"
    SRF_DEFAULT_WS_MODELS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/srf_default_ws/models")
  if(SRF_DEFAULT_WS_RL_NAV_FOUND)
    target_include_directories(srf_default_ws_tests PRIVATE ${ONNXRUNTIME_INCLUDE_DIR})
    target_link_libraries(srf_default_ws_tests PRIVATE ${ONNXRUNTIME_LIBRARY})
    if(UNIX AND NOT APPLE)
      target_link_options(srf_default_ws_tests PRIVATE -Wl,--disable-new-dtags)
    endif()
    target_compile_definitions(srf_default_ws_tests PRIVATE SRF_DEFAULT_WS_HAS_ONNXRUNTIME=1)
  endif()
  if(UNIX AND NOT APPLE)
    target_link_libraries(srf_default_ws_tests PRIVATE util)
  endif()
  if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    target_compile_options(srf_default_ws_tests PRIVATE -Wno-psabi)
  endif()
  target_compile_options(srf_default_ws_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME srf_default_ws_tests COMMAND srf_default_ws_tests)
endif()
