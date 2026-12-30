# rgbd-slam ws: 손에 든 RealSense (+ 라즈베리파이) 로 큰 사무실을 걸으며 SLAM — recycling-ws · default-ws 와 무관한 독립 프로젝트 (라이브러리는 libs/ 만 쓴다)
cmake_minimum_required(VERSION 3.25)
project(rgbd_slam LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(_libs ${CMAKE_CURRENT_SOURCE_DIR}/../../libs)

set(SRF_BUILD_TESTS OFF)
set(SRF_BUILD_BENCH OFF)
set(SRF_BUILD_EXAMPLES OFF)
set(SRF_BUILD_VIZ OFF)  # 웹 뷰어만 쓴다
set(SRF_BUILD_VIZ_TUI OFF)
set(SRF_BUILD_TOOLS OFF)  # srf::bag (MCAP 기록 · 재생) 만
foreach(lib srf-engine srf-mux srf-control srf-tf srf-viz srf-teleop srf-map srf-localization srf-nav srf-point-cloud srf-point-cloud-reconstruction srf-cartographer
    iphone-srf android-srf realsense-srf srf-simulator iphone-srf/simulator android-srf/simulator srf)  # srf-simulator: 첫 빌드는 MuJoCo 를 받아 빌드한다 (몇 분)
  string(REPLACE "/" "_" _dir ${lib})
  add_subdirectory(${_libs}/${lib} ${CMAKE_CURRENT_BINARY_DIR}/${_dir})
endforeach()
enable_testing()

# 1) ctest: 걷는 사람 (웨이포인트 따라가기) · 사무실 문이 길을 막지 않는지 — 엔진 없이
add_executable(rgbd_slam tests/rgbd_slam.cpp tests/phone_align_test.cpp ${_libs}/srf-engine/tests/test_main.cpp)
target_include_directories(rgbd_slam PRIVATE ${_libs}/srf-engine/tests simulator real)
target_compile_options(rgbd_slam PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME rgbd_slam COMMAND rgbd_slam)
target_link_libraries(rgbd_slam PRIVATE srf_engine::srf_engine srf_simulator::assets srf_simulator::robots)
target_compile_definitions(rgbd_slam PRIVATE RGBD_SLAM_CONFIGS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/configs")

# 2) 스택 (engine/): RealSense 장치 (실기든 시뮬레이터의 대역이든) 를 받아 드라이버 노드와 SLAM 스택을 띄운다 — 바퀴 · IMU · 라이다는 없다
add_library(rgbd_slam_engine STATIC engine/engine.cpp)
target_include_directories(rgbd_slam_engine PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(rgbd_slam_engine PUBLIC srf_engine::srf_engine PRIVATE srf_mux::srf_mux srf_tf::srf_tf srf_map::srf_map srf_localization::srf_localization
  srf_point_cloud::srf_point_cloud srf_point_cloud_reconstruction::srf_point_cloud_reconstruction srf_cartographer::srf_cartographer srf_nav::srf_nav realsense_srf::realsense_srf)
target_compile_options(rgbd_slam_engine PRIVATE -Wall -Wextra -Wpedantic)

# 3) 시뮬레이터 (진실 화면 창, --headless 면 창 없이) — 월드 · 몸 · 렌더 · 진실 화면 · 시뮬 카메라는 라이브러리 (srf-simulator · realsense-srf/simulator), 여기는 짜 맞추기만 (./run-simulator.sh)
find_package(Qt6 6.4 REQUIRED COMPONENTS Core Gui Widgets)
# macOS SDK 에는 AGL.framework 가 없다 — Qt 가 WrapOpenGL 에 다시 넣는 것을 걷어낸다 (tests/simulator · recycling-ws 와 같은 처리)
if(APPLE AND TARGET WrapOpenGL::WrapOpenGL)
  get_target_property(_wrap_gl_libs WrapOpenGL::WrapOpenGL INTERFACE_LINK_LIBRARIES)
  if(_wrap_gl_libs)
    list(FILTER _wrap_gl_libs EXCLUDE REGEX "AGL")
    set_target_properties(WrapOpenGL::WrapOpenGL PROPERTIES INTERFACE_LINK_LIBRARIES "${_wrap_gl_libs}")
  endif()
endif()
add_subdirectory(${_libs}/realsense-srf/simulator realsense_srf_simulator_build)  # srf-simulator · Qt 뒤에 더해야 그 타깃을 본다
add_executable(rgbd_slam_simulator simulator/main.cpp simulator/robots/handheld.cpp simulator/robots/handheld_lidar.cpp simulator/robots/turtlebot.cpp)
target_include_directories(rgbd_slam_simulator PRIVATE simulator)
target_link_libraries(rgbd_slam_simulator PRIVATE rgbd_slam_engine srf_simulator::assets srf_simulator::scene realsense_srf::simulator realsense_srf::simulator_qt iphone_srf::simulator android_srf::simulator srf_tf::srf_tf Qt6::Widgets srf::bag)
target_compile_definitions(rgbd_slam_simulator PRIVATE RGBD_SLAM_DESCRIPTION_DIR="${CMAKE_CURRENT_SOURCE_DIR}/engine/description/rgbd_slam_description/urdf"
  RGBD_SLAM_MAPS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/maps"
  RGBD_SLAM_CONFIGS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/configs")
target_compile_options(rgbd_slam_simulator PRIVATE -Wall -Wextra -Wpedantic)

# 3-1) 실기: 손에 든 RealSense D435 하나 — librealsense2 가 있을 때만 (./run-real.sh)
#   흐름 (real_app.cpp) 은 장치와 따로 묶는다: 가짜 카메라 · 가짜 폰으로 같은 코드를 시험한다 (rgbd_slam_real_test)
add_custom_target(rgbd_slam_build_info COMMAND ${CMAKE_COMMAND} -DROOT=${PROJECT_SOURCE_DIR}/../.. -DOUT=${CMAKE_CURRENT_BINARY_DIR}/build_info.cpp -P ${CMAKE_CURRENT_SOURCE_DIR}/real/build_info.cmake
  BYPRODUCTS ${CMAKE_CURRENT_BINARY_DIR}/build_info.cpp VERBATIM)
add_library(rgbd_slam_real_app STATIC real/real_app.cpp ${CMAKE_CURRENT_BINARY_DIR}/build_info.cpp)
add_dependencies(rgbd_slam_real_app rgbd_slam_build_info)
target_include_directories(rgbd_slam_real_app PUBLIC real)
target_link_libraries(rgbd_slam_real_app PUBLIC rgbd_slam_engine realsense_srf::realsense_srf PRIVATE iphone_srf::iphone_srf srf_localization::srf_localization srf_tf::srf_tf srf::bag
  srf_cartographer::srf_cartographer srf_point_cloud_reconstruction::srf_point_cloud_reconstruction)
target_compile_definitions(rgbd_slam_real_app PRIVATE RGBD_SLAM_DESCRIPTION_DIR="${CMAKE_CURRENT_SOURCE_DIR}/engine/description/rgbd_slam_description/urdf" RGBD_SLAM_MAPS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/maps"
  RGBD_SLAM_RECORDS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/real")
target_compile_options(rgbd_slam_real_app PRIVATE -Wall -Wextra -Wpedantic)
if(TARGET realsense_srf::hardware)
  add_executable(rgbd_slam_real real/main.cpp)
  target_link_libraries(rgbd_slam_real PRIVATE rgbd_slam_real_app realsense_srf::hardware)
  target_compile_options(rgbd_slam_real PRIVATE -Wall -Wextra -Wpedantic)
endif()
add_executable(rgbd_slam_real_test tests/real_app_test.cpp)
target_include_directories(rgbd_slam_real_test PRIVATE ${_libs}/iphone-srf/simulator/include)  # 가짜 usbmuxd (헤더만)
target_link_libraries(rgbd_slam_real_test PRIVATE rgbd_slam_real_app srf::bag srf_map::srf_map)
target_compile_definitions(rgbd_slam_real_test PRIVATE RGBD_SLAM_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/configs/real.yaml")
target_compile_options(rgbd_slam_real_test PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME rgbd_slam_real_test COMMAND rgbd_slam_real_test)  # 약 70 초

# 4) 웹 Viz: 지도 · TF · SLAM 패널 (지도 저장 · 모드) · 텔레옵 + map_surface (3D 탭) · 카메라 — ./run-viz-web.sh
foreach(lib srf-map srf-tf srf-localization srf-nav realsense-srf iphone-srf)  # 라이브러리마다의 viz/ (두 번 더해도 된다)
  add_subdirectory(${_libs}/${lib}/viz ${CMAKE_CURRENT_BINARY_DIR}/${lib}_viz)
endforeach()
add_executable(rgbd_slam_viz_web viz/web/main.cpp)
target_link_libraries(rgbd_slam_viz_web PRIVATE srf_viz::web srf_teleop::viz_web srf_map::viz_web srf_tf::viz_web srf_localization::viz_web srf_nav::viz_web realsense_srf::viz_web iphone_srf::viz_web)
target_compile_definitions(rgbd_slam_viz_web PRIVATE RGBD_SLAM_VIZ_WEB_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/viz/web")
target_compile_options(rgbd_slam_viz_web PRIVATE -Wall -Wextra -Wpedantic)
srf_viz_web_library(rgbd_slam_viz_web "${CMAKE_CURRENT_SOURCE_DIR}")  # viz/web/front/*.ts → artifacts/viz/web/rgbd_slam.js
srf_engine_translations(rgbd_slam_viz_web)  # artifacts/lang

# 5) 시뮬레이터에 붙어 걷는 동안 SLAM 오차를 재는 확인 (ctest 가 아니다 — ./tests/sim.sh 가 시뮬레이터를 띄우고 이걸 돌린다)
add_executable(rgbd_slam_walk_check tests/walk_check.cpp)
target_link_libraries(rgbd_slam_walk_check PRIVATE srf_map::srf_map srf_tf::srf_tf)
target_compile_options(rgbd_slam_walk_check PRIVATE -Wall -Wextra -Wpedantic)

# 7) 재생 벤치: 시뮬레이터 --record 로 담은 mcap 을 같은 SLAM 스택에 결정적으로 넣어 오차를 잰다 (ctest 가 아니다 — ./tools/bench.sh 가 기록 × 변형을 돌린다)
add_executable(rgbd_slam_replay tools/replay.cpp)
target_link_libraries(rgbd_slam_replay PRIVATE rgbd_slam_engine srf::bag srf_map::srf_map srf_tf::srf_tf srf_cartographer::srf_cartographer srf_point_cloud_reconstruction::srf_point_cloud_reconstruction)
target_compile_options(rgbd_slam_replay PRIVATE -Wall -Wextra -Wpedantic)

# 8) 카메라에 묶은 폰의 각도 · 시각 차이를 카메라 (ICP) 와 폰의 회전만으로 잰다 — 녹화 · 실시간
add_executable(rgbd_slam_phone_align tools/phone_align.cpp)
target_include_directories(rgbd_slam_phone_align PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} real)
target_link_libraries(rgbd_slam_phone_align PRIVATE srf_localization::srf_localization srf_tf::srf_tf srf::bag)
target_compile_options(rgbd_slam_phone_align PRIVATE -Wall -Wextra -Wpedantic)

# 9) 색 영상만 (또는 폰 IMU 와) 으로 하는 odometry 를 녹화에서 돌린다 — 깊이 ICP 와 견준다 (채점: tools/visual_score.py)
add_executable(rgbd_slam_visual_replay tools/visual_replay.cpp)
target_include_directories(rgbd_slam_visual_replay PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(rgbd_slam_visual_replay PRIVATE srf_localization::srf_localization srf_tf::srf_tf srf::bag realsense_srf::realsense_srf)
target_compile_options(rgbd_slam_visual_replay PRIVATE -Wall -Wextra -Wpedantic)

# 6) 카메라 둘을 합친 구름 (turtlebot2 · handheld2) 이 서로 맞는지 — 겹친 곳 ICP · 반 바퀴 돌아 앞 ↔ 뒤 · 돌며 벽 방향 차 (ctest 가 아니다, 시뮬레이터에 붙는다)
add_executable(rgbd_slam_merge_check tests/merge_check.cpp)
target_link_libraries(rgbd_slam_merge_check PRIVATE srf_tf::srf_tf srf_cartographer::srf_cartographer Qt6::Gui)
target_compile_options(rgbd_slam_merge_check PRIVATE -Wall -Wextra -Wpedantic)
