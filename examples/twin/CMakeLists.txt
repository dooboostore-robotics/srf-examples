# twin: 진짜 로봇에 붙어 (로봇이 서버) 그 세상을 시뮬 안에 다시 만든다. 기능은 libs/srf-twin, 여기는 그것을 눈으로 보는 ws (physical-ai-ws · points-map-surface 와 같은 짜임)
#   engine/ 로봇 스택   real/ 실기 app   simulator/ 실기 노릇을 하는 시뮬 app   twin-meter/ 둘 중 하나에 붙어 재는 app
#   잰 것 (artifacts/twin-meter/<날짜_시각>) 도 simulator 가 불러와 돌린다   viz/web 웹
#   독립 프로젝트: 이 폴더만으로 빌드한다 (./build.sh)
cmake_minimum_required(VERSION 3.25)
project(twin LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(_libs ${CMAKE_CURRENT_SOURCE_DIR}/../../libs)

set(SRF_BUILD_TESTS OFF)
set(SRF_BUILD_BENCH OFF)
set(SRF_BUILD_EXAMPLES OFF)
set(SRF_BUILD_VIZ OFF)      # 웹 뷰어만 쓴다
set(SRF_BUILD_VIZ_TUI OFF)
set(SRF_BUILD_TOOLS OFF)    # srf::bag 만
foreach(lib srf-engine srf-mux srf-control srf-tf srf-viz srf-teleop srf-map srf-localization srf-point-cloud-reconstruction srf-cartographer srf-nav opencr-srf lds03-srf realsense-srf)
  add_subdirectory(${_libs}/${lib} ${CMAKE_CURRENT_BINARY_DIR}/${lib})
endforeach()

# 로봇 스택 (engine/) 과 실기 app
add_library(twin_engine STATIC engine/engine.cpp)
target_include_directories(twin_engine PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(twin_engine PUBLIC srf_engine::srf_engine srf_control::srf_control opencr_srf::opencr_srf lds03_srf::lds03_srf realsense_srf::realsense_srf
  PRIVATE srf_mux::srf_mux srf_tf::srf_tf srf_map::srf_map srf_localization::srf_localization srf_cartographer::srf_cartographer srf_nav::srf_nav srf_point_cloud_reconstruction::srf_point_cloud_reconstruction)
target_compile_options(twin_engine PRIVATE -Wall -Wextra -Wpedantic)

add_executable(real real/main.cpp)
target_link_libraries(real PRIVATE twin_engine)
target_compile_options(real PRIVATE -Wall -Wextra -Wpedantic)
if(TARGET realsense_srf::hardware)  # librealsense2 가 있을 때만
  target_link_libraries(real PRIVATE realsense_srf::hardware)
  target_compile_definitions(real PRIVATE TWIN_TEST_HAS_REALSENSE=1)
endif()

# 여기부터 PC. Pi (ARM) 에서는 만들지 않는다
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|armv.*)$")
  return()
endif()
add_subdirectory(${_libs}/srf ${CMAKE_CURRENT_BINARY_DIR}/srf)
add_subdirectory(${_libs}/srf-simulator ${CMAKE_CURRENT_BINARY_DIR}/srf-simulator)  # 첫 빌드는 MuJoCo 를 받아 빌드한다 (몇 분)
find_package(Qt6 6.4 REQUIRED COMPONENTS Core Gui Widgets Xml OPTIONAL_COMPONENTS OpenGLWidgets)
add_subdirectory(${_libs}/srf-twin ${CMAKE_CURRENT_BINARY_DIR}/srf-twin)

# macOS SDK 에는 AGL.framework 가 없다 — Qt 가 WrapOpenGL 에 다시 넣는 것을 걷어낸다 (recycling-ws 와 같은 처리)
if(APPLE AND TARGET WrapOpenGL::WrapOpenGL)
  get_target_property(_twin_wrap_libs WrapOpenGL::WrapOpenGL INTERFACE_LINK_LIBRARIES)
  if(_twin_wrap_libs)
    list(FILTER _twin_wrap_libs EXCLUDE REGEX "AGL")
    set_target_properties(WrapOpenGL::WrapOpenGL PROPERTIES INTERFACE_LINK_LIBRARIES "${_twin_wrap_libs}")
  endif()
endif()

foreach(lib realsense-srf lds03-srf opencr-srf)  # 시뮬 장치 (srf-simulator · Qt 뒤에)
  add_subdirectory(${_libs}/${lib}/simulator ${CMAKE_CURRENT_BINARY_DIR}/${lib}_simulator)
endforeach()

add_executable(simulator simulator/main.cpp simulator/app.cpp)
target_link_libraries(simulator PRIVATE twin_engine srf_simulator::robots srf_simulator::assets srf_simulator::scene opencr_srf::simulator lds03_srf::simulator realsense_srf::simulator realsense_srf::simulator_qt Qt6::Widgets Qt6::Xml)
target_compile_options(simulator PRIVATE -Wall -Wextra -Wpedantic)

add_executable(twin_meter twin-meter/main.cpp)
target_link_libraries(twin_meter PRIVATE srf_twin::srf_twin srf_simulator::scene srf::bag Qt6::Widgets)
target_compile_options(twin_meter PRIVATE -Wall -Wextra -Wpedantic)

# 웹 viz: 일반 뷰어. 로봇 · twin-meter 어느 App 에나 붙는다
foreach(lib srf-teleop srf-map srf-tf srf-localization srf-nav realsense-srf lds03-srf opencr-srf)  # 라이브러리마다의 viz/ (두 번 더해도 된다)
  add_subdirectory(${_libs}/${lib}/viz ${CMAKE_CURRENT_BINARY_DIR}/${lib}_viz)
endforeach()
add_executable(viz_web viz/web/main.cpp)
target_link_libraries(viz_web PRIVATE srf_viz::web srf_teleop::viz_web srf_map::viz_web srf_tf::viz_web srf_localization::viz_web srf_nav::viz_web realsense_srf::viz_web lds03_srf::viz_web opencr_srf::viz_web)
target_compile_options(viz_web PRIVATE -Wall -Wextra -Wpedantic)
