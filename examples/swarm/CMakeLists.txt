cmake_minimum_required(VERSION 3.25)
project(swarm LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(_libs ${CMAKE_CURRENT_SOURCE_DIR}/../../libs)
set(SRF_BUILD_TESTS OFF)
set(SRF_BUILD_BENCH OFF)
set(SRF_BUILD_EXAMPLES OFF)
set(SRF_BUILD_VIZ OFF)      # Qt 뷰어 · 터미널 뷰어는 안 쓴다 (웹만)
set(SRF_BUILD_VIZ_TUI OFF)
foreach(lib srf-engine srf-tf srf-drone-swarm srf-viz srf srf-simulator)  # srf-simulator: 첫 빌드는 MuJoCo 를 받아 빌드한다 (몇 분)
  add_subdirectory(${_libs}/${lib} ${CMAKE_CURRENT_BINARY_DIR}/${lib})
endforeach()
add_subdirectory(${_libs}/srf-tf/viz srf_tf_viz_build)  # 2D · 3D 지도에 드론의 몸 (srf-viz 뒤에)

# engine/: 드론 한 대의 조립 (engine.hpp) 과 모양. 떼의 계획 · 조장 · 조원은 srf-drone-swarm 에 있다
add_library(swarm_engine INTERFACE)
target_include_directories(swarm_engine INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(swarm_engine INTERFACE srf_drone_swarm::srf_drone_swarm srf_tf::srf_tf)
target_compile_definitions(swarm_engine INTERFACE SWARM_URDF="${CMAKE_CURRENT_SOURCE_DIR}/engine/description/swarm_description/urdf/drone.urdf")

add_library(swarm_mavlink STATIC real/mavlink/link.cpp real/mavlink/mavlink_flight_hardware.cpp)  # PX4 비행 컨트롤러의 드라이버
target_link_libraries(swarm_mavlink PUBLIC swarm_engine)
target_compile_options(swarm_mavlink PRIVATE -Wall -Wextra -Wpedantic)

add_executable(swarm_drone real/main.cpp)  # 드론에 실린 컴퓨터에서
target_link_libraries(swarm_drone PRIVATE swarm_mavlink)
target_compile_options(swarm_drone PRIVATE -Wall -Wextra -Wpedantic)

add_executable(swarm_leader leader/main.cpp)
target_link_libraries(swarm_leader PRIVATE srf_drone_swarm::srf_drone_swarm)
target_compile_options(swarm_leader PRIVATE -Wall -Wextra -Wpedantic)

add_executable(swarm_order tools/order_main.cpp)  # 명령을 글 (JSON) 로 보낸다: 화면 없이 시험할 때
target_link_libraries(swarm_order PRIVATE srf_engine::srf_engine)
target_compile_options(swarm_order PRIVATE -Wall -Wextra -Wpedantic)

find_package(Qt6 6.4 REQUIRED COMPONENTS Core Gui Widgets OPTIONAL_COMPONENTS OpenGLWidgets)
if(APPLE AND TARGET WrapOpenGL::WrapOpenGL)  # macOS SDK 에는 AGL.framework 가 없는데 Qt 가 찾는다
  get_target_property(_gl WrapOpenGL::WrapOpenGL INTERFACE_LINK_LIBRARIES)
  if(_gl)
    list(FILTER _gl EXCLUDE REGEX "AGL")
    set_target_properties(WrapOpenGL::WrapOpenGL PROPERTIES INTERFACE_LINK_LIBRARIES "${_gl}")
  endif()
endif()
add_executable(swarm_simulator simulator/main.cpp)
target_link_libraries(swarm_simulator PRIVATE swarm_mavlink srf_simulator::robots srf_simulator::assets srf_simulator::scene Qt6::Widgets)
target_compile_options(swarm_simulator PRIVATE -Wall -Wextra -Wpedantic)

add_executable(swarm_viz_web viz/web/main.cpp)
target_link_libraries(swarm_viz_web PRIVATE srf_viz::web srf_tf::viz_web)
target_compile_definitions(swarm_viz_web PRIVATE SWARM_VIZ_WEB_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/viz/web")
target_compile_options(swarm_viz_web PRIVATE -Wall -Wextra -Wpedantic)
srf_engine_translations(swarm_viz_web)  # artifacts/lang
srf_viz_web_library(swarm_viz_web "${CMAKE_CURRENT_SOURCE_DIR}")  # viz/web/front/*.ts → artifacts/viz/web/swarm.js

enable_testing()
add_executable(swarm_tests tests/test_light.cpp tests/test_mavlink.cpp ${_libs}/srf-engine/tests/test_main.cpp)
target_include_directories(swarm_tests PRIVATE ${_libs}/srf-engine/tests)
target_link_libraries(swarm_tests PRIVATE swarm_mavlink)
target_compile_options(swarm_tests PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME swarm_tests COMMAND swarm_tests)
