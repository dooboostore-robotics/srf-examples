cmake_minimum_required(VERSION 3.25)
project(multi_snake_formation_driving LANGUAGES CXX)

# Robots that drive in one line (engine/, simulator/) and the control room they connect to (viz/). Only ../../libs is used
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(SRF_BUILD_TESTS OFF)
set(SRF_BUILD_BENCH OFF)
set(SRF_BUILD_EXAMPLES OFF)
set(SRF_BUILD_VIZ OFF)      # the Qt viewer
set(SRF_BUILD_VIZ_TUI OFF)  # the terminal viewer
set(_libs ${CMAKE_CURRENT_SOURCE_DIR}/../../libs)
option(SNAKE_FORMATION_ROBOT_ONLY "Only the program of a real robot: needs no Qt" OFF)
set(_pc_libs srf-viz srf-teleop srf-simulator)  # the screen and the simulator
foreach(lib srf-engine srf-mux srf-control srf-tf srf-viz srf-teleop srf-map srf-localization srf-nav srf-point-cloud-reconstruction srf-cartographer opencr-srf lds03-srf srf-simulator)
  if(SNAKE_FORMATION_ROBOT_ONLY AND lib IN_LIST _pc_libs)
    continue()
  endif()
  add_subdirectory(${_libs}/${lib} ${CMAKE_CURRENT_BINARY_DIR}/${lib})
endforeach()

# The nodes of one robot
add_library(snake_formation_engine STATIC engine/engine.cpp)
target_include_directories(snake_formation_engine PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(snake_formation_engine PUBLIC srf_engine::srf_engine
  PRIVATE srf_mux::srf_mux srf_control::srf_control srf_tf::srf_tf srf_localization::srf_localization srf_map::srf_map srf_cartographer::srf_cartographer srf_nav::srf_nav opencr_srf::opencr_srf lds03_srf::lds03_srf)
target_compile_options(snake_formation_engine PRIVATE -Wall -Wextra -Wpedantic)

# The program of a real robot
add_executable(snake_formation_robot real/main.cpp)
target_link_libraries(snake_formation_robot PRIVATE snake_formation_engine opencr_srf::opencr_srf lds03_srf::lds03_srf)
target_compile_options(snake_formation_robot PRIVATE -Wall -Wextra -Wpedantic)
if(SNAKE_FORMATION_ROBOT_ONLY)
  return()
endif()

# The simulator: the lab with its robots
find_package(Qt6 6.4 REQUIRED COMPONENTS Core Gui Widgets OPTIONAL_COMPONENTS OpenGLWidgets)
if(APPLE AND TARGET WrapOpenGL::WrapOpenGL)  # the SDK of macOS has no AGL.framework
  get_target_property(_wrap_libs WrapOpenGL::WrapOpenGL INTERFACE_LINK_LIBRARIES)
  if(_wrap_libs)
    list(FILTER _wrap_libs EXCLUDE REGEX "AGL")
    set_target_properties(WrapOpenGL::WrapOpenGL PROPERTIES INTERFACE_LINK_LIBRARIES "${_wrap_libs}")
  endif()
endif()
foreach(lib lds03-srf opencr-srf)  # their simulated devices
  add_subdirectory(${_libs}/${lib}/simulator ${CMAKE_CURRENT_BINARY_DIR}/${lib}-simulator)
endforeach()
add_executable(snake_formation_simulator simulator/main.cpp simulator/simulation.cpp simulator/robots/turtlebot.cpp simulator/world/lab_world.cpp)
target_include_directories(snake_formation_simulator PRIVATE simulator)
target_link_libraries(snake_formation_simulator PRIVATE snake_formation_engine srf_simulator::assets srf_simulator::robots srf_simulator::scene opencr_srf::opencr_srf lds03_srf::lds03_srf opencr_srf::simulator lds03_srf::simulator Qt6::Widgets)
target_compile_options(snake_formation_simulator PRIVATE -Wall -Wextra -Wpedantic)

foreach(lib srf-map srf-tf srf-localization srf-nav lds03-srf opencr-srf)  # their panels
  add_subdirectory(${_libs}/${lib}/viz ${CMAKE_CURRENT_BINARY_DIR}/${lib}-viz)
endforeach()

# The control room (viz App) with the web screen
add_library(snake_formation_control_room STATIC viz/nodes/control_room_node.cpp viz/formation/formation.cpp viz/formation/line_order.cpp viz/formation/navigation_driver.cpp
  viz/formation/patrol.cpp viz/formation/free_space.cpp viz/formation/exit_order.cpp viz/formation/trail.cpp viz/formation/robot_list.cpp viz/formation/robot_settings.cpp viz/formation/charger_board.cpp)
target_include_directories(snake_formation_control_room PUBLIC viz)
target_link_libraries(snake_formation_control_room PUBLIC srf_nav::srf_nav srf_map::srf_map srf_tf::srf_tf PRIVATE opencr_srf::opencr_srf)
srf_engine_translations(snake_formation_control_room)  # artifacts/lang
target_compile_options(snake_formation_control_room PRIVATE -Wall -Wextra -Wpedantic)

add_executable(snake_formation_viz_web viz/web/main.cpp viz/web/formation_web_plugin.cpp)
target_include_directories(snake_formation_viz_web PRIVATE viz/web)
target_link_libraries(snake_formation_viz_web PRIVATE snake_formation_control_room srf_viz::web srf_teleop::viz_web srf_map::viz_web srf_tf::viz_web srf_localization::viz_web srf_nav::viz_web lds03_srf::viz_web opencr_srf::viz_web)
target_compile_definitions(snake_formation_viz_web PRIVATE SNAKE_FORMATION_WEB_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/viz/web" SNAKE_FORMATION_ARTIFACTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts")
target_compile_options(snake_formation_viz_web PRIVATE -Wall -Wextra -Wpedantic)
srf_viz_web_library(snake_formation_viz_web "${CMAKE_CURRENT_SOURCE_DIR}")  # viz/web/front/*.ts → artifacts/viz/web/multi_snake_formation_driving.js
srf_engine_translations(snake_formation_viz_web)

# cmake --build build --target snake_formation_tests && build/snake_formation_tests
set(_engine_tests ${CMAKE_CURRENT_SOURCE_DIR}/../../libs/srf-engine/tests)
add_executable(snake_formation_simulator_tests EXCLUDE_FROM_ALL tests/test_lab_world.cpp simulator/world/lab_world.cpp ${_engine_tests}/test_main.cpp)
target_include_directories(snake_formation_simulator_tests PRIVATE simulator ${_engine_tests})
target_link_libraries(snake_formation_simulator_tests PRIVATE srf_engine::srf_engine srf_simulator::robots srf_simulator::scene)
target_compile_definitions(snake_formation_simulator_tests PRIVATE SNAKE_FORMATION_ROOT="${CMAKE_CURRENT_SOURCE_DIR}")
target_compile_options(snake_formation_simulator_tests PRIVATE -Wall -Wextra -Wpedantic)
add_executable(snake_formation_tests EXCLUDE_FROM_ALL tests/test_formation.cpp ${_engine_tests}/test_main.cpp)
target_include_directories(snake_formation_tests PRIVATE ${_engine_tests})
target_link_libraries(snake_formation_tests PRIVATE snake_formation_control_room)
target_compile_definitions(snake_formation_tests PRIVATE SNAKE_FORMATION_MAP="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/viz/maps/lab")
target_compile_options(snake_formation_tests PRIVATE -Wall -Wextra -Wpedantic)
