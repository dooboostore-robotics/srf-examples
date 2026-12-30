# 배울 세상을 꺼내는 도구 (export_world.cpp). examples/rl_recycling 의 세상 · 로봇을 그대로 불러 쓴다.
#   cmake -S examples/rl_recycling/ml/rl_pick/world -B examples/rl_recycling/ml/rl_pick/world/build -DCMAKE_BUILD_TYPE=Release && cmake --build examples/rl_recycling/ml/rl_pick/world/build --target export_world -j
#   mkdir -p examples/rl_recycling/ml/rl_pick/world/out && examples/rl_recycling/ml/rl_pick/world/build/export_world examples/rl_recycling/ml/rl_pick/world/out
cmake_minimum_required(VERSION 3.25)
project(rl_pick_world LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
foreach(option SRF_BUILD_TESTS SRF_BUILD_BENCH SRF_BUILD_VIZ SRF_BUILD_EXAMPLES SRF_BUILD_TOOLS SRF_SIMULATOR_BUILD_TESTS)
  set(${option} OFF)
endforeach()
get_filename_component(root ${CMAKE_CURRENT_SOURCE_DIR}/../../../../.. ABSOLUTE)  # srf-examples
set(libs ${root}/libs)
set(app ${root}/examples/rl_recycling)
foreach(lib engine tf simulator)
  if(NOT TARGET srf_${lib}::srf_${lib})
    add_subdirectory(${libs}/srf-${lib} ${lib})
  endif()
endforeach()
find_package(Qt6 REQUIRED COMPONENTS Gui)
add_executable(export_world export_world.cpp ${app}/simulator/world/recycling_world.cpp ${app}/simulator/world/recycling_facility_world.cpp ${app}/simulator/world/items.cpp)
target_include_directories(export_world PRIVATE ${app}/simulator)
target_compile_definitions(export_world PRIVATE RL_RECYCLING_APP_CONFIG="${app}/configs/app.yaml")
target_compile_options(export_world PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(export_world PRIVATE srf_simulator::robots srf_simulator::assets srf_simulator::render Qt6::Gui)
