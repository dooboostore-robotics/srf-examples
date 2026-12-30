# 배울 세상을 꺼내는 도구 (export_world.cpp): 이 앱의 시뮬레이터와 같은 월드 파일 · 팔을 읽는다.
#   cmake -S ml/rl_reach/world -B ml/rl_reach/world/build -DCMAKE_BUILD_TYPE=Release && cmake --build ml/rl_reach/world/build --target export_world -j
#   mkdir -p ml/rl_reach/world/out && ml/rl_reach/world/build/export_world configs/app.yaml ml/rl_reach/world/out
cmake_minimum_required(VERSION 3.25)
project(rl_reach_world LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
foreach(option SRF_BUILD_TESTS SRF_BUILD_BENCH SRF_BUILD_VIZ SRF_BUILD_EXAMPLES SRF_BUILD_TOOLS SRF_SIMULATOR_BUILD_TESTS)
  set(${option} OFF)
endforeach()
get_filename_component(libs ${CMAKE_CURRENT_SOURCE_DIR}/../../../../../libs ABSOLUTE)
foreach(lib engine tf simulator)
  if(NOT TARGET srf_${lib}::srf_${lib})
    add_subdirectory(${libs}/srf-${lib} ${lib})
  endif()
endforeach()
add_executable(export_world export_world.cpp)
target_link_libraries(export_world PRIVATE srf_simulator::robots srf_simulator::assets)
target_compile_options(export_world PRIVATE -Wall -Wextra -Wpedantic)
