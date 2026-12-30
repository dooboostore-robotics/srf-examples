# 합성 데이터 생성기 (data_make): dataset.cpp (recycling-ws 에서 옮긴 그대로) 에 배경 · 가림을 흔드는 껍질 (shake.cpp) 을 더한다. 세상 · 로봇은 ../simulator · ../engine 의 것.
#   짓기는 README.md, 돌리기는 make.py
cmake_minimum_required(VERSION 3.25)
project(rl_recycling_data_make LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
foreach(option SRF_BUILD_TESTS SRF_BUILD_BENCH SRF_BUILD_VIZ SRF_BUILD_EXAMPLES SRF_BUILD_TOOLS SRF_SIMULATOR_BUILD_TESTS)
  set(${option} OFF)
endforeach()
get_filename_component(root ${CMAKE_CURRENT_SOURCE_DIR}/../../.. ABSOLUTE)  # srf-examples
set(libs ${root}/libs)
set(app ${CMAKE_CURRENT_SOURCE_DIR}/..)
foreach(lib engine tf localization map nav simulator)
  if(NOT TARGET srf_${lib}::srf_${lib})
    add_subdirectory(${libs}/srf-${lib} ${lib})
  endif()
endforeach()
if(NOT TARGET realsense_srf::realsense_srf)
  add_subdirectory(${libs}/realsense-srf realsense)
endif()
if(NOT TARGET realsense_srf::simulator)
  add_subdirectory(${libs}/realsense-srf/simulator realsense_sim)
endif()
find_package(Qt6 REQUIRED COMPONENTS Gui)
add_executable(data_make shake.cpp dataset.cpp ${app}/simulator/world/recycling_world.cpp ${app}/simulator/world/recycling_facility_world.cpp ${app}/simulator/world/items.cpp)
# dataset.cpp 만: main 은 shake.cpp 가 부르는 함수로, "world/recycling_world.hpp" 는 이 폴더의 것 (ShakenWorld) 으로
set_source_files_properties(dataset.cpp PROPERTIES
  COMPILE_DEFINITIONS "main=dataset_main" INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/shaken")
target_include_directories(data_make PRIVATE ${app}/simulator ${app}/engine)
target_compile_definitions(data_make PRIVATE
  RL_RECYCLING_APP_CONFIG="${app}/configs/app.yaml"
  RL_RECYCLING_URDF_PATH="${app}/engine/description/rl_recycling_description/urdf/turtlebot3_manipulation.urdf"
  DATA_MAKE_TEXTURES="${libs}/srf-simulator/data/textures")
target_compile_options(data_make PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(data_make PRIVATE srf_map::srf_map srf_nav::srf_nav srf_simulator::srf_simulator srf_simulator::robots srf_simulator::assets srf_simulator::render
  realsense_srf::realsense_srf realsense_srf::simulator Qt6::Gui)
