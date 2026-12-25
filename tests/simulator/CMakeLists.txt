# simulator ws: libs/srf-simulator 를 바꿀 때 보는 시험 — 시나리오 (scenarios.hpp: 월드 + 로봇 + 명령 + 판정) 를 창 없이 (ctest) 도, 창으로 실시간으로도 돌린다
set(_libs ${PROJECT_SOURCE_DIR}/../libs)

# 시나리오가 쓰는 로봇 (robot/<이름>/ — 클래스마다 폴더 하나). 사무실 물건은 srf-simulator 기본 제공 (srf_simulator::assets)
file(GLOB _scenario_sources CONFIGURE_DEPENDS robot/*/*.cpp)
add_library(simulator_scenario_assets STATIC ${_scenario_sources})
target_include_directories(simulator_scenario_assets PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(simulator_scenario_assets PUBLIC srf_simulator::assets)
# 로봇 설명 (URDF) 폴더: 생성기가 쓰고, 창 앱 (robot_state_publisher) 과 시험이 읽는다
target_compile_definitions(simulator_scenario_assets PUBLIC SRF_SCENARIO_URDF_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/urdf"
  SRF_SCENARIO_CONFIGS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/configs")

# 시뮬레이터 몸 (진실) 에서 URDF 를 한 번 뽑는 도구
add_executable(generate_mobile_manipulator_urdf tools/generate_mobile_manipulator_urdf.cpp)
target_link_libraries(generate_mobile_manipulator_urdf PRIVATE simulator_scenario_assets)

# 1) ctest: 시나리오를 창 없이 빠르게
srf_examples_test(simulator_scenarios simulator.cpp)
target_link_libraries(simulator_scenarios PRIVATE simulator_scenario_assets)

# 2) 창: simulator_scenario <이름> — srf-simulator 의 SceneWindow + realsense-srf 시뮬 카메라 (Qt 가 없으면 건너뛴다)
if(TARGET srf_simulator::scene)
  find_package(Qt6 6.4 REQUIRED COMPONENTS Core Gui Widgets)
  # macOS SDK 에는 AGL.framework 가 없다 — Qt 가 WrapOpenGL 에 다시 넣는 것을 걷어낸다 (recycling-ws · srf-simulator 와 같은 처리)
  if(APPLE AND TARGET WrapOpenGL::WrapOpenGL)
    get_target_property(_sim_wrap_libs WrapOpenGL::WrapOpenGL INTERFACE_LINK_LIBRARIES)
    if(_sim_wrap_libs)
      list(FILTER _sim_wrap_libs EXCLUDE REGEX "AGL")
      set_target_properties(WrapOpenGL::WrapOpenGL PROPERTIES INTERFACE_LINK_LIBRARIES "${_sim_wrap_libs}")
    endif()
  endif()
  add_subdirectory(${_libs}/realsense-srf/sim realsense_srf_sim_build)
  add_executable(simulator_scenario main.cpp panels/teleop_panel.cpp)
  target_link_libraries(simulator_scenario PRIVATE simulator_scenario_assets srf_simulator::scene realsense_srf::sim realsense_srf::sim_qt srf_tf::srf_tf Qt6::Widgets)
  target_compile_options(simulator_scenario PRIVATE -Wall -Wextra -Wpedantic)
endif()
