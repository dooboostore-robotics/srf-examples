# robot-cameras: 한 로봇에 손목 RealSense 와 앞 파이캠을 같이 달아도 둘 다 영상이 나오는지 (multi-control · recycling 로봇의 구성)
srf_examples_test(robot_cameras tests/robot_cameras.cpp)
target_compile_definitions(robot_cameras PRIVATE ROBOT_CAMERAS_WORLD="${CMAKE_CURRENT_SOURCE_DIR}/configs/simulator/worlds/maze.yaml")
target_link_libraries(robot_cameras PRIVATE realsense_srf::simulator picam_srf::simulator srf_simulator::assets srf_simulator::robots)
