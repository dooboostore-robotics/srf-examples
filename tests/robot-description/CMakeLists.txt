# robot-description: 앱마다 URDF 의 package:// 메시가 그 앱의 app.yaml packages 표로 풀리고 파일이 있는지
srf_examples_test(robot_description robot_description.cpp)
target_link_libraries(robot_description PRIVATE srf_engine::srf_engine)
target_compile_definitions(robot_description PRIVATE SRF_EXAMPLES_ROOT="${PROJECT_SOURCE_DIR}/..")
