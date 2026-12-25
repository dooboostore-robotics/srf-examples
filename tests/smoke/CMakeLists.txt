# smoke: 라이브러리를 고친 뒤 앱들이 실제로 도는지 — ./run-smoke.sh 가 앱을 띄우고 이것을 붙인다 (ctest 가 아니다)
add_executable(smoke_client smoke_client.cpp)
target_link_libraries(smoke_client PRIVATE srf_nav::srf_nav srf_manipulation::srf_manipulation srf_map::srf_map srf_tf::srf_tf)
target_compile_options(smoke_client PRIVATE -Wall -Wextra -Wpedantic)
