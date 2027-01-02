#pragma once

// 손에 든 카메라 앱의 흐름 (켜기 → 시작 → 끝 → 다시 시작, 기록, --replay). 장치는 밖에서 만든다: 실기 = main.cpp, 시험 = real_app_test.cpp
#include <string>

#include "realsense_srf/hardware/realsense_base_hardware.hpp"
#include "srf_engine/util/args.hpp"

namespace rgbd_slam {

// 색을 무엇으로 내고 기록하나: --color-encoding rgb8 (카메라가 준 그대로) | jpeg (--jpeg-quality 1–100)
inline constexpr const char* kColorEncoding = "rgb8";
inline constexpr int kJpegQuality = 90;

// SIGINT · SIGTERM 까지 돈다. 돌려주는 값 = 종료 코드. usbmuxd_socket 이 비면 진짜 아이폰 (--phone)
int run_real(const srf_engine::Args& args, realsense_srf::RealSenseBaseHardware& camera, int fps, const std::string& usbmuxd_socket = {});

}  // namespace rgbd_slam
