// 손에 든 실기 RealSense D435 하나로 SLAM. 화면은 웹 Viz (./run-real.sh). 앱의 흐름은 real_app.cpp
#include <cstdio>

#include "real_app.hpp"
#include "realsense_srf/hardware/realsense_hardware.hpp"

constexpr const char* kUsage =
    "usage: rgbd_slam_real --config configs/real.yaml [--replay FILE.mcap] [--port 9000] [--secret-key-file FILE] [--maps DIR] [--records DIR] [--serial S] [--width 848 --height-px 480] [--color-width W --color-height-px H] [--color-encoding rgb8|jpeg] [--jpeg-quality 90] [--decimation 2] [--fps 30] [--phone] [--splats FILE.yaml]\n"
    "  --label NAME: 화면과 녹화 이름에 붙인다 (시각-NAME.mcap)\n"
    "  --phone: 카메라에 묶은 아이폰 (USB, SensorStream 앱) 의 회전 · 가속도를 imu/data 로 내고 기록에 담는다\n"
    "  --splats FILE.yaml: 걸으며 찍은 색 사진으로 스플랫을 만든다 (gaussian_splatting 파라미터 파일, 예: configs/gaussian_splatting_real.yaml). 색은 rgb8 이어야 한다. 지도를 저장하면 splats.ply 도 적는다\n"
    "  웹 Viz 의 테스트 패널에서 시작을 누르면 5 초 뒤 SLAM 과 기록 (--records 폴더) 을 새로 시작한다. 그때 바닥이 보이면 높이 · 기울기를 재고, 안 보이면 1.3 m · 수평으로 봤다가 돌면서 바닥이 보일 때 바로 세운다 (icp_odometry level_to_floor)\n";

int main(int argc, char** argv) {
  using namespace srf_engine;
  const Args args(argc, argv);
  if (args.help()) {
    std::printf("%s", kUsage);
    return 0;
  }
  if (const auto unknown = args.not_in(kUsage); !unknown.empty()) {
    std::fprintf(stderr, "unknown option: %s (--help)\n", unknown.front().c_str());
    return 2;
  }
  realsense_srf::RealSenseHardware::Options camera_options;
  camera_options.width = args.get("--width", 848);  // 848×480: D435 깊이의 기본 해상도 (장마다 흔들림이 640×360 보다 17 % 적었다)
  camera_options.height = args.get("--height-px", 480);
  camera_options.color_width = args.get("--color-width", camera_options.width);  // USB 2 (긴 연장선) 로 초당 30 장: --width 640 --height-px 360 --color-width 424 --color-height-px 240
  camera_options.color_height = args.get("--color-height-px", camera_options.height);
  camera_options.fps = args.get("--fps", 30);
  camera_options.depth_decimation = args.get("--decimation", 2);  // 2×2 를 하나로 (848×480 → 424×240): ICP 는 어차피 3.5 cm 칸으로 묶는다. 구름 · 전송 · 기록도 1/4
  camera_options.auto_exposure_priority = false;  // 어두워도 fps 를 지킨다: 실내에서 30 → 15 · 10 · 7.5 fps 로 떨어져 돌기를 놓쳤다
  camera_options.color_encoding = args.get("--color-encoding", std::string(rgbd_slam::kColorEncoding));
  camera_options.jpeg_quality = args.get("--jpeg-quality", rgbd_slam::kJpegQuality);
  if ((camera_options.color_encoding != "rgb8" && camera_options.color_encoding != "jpeg") || camera_options.jpeg_quality < 1 || camera_options.jpeg_quality > 100) {
    std::fprintf(stderr, "--color-encoding 은 rgb8 또는 jpeg, --jpeg-quality 는 1–100\n");
    return 1;
  }
  camera_options.serial = args.get("--serial", std::string());
  realsense_srf::RealSenseHardware camera(camera_options);
  return rgbd_slam::run_real(args, camera, camera_options.fps);
}
