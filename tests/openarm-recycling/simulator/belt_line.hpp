#pragma once
// 벨트 줄 전체: 월드 · 물리 · 로봇 두 대 · 물건 내기 · 세기. 걸음마다 물건을 내고 끝난 자리를 적는다
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "engine/arm_check.hpp"
#include "engine/picking/robot_picker.hpp"
#include "arm_gap.hpp"
#include "camera/detected_items.hpp"
#include "hand_watch.hpp"
#include "items/belt_watch.hpp"
#include "items/item_counter.hpp"
#include "items/item_feeder.hpp"
#include "items/known_items.hpp"
#include "policy/item_truth.hpp"
#include "record/line_recorder.hpp"
#include "robot_station.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_simulator/simulator.hpp"
#include "world/line_world.hpp"

namespace openarm_recycling {

struct BeltLineOptions {
  std::string world_file;
  std::string layout;  // 월드 파일의 one_of 의 이름. 비면 적힌 그대로
  std::uint32_t seed = 1;
  std::string host = "127.0.0.1";
  int port = 9000;  // 첫 로봇의 문. 다음 로봇은 +1
  std::string detector;  // 검출 서버의 주소 (http://…/detect/<모델>). 비면 물건의 종류도 시뮬레이터가 아는 것
  double least_score = 0.55;
  std::string policy;  // 배운 정책 (policy.onnx). 비면 규칙으로 집는다
  std::string record;  // 걸음마다 적을 파일 (LineRecorder). 비면 안 적는다
};

class BeltLine {
 public:
  BeltLine(const srf_engine::AppConfig& config, const BeltLineOptions& options);
  ~BeltLine();

  void start() { simulator_.start(); }  // 실시간으로, 제 스레드에서
  void stop();
  void set_speed(double speed);         // 실시간의 몇 배로
  void run(double seconds);             // 이 스레드에서 되는 대로 빠르게

  // 로봇마다 줍기를 시작한다 (start 앞에). 물건의 자리는 시뮬레이터가 아는 것
  void pick();
  [[nodiscard]] const std::vector<std::unique_ptr<RobotPicker>>& pickers() const { return pickers_; }

  [[nodiscard]] srf_simulator::World& world() { return world_; }
  [[nodiscard]] const srf_simulator::WorldConfig& settings() const { return settings_.config(); }
  [[nodiscard]] const std::vector<std::unique_ptr<RobotStation>>& robots() const { return robots_; }
  [[nodiscard]] const openarm::ArmCheck& check() const { return *check_; }
  [[nodiscard]] const srf_engine::Json& values() const { return line_; }  // configs/line.yaml
  [[nodiscard]] Belt belt() const;
  [[nodiscard]] const std::vector<LineItem>& items() { return feeder_.items(); }
  [[nodiscard]] std::string report();

 private:
  const srf_engine::AppConfig config_;
  const srf_engine::Json line_, arms_;
  srf_simulator::Paths paths_;
  const LineWorld settings_;
  srf_simulator::World world_;
  srf_simulator::Simulator simulator_;
  std::unique_ptr<const openarm::ArmCheck> check_;
  ItemFeeder feeder_;
  const std::vector<LineBin> bins_;
  ItemCounter counter_;
  BeltWatch watch_;
  ArmGap gap_;
  HandWatch hands_;
  KnownItems known_;
  std::unique_ptr<LineRecorder> recorder_;
  ItemTruth truth_;
  const std::string detector_, policy_;
  const double least_score_;
  std::unique_ptr<const RobotFigure> figure_;  // 카메라에 보이는 로봇
  std::vector<std::unique_ptr<RobotStation>> robots_;
  std::vector<std::unique_ptr<DetectedItems>> detected_;  // 로봇마다
  std::vector<std::unique_ptr<RobotPicker>> pickers_;  // 로봇의 App 보다 먼저 없어진다
};

}  // namespace openarm_recycling
