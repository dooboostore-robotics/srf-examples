// 줄 전체에서, 나쁜 정책으로: 수가 아닌 것을 내면 그 팔은 까닭을 말하고 끝나고, 손을 아무 데나 두고 끝내는 정책 뒤에도 팔은 돌아오거나 끝난다. 말없이 서 있지 않는다
//   팔의 모델이 있어야 돈다: test_policy_pick artifacts/app.yaml configs/worlds/line.yaml. 10 분쯤 (줄을 두 번 켠다)
#include <QGuiApplication>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <string>
#include <vector>

#include "belt_line.hpp"

using namespace openarm_recycling;

namespace {
void check(bool ok, const std::string& what) {
  std::printf("%s: %s\n", ok ? "ok" : "failed", what.c_str()), std::fflush(stdout);
  if (!ok) std::_Exit(1);  // 줄의 스레드들이 돌고 있다
}

// ONNX 파일의 바이트 (protobuf): 늘 같은 여덟 수를 내는 정책
class ConstantPolicy {
 public:
  static void write(const std::string& path, const std::array<float, 8>& action, int inputs) {
    const std::string weights(static_cast<std::size_t>(inputs) * 8 * sizeof(float), '\0');
    const std::string node = text(1, "x") + text(1, "w") + text(1, "b") + text(2, "y") + text(4, "Gemm");
    const std::string graph = text(1, node) + text(2, "constant") + text(5, tensor("w", {inputs, 8}, weights)) + text(5, tensor("b", {8}, {reinterpret_cast<const char*>(action.data()), sizeof(action)})) + text(11, value("x", inputs)) + text(12, value("y", 8));
    std::ofstream(path, std::ios::binary) << number(1, 8) + text(7, graph) + text(8, number(2, 13));
  }

 private:
  static std::string varint(std::uint64_t n) {
    std::string out;
    for (; n > 127; n >>= 7) out += static_cast<char>((n & 127) | 128);
    return out + static_cast<char>(n);
  }
  static std::string number(int field, int n) { return varint(static_cast<std::uint64_t>(field) << 3) + varint(static_cast<std::uint64_t>(n)); }
  static std::string text(int field, const std::string& what) { return varint((static_cast<std::uint64_t>(field) << 3) | 2) + varint(what.size()) + what; }
  static std::string tensor(const std::string& name, const std::vector<int>& dims, const std::string& data) {
    std::string out;
    for (const int n : dims) out += number(1, n);
    return out + number(2, 1) + text(8, name) + text(9, data);
  }
  static std::string value(const std::string& name, int width) { return text(1, name) + text(2, text(1, number(1, 1) + text(2, text(1, number(1, 1)) + text(1, number(1, width))))); }
};

struct Ended {
  int tried = 0, stopped = 0, arms = 0, back = 0;  // back: 안 끝났고, 또 뻗었거나 기다리는 자리로 돌아와 있는 팔
};

Ended run(const srf_engine::AppConfig& config, const std::string& world, const std::string& policy, int port, double seconds) {
  BeltLineOptions options;
  options.world_file = world, options.port = port, options.policy = policy;
  BeltLine line(config, options);
  std::vector<std::map<std::string, double>> began;
  for (const auto& robot : line.robots()) began.push_back(robot->body().joint_positions());  // 줄은 기다리는 자리에서 켜진다
  line.pick();
  line.run(seconds);
  line.stop();
  Ended out;
  for (std::size_t r = 0; r < line.pickers().size(); ++r) for (std::size_t i = 0; i < line.pickers()[r]->arms(); ++i) {
    const auto& arm = line.pickers()[r]->arm(i);
    const std::string side = arm.name().ends_with("left") ? "left_joint" : "right_joint";
    int tried = 0;
    for (const auto& [kind, n] : arm.counts()) tried += n.tried;
    double away = 0.0;  // rad
    for (const auto& [joint, q] : line.robots()[r]->body().joint_positions()) if (joint.find(side) != std::string::npos) away = std::max(away, std::abs(q - began[r].at(joint)));
    if (tried == 0) continue;
    ++out.arms, out.tried += tried, out.stopped += arm.stopped(), out.back += arm.stopped() == 0 && (tried > 1 || away < 0.2);
    std::printf("%s: tried %d, stopped %d, %.2f rad from where it waits\n", arm.name().c_str(), tried, arm.stopped(), away);
  }
  return out;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 3) return std::fprintf(stderr, "usage: test_policy_pick artifacts/app.yaml configs/worlds/line.yaml\n"), 2;
  qputenv("QT_QPA_PLATFORM", "offscreen");
  const QGuiApplication application(argc, argv);  // 물건의 겉그림의 글꼴
  const auto config = srf_engine::AppConfig::load(std::filesystem::absolute(argv[1]).string());
  const std::string file = (std::filesystem::temp_directory_path() / "constant_policy.onnx").string();
  constexpr int kInputs = 77;

  ConstantPolicy::write(file, {std::numeric_limits<float>::quiet_NaN(), 0, 0, 0, 0, 0, 0, 0}, kInputs);
  const auto nan = run(config, argv[2], file, 9890, 60.0);
  check(nan.arms > 0 && nan.stopped == nan.arms && nan.tried == nan.arms, "a policy that gives no number ends each arm that asks it, at the first try");

  ConstantPolicy::write(file, {0.3F, 0.4F, -0.3F, 0.5F, 0.2F, 0.4F, 0.3F, -1.0F}, kInputs);  // 손을 닫은 채 아무 데로나
  const auto astray = run(config, argv[2], file, 9894, 120.0);
  check(astray.arms > 0 && astray.stopped + astray.back == astray.arms, "an arm that a policy left anywhere comes back and tries again, or ends");
  std::filesystem::remove(file);
}
