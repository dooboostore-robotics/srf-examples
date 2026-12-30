#pragma once
// 맞춘 값을 학습의 흔들기 (가운데 · 폭) 에 넘기는 파일, fit.json. 읽는 쪽 = examples/rl_recycling/ml/robot_cfg.py: 이름 · 칸은 둘이 맞춘 것이다
//   {"robot": 잰 로봇, "source": [녹화 파일 이름], "fit": {이름: {"value", "sigma", "typical", "unit", "seen"}}}
//   이름 = found.yaml 의 것 + round_trip_delay. seen = 거짓이면 녹화로 가릴 수 없는 값
#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

#include "robots/robot_physics.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_twin/calibration/calibrate.hpp"

namespace physical_ai::twin {

inline srf_engine::Json fit_json(const std::string& robot, const std::vector<std::string>& recordings, const srf_twin::Calibration& calibration) {
  using srf_engine::Json;
  Json out = Json::object(), source = Json::array(), fit = Json::object();
  for (const auto& path : recordings) source.push(std::filesystem::path(path).filename().string());  // 이 PC 의 경로는 적지 않는다
  const auto add = [&fit](const char* name, double value, double sigma, double typical, const char* unit, double spread) {
    Json one = Json::object();
    one["value"] = value, one["sigma"] = sigma, one["typical"] = typical, one["unit"] = unit, one["seen"] = sigma < 0.5 * spread;  // report.txt 의 "가릴 수 없음" 과 같은 선
    fit[name] = one;
  };
  const auto& found = calibration.found;
  for (std::size_t i = 0; i < sim::kPhysicsCount; ++i) add(sim::kPhysics[i].name, found[i], calibration.sigma[i], sim::kPhysics[i].typical, sim::kPhysics[i].unit, sim::kPhysics[i].spread);
  const auto &command = sim::kPhysics[sim::kCommandDelay], &status = sim::kPhysics[sim::kStatusDelay];
  add("round_trip_delay", found[sim::kCommandDelay] + found[sim::kStatusDelay], calibration.round_trip_sigma, command.typical + status.typical, "s", command.spread);
  out["robot"] = robot, out["source"] = source, out["fit"] = fit;
  return out;
}

}  // namespace physical_ai::twin
