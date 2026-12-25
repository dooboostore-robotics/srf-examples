#pragma once

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "realsense_srf/depth_processing.hpp"
#include "srf_engine/util/json.hpp"

// 손목 RealSense 에 비친 자기 그리퍼 자리 (recycling-ws 의 engine/nodes/camera/gripper_mask 에서 구름에 쓰는 것만).
//   카메라가 link5 에 붙어 있어 화면 속 그리퍼는 벌림 하나로만 바뀐다. 벌림마다 재 둔 다각형 중 지금에 가장 가까운 것을 쓴다
namespace points_map_surface {

class GripperMask {
 public:
  explicit GripperMask(const std::string& path) {
    std::stringstream text;
    text << std::ifstream(path).rdbuf();
    const auto json = srf_engine::Json::parse(text.str());
    if (json) {
      for (const auto& mask : (*json)["masks"].as_array()) {
        std::vector<realsense_srf::Polygon> polygons;
        for (const auto& points : mask["rgb"].as_array()) {
          auto& polygon = polygons.emplace_back();
          for (const auto& p : points.as_array()) polygon.push_back({p.as_array().at(0).as_double(), p.as_array().at(1).as_double()});
        }
        masks_.emplace_back(mask["grip"].as_double(), std::move(polygons));
      }
    }
    if (masks_.empty()) throw std::runtime_error("points_map_surface: 그리퍼 마스크를 읽지 못했다: " + path);
  }
  // grip: gripper_left_joint (m). 컬러 영상 좌표 (0 ~ 1000)
  [[nodiscard]] const std::vector<realsense_srf::Polygon>& at(double grip) const {
    return std::min_element(masks_.begin(), masks_.end(), [grip](const auto& a, const auto& b) { return std::abs(a.first - grip) < std::abs(b.first - grip); })->second;
  }

 private:
  std::vector<std::pair<double, std::vector<realsense_srf::Polygon>>> masks_;
};

}  // namespace points_map_surface
