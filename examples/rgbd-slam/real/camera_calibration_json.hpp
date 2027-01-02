#pragma once

// 카메라의 공장 보정값 ↔ JSON: 기록의 engine_options 에 담고 --replay 가 읽는다
#include <optional>
#include <string>

#include "realsense_srf/hardware/realsense_base_hardware.hpp"
#include "srf_engine/util/json.hpp"

namespace rgbd_slam {

inline srf_engine::Json to_json(const realsense_srf::CameraCalibration& c) {
  using srf_engine::Json;
  const auto numbers = [](const auto& values) {
    auto out = Json::array();
    for (const double value : values) out.push(value);
    return out;
  };
  const auto lens = [&numbers](const realsense_srf::CameraIntrinsics& k, const realsense_srf::LensDistortion& d) {
    auto out = Json::object();
    out["width"] = static_cast<std::int64_t>(k.width), out["height"] = static_cast<std::int64_t>(k.height);
    out["fx"] = k.fx, out["fy"] = k.fy, out["cx"] = k.cx, out["cy"] = k.cy;
    out["distortion_model"] = d.model, out["distortion"] = numbers(d.coeffs);
    return out;
  };
  auto j = Json::object();
  j["depth"] = lens(c.depth, c.depth_distortion);
  j["color"] = lens(c.color, c.color_distortion);
  j["color_from_depth_r"] = numbers(c.color_from_depth.r);
  j["color_from_depth_t"] = numbers(c.color_from_depth.t);
  return j;
}

// 없거나 모양이 틀리면 nullopt. 장치의 값은 float 라 float 로 되돌린다: JSON 의 15 자리로는 double 의 끝 자리가 달라져 구름이 한 비트씩 어긋난다
inline std::optional<realsense_srf::CameraCalibration> calibration_from_json(const srf_engine::Json& j) {
  using srf_engine::Json;
  const auto number = [](const Json& value) { return static_cast<double>(static_cast<float>(value.as_double(0.0))); };
  const auto numbers = [&number](const Json& values, auto& out) {
    if (!values.is_array() || values.as_array().size() != std::size(out)) return false;
    for (std::size_t i = 0; i < std::size(out); ++i) out[i] = number(values.as_array()[i]);
    return true;
  };
  const auto lens = [&](const Json& from, realsense_srf::CameraIntrinsics& k, realsense_srf::LensDistortion& d) {
    k.width = static_cast<int>(from["width"].as_int(0)), k.height = static_cast<int>(from["height"].as_int(0));
    k.fx = number(from["fx"]), k.fy = number(from["fy"]), k.cx = number(from["cx"]), k.cy = number(from["cy"]);
    d.model = from["distortion_model"].as_string();
    return k.width > 0 && k.height > 0 && k.fx > 0.0 && k.fy > 0.0 && numbers(from["distortion"], d.coeffs);
  };
  realsense_srf::CameraCalibration c;
  if (!j.is_object() || !lens(j["depth"], c.depth, c.depth_distortion) || !lens(j["color"], c.color, c.color_distortion)) return std::nullopt;
  if (!numbers(j["color_from_depth_r"], c.color_from_depth.r) || !numbers(j["color_from_depth_t"], c.color_from_depth.t)) return std::nullopt;
  return c;
}

}  // namespace rgbd_slam
