#pragma once

// EngineOptions ↔ JSON: 시뮬레이터 --record 가 rgbd_slam/engine_options 토픽 (latched) 으로 담고, rgbd_slam_replay 가 읽어 같은 몸 (카메라 · 높이 · 창 · odom) 의 SLAM 스택을 띄운다.
#include <string>

#include "engine/engine.hpp"
#include "srf_engine/util/json.hpp"

namespace rgbd_slam {

inline constexpr const char* ENGINE_OPTIONS_TOPIC = "rgbd_slam/engine_options";

inline srf_engine::Json to_json(const EngineOptions& o) {
  auto j = srf_engine::Json::object();
  j["robot_description"] = o.robot_description;
  j["camera_points_topic"] = o.camera_points_topic;
  j["camera_depth_period"] = o.camera_depth_period;
  j["hold_height"] = o.hold_height;
  j["surface_voxel_size"] = o.surface_voxel_size;
  j["points_min_height"] = o.points_min_height;
  j["points_max_height"] = o.points_max_height;
  j["visual"] = o.visual;
  j["linear_search_window"] = o.linear_search_window;
  j["angular_search_window"] = o.angular_search_window;
  j["wheel_odom"] = o.wheel_odom;
  auto cameras = srf_engine::Json::array();
  for (const auto& c : o.cameras) cameras.push(c);
  j["cameras"] = cameras;
  j["merge_fixed_frame"] = o.merge_fixed_frame;
  j["lidar"] = o.lidar;
  return j;
}

inline EngineOptions engine_options_from_json(const srf_engine::Json& j) {
  EngineOptions o;
  o.robot_description = j["robot_description"].as_string();
  o.camera_points_topic = j["camera_points_topic"].as_string(o.camera_points_topic);
  o.camera_depth_period = j["camera_depth_period"].as_double(o.camera_depth_period);
  o.hold_height = j["hold_height"].as_double(o.hold_height);
  o.surface_voxel_size = j["surface_voxel_size"].as_double(o.surface_voxel_size);
  o.points_min_height = j["points_min_height"].as_double(o.points_min_height);
  o.points_max_height = j["points_max_height"].as_double(o.points_max_height);
  o.visual = j["visual"].as_bool(o.visual);
  o.linear_search_window = j["linear_search_window"].as_double(o.linear_search_window);
  o.angular_search_window = j["angular_search_window"].as_double(o.angular_search_window);
  o.wheel_odom = j["wheel_odom"].as_bool(o.wheel_odom);
  if (j["cameras"].is_array())
    for (const auto& c : j["cameras"].as_array()) o.cameras.push_back(c.as_string());
  o.merge_fixed_frame = j["merge_fixed_frame"].as_string(j["concatenate_fixed_frame"].as_string(o.merge_fixed_frame));  // 옛 이름: 2026-12-24 전의 녹화 (다시 못 찍는다)
  o.lidar = j["lidar"].as_bool(o.lidar);
  return o;
}

}  // namespace rgbd_slam
