#include "policy/policy_folder.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include "srf_engine/util/hash.hpp"
#include "srf_engine/util/yaml.hpp"

namespace rl_recycling {
namespace {

int total(const std::vector<PolicyField>& fields) {
  int sum = 0;
  for (const auto& field : fields) sum += field.size;
  return sum;
}

std::string text(const PolicyField& field) { return field.name + "[" + std::to_string(field.size) + (field.unit.empty() ? "" : " " + field.unit) + "]"; }

void check_fields(const char* what, const srf_engine::Json& given, const std::vector<PolicyField>& wanted) {
  if (!given.is_array()) throw std::runtime_error(std::string(what) + " 가 목록이 아니다");
  const auto& list = given.as_array();
  for (std::size_t i = 0; i < std::max(list.size(), wanted.size()); ++i) {
    const PolicyField field = i < list.size() ? PolicyField{list[i]["name"].as_string(), static_cast<int>(list[i]["size"].as_int()), list[i]["unit"].as_string()} : PolicyField{};
    if (i >= wanted.size() || !(field == wanted[i]))
      throw std::runtime_error(std::string(what) + " " + std::to_string(i + 1) + " 번째: " + (i < list.size() ? text(field) : "없음") + " (코드는 " +
                               (i < wanted.size() ? text(wanted[i]) : "없음") + ")");
  }
}

std::string text(const PolicyImage& image) {
  std::string out = image.name + "[";
  for (const auto n : image.size) out += std::to_string(n) + " ";
  return out + image.unit + "]";
}

void check_images(const srf_engine::Json& given, const std::vector<PolicyImage>& wanted) {
  std::vector<PolicyImage> found;
  if (given.is_array())
    for (const auto& one : given.as_array()) {
      PolicyImage image{one["name"].as_string(), {}, one["unit"].as_string()};
      for (const auto& n : one["size"].as_array()) image.size.push_back(n.as_int());
      found.push_back(std::move(image));
    }
  if (found == wanted) return;
  std::string reason = "images:";
  for (const auto& image : found) reason += " " + text(image);
  reason += " (코드는";
  for (const auto& image : wanted) reason += " " + text(image);
  throw std::runtime_error(reason + (wanted.empty() ? " 없음)" : ")"));
}

}  // namespace

const PolicySpec& nav_spec() {
  static const PolicySpec spec{"nav", 10.0,
                               {{"path", 10, "m"}, {"lidar", 36, "m"}, {"velocity", 2}, {"gyro", 1, "rad/s"}, {"previous_action", 4}, {"goal", 3}, {"goal_yaw", 2}, {"holding", 1}},
                               {{"linear_velocity", 1, "m/s"}, {"angular_velocity", 1, "rad/s"}}};
  return spec;
}

const PolicySpec& pick_spec() {
  static const PolicySpec spec{"pick", 20.0,
                               {{"joint_position", 4, "rad"}, {"gripper_position", 1, "m"}, {"tip_to_grasp", 3, "m"}, {"tip_pitch", 1, "rad"}, {"object_age", 1, "s"}, {"previous_action", 5}},
                               {{"joint_delta", 4, "rad"}, {"finish", 1}}};
  return spec;
}

std::string PolicyFolder::load(const std::string& folder, const PolicySpec& spec) {
  policy_.unload();
  if (folder.empty()) return "policy_folder 가 비었다";
  try {
    const auto yaml = srf_engine::yaml::load(folder + "/policy.yaml");
    if (yaml["format"].as_int() != 1) throw std::runtime_error("format 이 1 이 아니다");
    if (yaml["task"].as_string() != spec.task) throw std::runtime_error("task 가 " + yaml["task"].as_string() + " 다 (코드는 " + spec.task + ")");
    if (std::abs(yaml["rate_hz"].as_double() - spec.rate_hz) > 1e-6) throw std::runtime_error("rate_hz 가 코드 (" + std::to_string(spec.rate_hz) + ") 와 다르다");
    check_fields("observations", yaml["observations"], spec.observations);
    check_fields("actions", yaml["actions"], spec.actions);
    check_images(yaml["images"], spec.images);
    if (!yaml["normalization"]["inside_onnx"].as_bool()) throw std::runtime_error("normalization.inside_onnx 가 true 가 아니다");

    const std::string path = folder + "/policy.onnx";
    std::ifstream file(path, std::ios::binary);
    if (!file) throw std::runtime_error("policy.onnx 가 없다");
    std::ostringstream bytes;
    bytes << file.rdbuf();
    if (srf_engine::hash::hex(srf_engine::hash::sha256(bytes.str())) != yaml["onnx_sha256"].as_string()) throw std::runtime_error("policy.onnx 의 해시가 onnx_sha256 과 다르다");

    rl_recycling::OnnxPolicy candidate;
    candidate.load(path);
    if (candidate.inputs() != total(spec.observations) || candidate.outputs() != total(spec.actions))
      throw std::runtime_error("policy.onnx 입출력 " + std::to_string(candidate.inputs()) + " → " + std::to_string(candidate.outputs()) + " (코드는 " +
                               std::to_string(total(spec.observations)) + " → " + std::to_string(total(spec.actions)) + ")");
    const auto same = [](const PolicyImage& ours, const OnnxPolicy::Image& theirs) { return ours.name == theirs.name && ours.size == theirs.size; };
    if (!std::equal(spec.images.begin(), spec.images.end(), candidate.images().begin(), candidate.images().end(), same)) throw std::runtime_error("policy.onnx 의 영상 입력이 policy.yaml 의 images 와 다르다");
    policy_ = std::move(candidate);
    return {};
  } catch (const std::exception& error) {
    return error.what();
  }
}

}  // namespace rl_recycling
