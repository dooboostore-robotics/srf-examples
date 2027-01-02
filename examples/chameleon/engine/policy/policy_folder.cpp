#include "engine/policy/policy_folder.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <utility>

#include "srf_engine/util/hash.hpp"
#include "srf_engine/util/yaml.hpp"

namespace chameleon {
namespace {

int total(const std::vector<PolicyField>& fields) {
  int sum = 0;
  for (const auto& field : fields) sum += field.size;
  return sum;
}

void check_fields(const std::string& what, const srf_engine::Json& given, const std::vector<PolicyField>& wanted) {
  if (!given.is_array()) throw std::runtime_error(what + " is no list");
  const auto& list = given.as_array();
  const auto text = [](const PolicyField& field) { return field.name + " [" + std::to_string(field.size) + " " + field.unit + "]"; };
  for (std::size_t i = 0; i < std::max(list.size(), wanted.size()); ++i) {
    const auto field = i < list.size() ? PolicyField{list[i]["name"].as_string(), static_cast<int>(list[i]["size"].as_int()), list[i]["unit"].as_string()} : PolicyField{};
    const auto ours = i < wanted.size() ? wanted[i] : PolicyField{};
    if (!(field == ours)) throw std::runtime_error(what + " " + std::to_string(i + 1) + ": " + text(field) + ", the code has " + text(ours));
  }
}

}  // namespace

std::string PolicyFolder::load(const std::string& folder, const PolicySpec& spec) {
  try {
    const auto yaml = srf_engine::yaml::load(folder + "/policy.yaml");
    if (yaml["format"].as_int() != 1 || yaml["task"].as_string() != spec.task || std::abs(yaml["rate_hz"].as_double() - spec.rate_hz) > 1e-6 || !yaml["normalization"]["inside_onnx"].as_bool())
      throw std::runtime_error("policy.yaml is not for the task " + spec.task + " at " + std::to_string(spec.rate_hz) + " Hz");
    check_fields("observations", yaml["observations"], spec.observations), check_fields("actions", yaml["actions"], spec.actions);
    std::ifstream file(folder + "/policy.onnx", std::ios::binary);
    const std::string bytes(std::istreambuf_iterator<char>(file), {});
    if (srf_engine::hash::hex(srf_engine::hash::sha256(bytes)) != yaml["onnx_sha256"].as_string()) throw std::runtime_error("policy.onnx is not the one policy.yaml tells about");
    OnnxPolicy next;
    next.load(folder + "/policy.onnx");
    if (next.inputs() != total(spec.observations) || next.outputs() != total(spec.actions)) throw std::runtime_error("policy.onnx has other sizes than policy.yaml");
    policy_ = std::move(next);
    return {};
  } catch (const std::exception& error) {
    return error.what();
  }
}

}  // namespace chameleon
