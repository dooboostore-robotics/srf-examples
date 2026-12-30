#include "engine/teleop/phones.hpp"

#include <cstdint>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>

#include "srf_engine/app_config.hpp"

namespace openarm {

Phones::Phones(srf_engine::Context& context, const srf_engine::Json& phones, const srf_engine::Json& every) {
  std::set<std::int64_t> ports;
  std::map<std::string, std::map<std::string, srf_engine::ParamValue>> all;
  for (const auto& [prefix, own] : phones.as_object()) {
    auto values = srf_engine::to_parameters(every);
    for (auto& [key, value] : srf_engine::to_parameters(own)) values[key] = std::move(value);
    values["prefix"] = prefix;
    const auto port = values.find("wifi_port");
    if (port == values.end() || !std::holds_alternative<std::int64_t>(port->second)) throw std::runtime_error("phones." + prefix + ": wifi_port is missing");
    if (!ports.insert(std::get<std::int64_t>(port->second)).second) throw std::runtime_error("phones." + prefix + ": another phone has the same wifi_port. A phone does not say who it is, so each needs its own");
    all.emplace(prefix, std::move(values));
  }
  if (all.empty()) throw std::runtime_error("phones: no phone is listed");
  for (auto& [prefix, values] : all) nodes_.push_back(std::make_unique<iphone_srf::SensorStreamNode>(context, prefix + "/sensor_stream", std::move(values)));
}

}  // namespace openarm
