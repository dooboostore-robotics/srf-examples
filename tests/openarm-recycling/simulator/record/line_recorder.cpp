#include "record/line_recorder.hpp"

#include <algorithm>
#include <cstdio>
#include <stdexcept>
#include <utility>

#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/physics.hpp"

namespace openarm_recycling {

LineRecorder::LineRecorder(std::string path) : path_(std::move(path)), rows_(path_ + ".bin", std::ios::binary) {
  if (!rows_) throw std::runtime_error("cannot write " + path_ + ".bin");
}

LineRecorder::~LineRecorder() {
  srf_engine::Json head;
  auto names = srf_engine::Json::array();
  for (const auto& motor : motors_) names.push(srf_engine::Json(motor.name));
  head["motors"] = names, head["items"] = items_;
  head["row"] = srf_engine::Json("time, then position, velocity and target of each motor, then the items");
  head["item_slots"] = srf_engine::Json(kItems), head["item_values"] = srf_engine::Json(kItemValues);
  std::ofstream(path_ + ".json") << head.dump() << "\n";
  if (!rows_.flush()) std::fprintf(stderr, "[record] %s.bin is not complete\n", path_.c_str());
}

void LineRecorder::find_motors(const srf_simulator::World& world) {
  const auto* model = world.physics()->model();
  motors_.clear();
  for (int a = 0; a < model->nu; ++a) {
    const int joint = model->actuator_trnid[2 * a];
    motors_.push_back({mj_id2name(model, mjOBJ_ACTUATOR, a), a, model->jnt_qposadr[joint], model->jnt_dofadr[joint]});
  }
  model_ = model;
}

srf_engine::Json LineRecorder::described(const srf_simulator::World& world, const LineItem& item) const {
  srf_engine::Json out;
  out["name"] = srf_engine::Json(item.name), out["kind"] = srf_engine::Json(item.item.kind), out["variant"] = srf_engine::Json(item.item.variant), out["crushed"] = srf_engine::Json(item.item.crushed);
  auto shapes = srf_engine::Json::array();
  const auto* physics = world.physics();
  const auto* model = physics->model();
  const auto* solid = dynamic_cast<const srf_simulator::Solid*>(world.find(item.name));
  const int body = solid != nullptr ? physics->body(solid->body) : -1;
  if (body < 0) return out;
  out["mass"] = srf_engine::Json(model->body_mass[body]);
  for (int g = model->body_geomadr[body]; g >= 0 && g < model->body_geomadr[body] + model->body_geomnum[body]; ++g) {
    if ((model->geom_contype[g] | model->geom_conaffinity[g]) == 0) continue;
    srf_engine::Json shape;
    shape["type"] = srf_engine::Json(static_cast<int>(model->geom_type[g])), shape["friction"] = srf_engine::Json(model->geom_friction[3 * g]);
    auto size = srf_engine::Json::array(), at = srf_engine::Json::array();
    for (int k = 0; k < 3; ++k) size.push(srf_engine::Json(model->geom_size[3 * g + k])), at.push(srf_engine::Json(model->geom_pos[3 * g + k]));
    shape["size"] = size, shape["at"] = at;
    shapes.push(shape);
  }
  out["shapes"] = shapes;
  return out;
}

void LineRecorder::update(srf_simulator::World& world, const std::vector<LineItem>& items) {
  const auto* physics = world.physics();
  if (physics == nullptr || physics->model() == nullptr) return;
  if (physics->model() != model_) find_motors(world);
  const auto* data = physics->data();
  while (items_.as_array().size() < items.size()) {  // 막 나온 것은 다음 걸음에 모델에 있다
    const auto next = described(world, items[items_.as_array().size()]);
    if (!next.contains("mass")) break;
    items_.push(next);
  }
  row_.assign(1, static_cast<float>(world.time()));
  for (const auto& motor : motors_) for (const double value : {data->qpos[motor.position], data->qvel[motor.velocity], data->ctrl[motor.actuator]}) row_.push_back(static_cast<float>(value));
  int written = 0;
  for (std::size_t i = items.size(); i-- > 0 && written < kItems;) {
    const auto* body = items[i].ended.empty() ? world.find(items[i].name) : nullptr;
    if (body == nullptr) continue;
    row_.push_back(static_cast<float>(i));
    for (const double value : {body->pose.x, body->pose.y, body->z, body->orientation[0], body->orientation[1], body->orientation[2], body->orientation[3]}) row_.push_back(static_cast<float>(value));
    ++written;
  }
  for (; written < kItems; ++written) row_.push_back(-1.0F), row_.insert(row_.end(), kItemValues - 1, 0.0F);
  rows_.write(reinterpret_cast<const char*>(row_.data()), static_cast<std::streamsize>(row_.size() * sizeof(float)));
}

}  // namespace openarm_recycling
