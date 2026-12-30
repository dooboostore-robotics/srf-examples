#pragma once

#include <memory>
#include <vector>

#include "iphone_srf/nodes/sensor_stream/sensor_stream_node.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/util/json.hpp"

namespace openarm {

// 와이파이로 붙는 아이폰들: 폰마다 <prefix>/sensor_stream 노드 하나. 폰은 제 이름을 말하지 않으므로 받는 포트로 가른다
class Phones {
 public:
  // phones: prefix → 그 폰만의 값 (configs/phones.yaml) · every: 모든 폰에 똑같은 값 (configs/sensor_stream.yaml). 포트가 겹치면 std::runtime_error
  Phones(srf_engine::Context& context, const srf_engine::Json& phones, const srf_engine::Json& every);

 private:
  std::vector<std::unique_ptr<iphone_srf::SensorStreamNode>> nodes_;
};

}  // namespace openarm
