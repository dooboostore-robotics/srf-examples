#pragma once
// 관제 (DispatcherNode) 에게 부탁하는 화면 쪽. 웹 · Qt 가 같이 쓴다. 관제는 viz-web 안에 하나뿐이고, 화면은 그 서비스를 부르기만 한다.
//   부르는 동안 막힌다 (작업 스레드에서). 관제가 없거나 답이 없으면 예외, 관제가 있는 App 이 둘이면 고르지 않고 예외 (stop 만은 모두에게)
#include <string>

#include "srf_engine/msgs.hpp"
#include "srf_engine/net/app_filter.hpp"
#include "srf_engine/util/json.hpp"

namespace srf_engine {
class Context;
}

namespace multi_control {

class FleetClient {
 public:
  explicit FleetClient(srf_engine::Context& context, srf_engine::net::AppFilter owner = {"/.*/"});  // owner: 관제가 있는 App. 보는 로봇 (★) 과 상관없이 찾는다

  [[nodiscard]] srf_engine::Json status() const;
  [[nodiscard]] srf_engine::Json plan(const std::string& policy, double handoff) const;
  srf_engine::msgs::TriggerResponse run(const std::string& policy, double handoff) const;
  srf_engine::msgs::TriggerResponse go_home() const;
  srf_engine::msgs::TriggerResponse stop() const;
  srf_engine::msgs::TriggerResponse clear(const std::string& robot) const;  // 끊긴 로봇을 치웠다: 막아 둔 자리를 푼다

 private:
  template <class Response, class Request>
  Response call(const std::string& method, const Request& request) const;

  srf_engine::Context& context_;
  srf_engine::net::AppFilter owner_;
};

}  // namespace multi_control
