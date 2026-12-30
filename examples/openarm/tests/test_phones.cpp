// 아이폰 여럿 (engine/teleop/phones.hpp): 폰은 포트로만 가르니 같은 포트나 빠진 포트는 켜기 전에 말한다. 받는 것 자체의 시험은 iphone-srf 에. ./run-tests.sh
#include <stdexcept>
#include <string>

#include "engine/teleop/phones.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/util/json.hpp"
#include "test_framework.hpp"

namespace {

std::string refusal(const std::string& phones) {
  srf_engine::Context context;
  try {
    const openarm::Phones nodes(context, srf_engine::Json::parse(phones).value(), srf_engine::Json::parse(R"({"connection": "wifi"})").value());
  } catch (const std::runtime_error& error) {
    return error.what();
  }
  return "";
}

}  // namespace

SRF_TEST(phones_need_a_port_of_their_own) {
  CHECK_EQ(std::string(), refusal(R"({"iphone_left": {"wifi_port": 45678}, "iphone_right": {"wifi_port": 45679}})"));
  CHECK(refusal(R"({"iphone_left": {"wifi_port": 45678}, "iphone_right": {"wifi_port": 45678}})").find("same wifi_port") != std::string::npos);
  CHECK(refusal(R"({"iphone_left": {"wifi_port": 45678}, "iphone_right": {}})").find("wifi_port is missing") != std::string::npos);
  CHECK(refusal("{}").find("no phone") != std::string::npos);
}
