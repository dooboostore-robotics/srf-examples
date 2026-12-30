#pragma once
// 시뮬 로봇 app 의 몸통
#include <optional>
#include <string>

#include "srf_engine/util/args.hpp"

namespace twin_test {

// args 는 main.cpp 의 usage. 돌려주는 것: 창에서 다른 세상을 골랐으면 그 이름 (잰 것의 날짜_시각, 빈 글 = 처음 방), 그냥 닫았으면 nullopt
std::optional<std::string> run_simulator(int argc, char** argv, const srf_engine::Args& args);

}  // namespace twin_test
