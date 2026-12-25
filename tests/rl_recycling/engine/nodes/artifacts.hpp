#pragma once
// 로봇 App 의 파일 폴더 — Context::artifacts_directory() = <artifacts>/<App 이름>/ (srf-engine 이 만든다)
//   configs/ (정책 · 팔 자세 · 보정 · ml/model.json) · maps/
//   환경 변수가 있으면 그 폴더 하나만 바꾼다. artifacts 를 안 쓰는 App (object-detector · 시험 · 도구) 은 빌드 때 정한 로봇 폴더 (CMake) 를 본다
#include <filesystem>
#include <string>

#include "srf_engine/context.hpp"
#include "srf_engine/util/env.hpp"

#ifndef RL_RECYCLING_CONFIG_DIR
#define RL_RECYCLING_CONFIG_DIR "artifacts/rl_recycling/configs"
#endif

namespace rl_recycling {

inline std::filesystem::path configs_dir(const srf_engine::Context& context) {
  const std::string fallback = context.artifacts_directory().empty() ? std::string(RL_RECYCLING_CONFIG_DIR)
                                                                     : (std::filesystem::path(context.artifacts_directory()) / "configs").string();
  return srf_engine::env::get("RL_RECYCLING_CONFIG_DIR", fallback);
}
// 보정 (detector/ · offset/) — 기본은 configs 와 같은 폴더
inline std::filesystem::path calibration_dir(const srf_engine::Context& context) {
  return srf_engine::env::get("RL_RECYCLING_CALIBRATION_DIR", configs_dir(context).string());
}
// 미션 정책 (<이름>.yaml · schema.yaml)
inline std::filesystem::path policy_dir(const srf_engine::Context& context) {
  return srf_engine::env::get("RL_RECYCLING_POLICY_DIR", (configs_dir(context) / "policy" / "mission").string());
}

}  // namespace rl_recycling
