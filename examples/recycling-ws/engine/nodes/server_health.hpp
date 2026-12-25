#pragma once

#include <chrono>
#include <string>

#include "srf_engine/util/http.hpp"
#include "srf_engine/util/json.hpp"

// 추론 서버 (검출기 · VLA) 의 GET /health 를 노드가 직접 본다 → 그 노드의 status 토픽에 싣는다
//   (viz 는 토픽만 본다 — 브라우저가 서버에 붙으면 "브라우저 → 서버" 만 보여 로봇이 닿는지와 달랐다)
namespace srf_recycling_ws {

// "http://host:port/act" → "http://host:port"
inline std::string server_base(const std::string& url) {
  const auto scheme = url.find("://");
  return url.substr(0, url.find('/', scheme == std::string::npos ? 0 : scheme + 3));
}

// "http://host:port/detect/sim_v3" → "sim_v3" (안 골랐으면 ""). 토픽으로 나간다: ? 뒤의 열쇠는 이름이 아니다
inline std::string detect_model(const std::string& url) {
  const std::string shown = srf_engine::http::shown_url(url);
  const auto at = shown.find("/detect/");
  return at == std::string::npos ? "" : shown.substr(at + 8);
}

// {"url": 서버 주소, "ok", "at": 잰 시각 (epoch ms), "ms": 왕복, "name"·"model"·"models"·"loaded"·"loading"·"error"·"stats"·"last" (서버가 준 것 — cloude_ai_server 는 호출 통계 · 마지막 호출) 또는 "error" (닿지 않음)}
inline srf_engine::Json server_health(const std::string& url, double timeout_s = 2.0) {
  srf_engine::Json out = srf_engine::Json::object();
  const std::string base = server_base(url);
  out["url"] = srf_engine::http::shown_url(base);  // 토픽으로 나간다: 주소 속 열쇠는 빼고
  out["at"] = std::chrono::duration<double, std::milli>(std::chrono::system_clock::now().time_since_epoch()).count();
  const auto t0 = std::chrono::steady_clock::now();
  const auto response = srf_engine::http::get(base + "/health", timeout_s);
  out["ms"] = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  const auto body = response.ok ? srf_engine::Json::parse(response.body) : std::nullopt;
  out["ok"] = body.has_value() && (*body)["ok"].as_bool();
  if (body) {
    for (const char* key : {"name", "model", "models", "loaded", "loading", "error", "stats", "last"})
      if (body->contains(key)) out[key] = (*body)[key];
  } else {
    out["error"] = response.error.empty() ? "http " + std::to_string(response.status) : response.error;
  }
  return out;
}

}  // namespace srf_recycling_ws
