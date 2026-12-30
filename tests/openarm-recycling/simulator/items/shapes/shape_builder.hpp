#pragma once
// 지어낸 물건 하나를 부품으로 쌓는다. 자리는 물건의 축 (z, 바닥 = 0) 에서 잰 m
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "items/item.hpp"
#include "prints/print.hpp"

namespace openarm_recycling {

class ShapeBuilder {
 public:
  using Mesh = std::shared_ptr<const srf_simulator::Mesh>;
  using Map = std::function<srf_simulator::Vec3f(srf_simulator::Vec3f)>;

  void add(const std::string& name, const Mesh& mesh, double z, const std::array<double, 3>& color, srf_simulator::Surface surface);
  void warp(const Map& map);                                                     // 지금까지 쌓은 부품을 모두 같은 식으로 옮긴다
  void facet();                                                                  // 모두 접힌 금이 날카롭게 보이도록
  [[nodiscard]] Item finish(const std::string& kind, const std::string& variant, bool crushed, bool rolls, double mass);  // 바닥과 가운데를 맞추고, 무게와 부딪히는 모양 (rolls: 원기둥, 아니면 상자) 을 단다
  [[nodiscard]] double height() const;  // 지금까지 쌓은 것의 꼭대기

  static bool taken(const srf_engine::Json& values, double across, double height);  // test_new 에 있는 크기인가 (설정의 avoid · apart)
  static srf_simulator::Surface surface(const Print& print);                     // 한 바퀴 감는 그림
  static Mesh faceted(const srf_simulator::Mesh& mesh);  // 접힌 금이 날카롭게 보이도록 법선을 다시 (구긴 것)
  static double corner(double angle, double square);  // 둥근 몸을 네모나게: 이 각에서 반지름의 배율 (square: 2 = 둥근 몸, 클수록 네모)
  static srf_simulator::Surface metal(double roughness);
  static std::vector<srf_simulator::Vec2f> fine(const std::vector<srf_simulator::Vec2f>& profile, double step = 0.004);  // 구길 수 있게 사이를 채운 윤곽

 private:
  std::vector<std::pair<std::string, srf_simulator::SolidPart>> parts_;
};

}  // namespace openarm_recycling
