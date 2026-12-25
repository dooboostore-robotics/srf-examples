// 물품 모양: 씨가 물건 파일까지 가서 모양이 여럿 나온다. 씨를 안 넘기면 늘 0 번 모양이라 학습 그림이 다 같아진다
#include <map>
#include <random>
#include <set>
#include <string>
#include <vector>

#include "test_framework.hpp"
#include "world/recycling_world.hpp"

namespace {
using namespace rl_recycling::sim;

RecyclableItem make(Category category, unsigned seed) {
  RecyclableItem item;
  item.category = category;
  std::mt19937 rng(seed);
  build_item(item, rng);
  return item;
}

std::vector<double> look(const RecyclableItem& item) {  // 꼭짓점 · 자리 · 색을 다 늘어놓은 것
  std::vector<double> out;
  for (const auto& part : item.parts) {
    out.insert(out.end(), {part.offset.t.x, part.offset.t.y, part.offset.t.z});
    for (const auto& c : part.material.color) out.push_back(c);
    for (const auto& triangle : part.mesh->positions)
      for (const auto& v : triangle) out.insert(out.end(), {v.x, v.y, v.z});
  }
  return out;
}
}  // namespace

SRF_TEST(items_take_their_shape_from_the_seed) {
  for (const auto category : {Category::Can, Category::Pet, Category::Paper}) {
    std::map<std::string, std::set<std::vector<double>>> looks;  // 변형마다
    int crushed = 0;
    constexpr int kSeeds = 200;
    for (unsigned seed = 0; seed < kSeeds; ++seed) {
      const auto item = make(category, seed);
      looks[item.variant].insert(look(item));
      crushed += item.variant.find("crushed") != std::string::npos ? 1 : 0;
    }
    for (const auto& [variant, shapes] : looks) {
      std::printf("  %s: 모양 %zu 가지\n", variant.c_str(), shapes.size());
      CHECK(shapes.size() >= 2);
    }
    const double expected = category == Category::Pet ? 0.7 * 0.25 : 0.25;  // 라벨 뜯은 병은 안 찌그러진다
    CHECK(std::abs(crushed / static_cast<double>(kSeeds) - expected) < 0.1);
    CHECK(look(make(category, 7)) == look(make(category, 7)));  // 같은 씨는 같은 모양
  }
}
