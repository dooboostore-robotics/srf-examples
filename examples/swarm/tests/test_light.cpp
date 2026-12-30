// 관제 화면의 색은 시킨 색이 아니라 LED 모듈이 내는 색이다
#include "simulator/hardwares/simulated_light_hardware.hpp"
#include "test_framework.hpp"

using namespace swarm;

SRF_TEST(the_light_says_what_it_gives_not_what_it_was_told) {
  SimulatedLightHardware good, broken(true);
  CHECK(!good.color());  // 아직 붙지 않았다: 모른다
  good.start(), broken.start();
  good.set_color({1.0, 0.5, 2.0}), broken.set_color({1.0, 0.5, 0.0});
  CHECK((*good.color())[0] == 1.0 && (*good.color())[1] == 128.0 / 255.0 && (*good.color())[2] == 1.0);  // 8 비트, 1 까지
  CHECK((*broken.color() == Vec3{}));
  good.disconnect();
  CHECK(!good.color());
}
