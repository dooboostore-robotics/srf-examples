// Qt 의 OpenArm 탭의 손잡이 (openarm-srf/viz/qt/arm_view/arm_handle.hpp): 끈 만큼 손이 간다, 못 가는 자리, 손가락. ./run-tests.sh
#include <cmath>
#include <map>
#include <string>

#include "qt/arm_view/arm_handle.hpp"
#include "srf_viz/core/queue_dispatcher.hpp"
#include "test_framework.hpp"
#include "tests/fake_arm.hpp"

SRF_TEST(arm_handle_takes_the_hand_where_it_is_dragged) {
  const openarm_srf::ArmsConfig arms(srf_engine::Json::parse(R"({"root_frame": "root", "tips": {"left": "tip"},
    "controllers": {"left": ["left_x", "left_y"], "left_gripper": ["left_finger"]}})").value());
  const auto slide = [](const std::string& name, const std::string& parent, const std::string& child, const std::string& axis, const std::string& upper) {
    return "<link name=\"" + child + "\"/><joint name=\"" + name + "\" type=\"prismatic\"><parent link=\"" + parent + "\"/><child link=\"" + child + "\"/><axis xyz=\"" + axis +
           "\"/><limit lower=\"0\" upper=\"" + upper + "\" effort=\"1\" velocity=\"1\"/></joint>";
  };
  const std::string urdf = "<robot name=\"arm\"><link name=\"root\"/>" + slide("left_x", "root", "a", "1 0 0", "0.5") + slide("left_y", "a", "tip", "0 1 0", "0.5") + slide("left_finger", "tip", "f", "0 1 0", "0.04") + "</robot>";

  openarm::testing::FakeArm fake;
  srf_engine::Context viz(fake.viewer("viz_qt"));
  srf_viz::core::QueueDispatcher screen;
  openarm_srf::viz::ArmTeleop teleop(viz, arms, nullptr);
  openarm_srf::viz::ArmMover mover(teleop, screen);
  auto handles = openarm_srf::viz::ArmHandle::of(urdf, arms, mover);
  CHECK(handles.size() == 1);
  if (handles.empty()) return;
  auto& arm = handles.front();
  CHECK(arm.side() == "left" && !arm.held());

  // 위에서 본다: 1 m = 1000 px, x 는 오른쪽, y 는 위
  srf_viz::qt::TipHandle::Eye eye;
  eye.project = [](const srf_engine::msgs::Vector3& p) { return std::optional(QPointF(p.x * 1000.0, -p.y * 1000.0)); };
  eye.right = {1, 0, 0}, eye.up = {0, 1, 0}, eye.away = {0, 0, -1};
  CHECK(!arm.pick(eye, QPointF(100, -100)));  // 관절값을 아직 못 들었다
  arm.hear({{"left_x", 0.1}, {"left_y", 0.1}, {"left_finger", 0.01}});
  const auto ball = arm.pick(eye, QPointF(100, -100));
  CHECK(ball && ball->part.kind == srf_viz::qt::TipHandle::Kind::Ball);

  arm.drag(eye, {srf_viz::qt::TipHandle::Kind::Ball, 0}, QPointF(100, -100), QPointF(300, -200));
  CHECK(arm.held() && arm.goal() && arm.goal()->reached);
  if (arm.goal()) CHECK(std::abs(arm.hand(arm.goal()->q).x - 0.3) < 0.003 && std::abs(arm.hand(arm.goal()->q).y - 0.2) < 0.003);
  arm.drag(eye, {srf_viz::qt::TipHandle::Kind::Ball, 0}, QPointF(300, -200), QPointF(900, -200));  // 관절의 끝 너머
  CHECK(arm.goal() && !arm.goal()->reached);
  arm.let_go();
  CHECK(!arm.held() && !arm.goal());

  arm.drag(eye, {srf_viz::qt::TipHandle::Kind::Finger, 1}, QPointF(0, 0), QPointF(0, -10));
  CHECK(!arm.goal());            // 손가락은 팔을 옮기지 않는다
  CHECK(!arm.open_gripper());    // "팔 움직이기" 를 켜지 않은 화면은 아무것도 보내지 않는다
}
