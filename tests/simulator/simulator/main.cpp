// 시나리오를 창으로 보면서 실시간으로 돌린다 (srf-simulator 의 SceneWindow: 진실 화면 · WASD/QZ 주행 · Ctrl 끌기로 물체 편집 · 오른쪽 카메라 탭). 끝나면 판정을 찍고, 통과면 0 / 아니면 1 로 나간다.
//   simulator_scenario                  시나리오 목록
//   simulator_scenario drone_walls      그 시나리오     --speed 2 (배속)   --headless (창 없이)   --hold (끝나도 창을 둔다)   --world 파일.yaml (configs/simulator/worlds 의 것 대신)   --screenshot 파일.png
#include <QApplication>
#include <QTimer>
#include <QToolBar>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>
#include <string>

#include "panels/teleop_panel.hpp"
#include "scenarios.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_simulator/simulator.hpp"
#include "realsense_simulator_panel.hpp"
#include "realsense_srf/simulator/hardware/simulated_realsense_hardware.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/scene/scene_view.hpp"
#include "srf_simulator/scene/shared_scene.hpp"
#include "srf_simulator/robots/wheeled_robot.hpp"
#include "srf_engine/math.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/nodes/robot_state_publisher_node.hpp"
#include "srf_tf/tf_topics.hpp"

namespace {
// 창의 키보드 텔레옵이 낸 cmd_vel 을 받아 로봇에 준다 (실제 로봇의 cmd_vel 구독과 같은 자리). 시나리오가 따로 주는 명령은 시나리오 쪽 drive 가 한다
class WindowNode final : public srf_engine::Node {
 public:
  WindowNode(srf_engine::Context& context, srf_simulator::SimulatorRobot& robot) : Node(context, "scenario_window") {
    subscribe<srf_engine::msgs::Twist>(
        "cmd_vel",
        [&robot](const srf_engine::msgs::Twist& twist) {
          if (auto* human = dynamic_cast<scenario::MobileManipulator*>(&robot)) human->set_command(twist);
          else if (auto* turtle = dynamic_cast<srf_simulator::robots::WheeledRobot*>(&robot)) turtle->set_command(twist);
        },
        srf_engine::QOS_COMMAND);
    // 실제 로봇 드라이버처럼 관절 위치를 joint_states 로 낸다 (50 Hz) — robot_state_publisher 가 URDF 로 TF 를 만든다
    if (auto* manipulator = dynamic_cast<scenario::MobileManipulator*>(&robot)) {
      timer_ = create_timer(0.02, [this, manipulator] {
        auto states = manipulator->joint_states();
        states.header.stamp = now();
        publish("joint_states", std::move(states));
      });
    }
  }

 private:
  srf_engine::Timer timer_;
};

// 작업 쪽 로봇 설명: 생성해 둔 URDF 파일 (artifacts/urdf/). 시뮬레이터 몸 (진실) 과 따로 고칠 수 있다
std::string read_robot_description() {
  std::ifstream file(std::string(SRF_SCENARIO_URDF_DIR) + "/mobile_manipulator.urdf");
  std::stringstream text;
  text << file.rdbuf();
  return text.str();
}
}  // namespace

int main(int argc, char** argv) {
  QApplication application(argc, argv);
  const srf_engine::Args args(argc, argv);
  const auto scenes = scenario::all();
  const std::string wanted = argc > 1 && argv[1][0] != '-' ? argv[1] : "";
  const scenario::Scenario* scene = nullptr;
  for (const auto& candidate : scenes) {
    if (candidate.name == wanted) scene = &candidate;
  }
  if (scene == nullptr) {
    std::printf("usage: simulator_scenario <name> [--world FILE.yaml] [--speed N] [--headless] [--hold] [--screenshot file.png [--shot-after S]] [--tf-check]\n");
    for (const auto& candidate : scenes) std::printf("  %-16s %s (%.0f s)\n", candidate.name.c_str(), candidate.about.c_str(), candidate.seconds);
    return wanted.empty() ? 0 : 2;
  }
  const bool headless = args.flag("--headless"), hold = args.flag("--hold");

  srf_engine::Context::Options options;
  options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  options.name = "simulator_scenario";
  srf_engine::App app(nullptr, options);

  std::unique_ptr<srf_simulator::World> world_owner;
  try {
    world_owner = scenario::new_world(*scene, args.get("--world", std::string()));
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[scenario] %s\n", error.what());
    return 2;
  }
  auto& world = *world_owner;
  auto* robot = scenario::robot_of(world);
  srf_simulator::Simulator simulator(app.context(), world, *robot);
  simulator.runner().set_speed(args.get("--speed", 1.0));

  std::atomic<bool> finished{false};
  // 리셋할 자리: 시작 0.5 초 뒤 (물건이 가라앉은 자리) 의 물건 · 로봇 자세. 시뮬레이션 스레드만 만진다
  struct Home {
    srf_simulator::WorldObject* object;
    srf_engine::msgs::Pose2D pose;
    double z;
  };
  std::vector<Home> home;
  double t = 0.0;  // 시뮬레이션 스레드만 만진다
  simulator.runner().add_listener([&](srf_simulator::World&) {
    if (home.empty() && t >= 0.5) {
      for (const auto& object : world.objects()) {
        if (object && !object->is_static) home.push_back({object.get(), object->pose, object->z});
      }
    }
    if (finished) return;  // 끝난 뒤 (--hold) 는 시나리오 명령을 멈춘다 — 사람이 WASD 로 몬다
    scene->drive(*robot, t);
    t += simulator.runner().dt();
    if (t >= scene->seconds && !finished) {
      simulator.runner().set_speed(0.0);  // 끝난 자리에서 멈춘다 (판정은 화면이 따라오는 몇 십 ms 뒤에 읽으니 계속 돌면 어긋난다)
      finished = true;
    }
  });

  WindowNode node(app.context(), *robot);
  // 이동 매니퓰레이터면 TF: robot_state_publisher (srf_tf, ROS 와 같은 노드) 가 URDF + joint_states → tf · tf_static · robot_description
  std::unique_ptr<srf_tf::RobotStatePublisherNode> robot_state;
  if (dynamic_cast<scenario::MobileManipulator*>(robot) != nullptr) {
    robot_state = std::make_unique<srf_tf::RobotStatePublisherNode>(
        app.context(), "robot_state_publisher", std::map<std::string, srf_engine::ParamValue>{{"robot_description", read_robot_description()}});
  }
  // --tf-check: 끝날 때 TF 토픽 (tf · tf_static) 을 받은 버퍼에서 base_link → 카메라 광학 프레임을 조회해 진실과 비교해 찍는다
  srf_tf::Buffer tf_buffer;
  std::unique_ptr<srf_tf::TransformListener> tf_listener;
  if (args.flag("--tf-check")) tf_listener = std::make_unique<srf_tf::TransformListener>(tf_buffer, node);
  // 진실 화면의 장면: 시뮬레이션 스레드가 60 Hz (실시간) 로 채운다 — 물체 = 각자 보고한 화면 조각 (그림 · 곡면), 로봇 = 진실 몸 (MuJoCo 형상)
  srf_simulator::SharedScene shared_scene;
  // 사무실 빛: 천장 조명 아래 실내 — 재질 그림 (CC0, 실제 반사율) 이 그대로 보이게 (기본값은 recycling-ws 실기 녹화에 맞춘 밝은 값)
  srf_simulator::render::Lighting office_light;
  office_light.key = 0.55F;
  office_light.fill = 0.15F;
  office_light.sky = {0.62F, 0.62F, 0.64F};
  office_light.ground = {0.42F, 0.41F, 0.40F};
  shared_scene.lighting = office_light;
  simulator.runner().add_listener([&shared_scene, robot](srf_simulator::World& current) {
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    if (wall < shared_scene.next_wall) return;
    shared_scene.next_wall = wall + 1.0 / 60.0;
    std::vector<srf_simulator::render::Instance> instances, overhead;
    srf_simulator::render::add_basic_world_instances(current, instances, &overhead);
    srf_simulator::render::add_visual_instances(robot->state().visuals, -1, instances);
    std::lock_guard<std::mutex> lock(shared_scene.mutex);
    shared_scene.instances = std::move(instances);
    shared_scene.overhead = std::move(overhead);
  });
  // 화면 편집 (Ctrl+끌기 옮기기 · Ctrl+Shift 들기 · Ctrl+Alt 돌리기): 인스턴스 id = world.objects() 순번 + 1 (고정 물체는 -1 이라 집히지 않는다).
  //   월드는 시뮬레이션 스레드만 만지니 거기로 보낸다
  const auto move_object = [&simulator](int id, std::optional<double> x, std::optional<double> y, std::optional<double> z, std::optional<double> yaw) {
    simulator.runner().post([=](srf_simulator::World& current) {
      auto& objects = current.objects();
      const auto index = static_cast<std::size_t>(id - 1);
      if (id < 1 || index >= objects.size()) return;
      auto& object = objects[index];
      if (!object || object->held || object->is_static) return;
      object->move_to(srf_engine::msgs::Pose2D{x.value_or(object->pose.x), y.value_or(object->pose.y), yaw.value_or(object->pose.theta)},
                      std::clamp(z.value_or(object->z), 0.0, 2.5));
    });
  };
  // 옮기기: 화면은 물체 가운데 (보이는 조각들의 평균) 가 갈 자리를 준다. 물체 원점과 가운데의 차이를 끌기 시작할 때 재 두고 그대로 유지한다
  //   (원점 = 바닥 발자국 가운데라 가운데와 몇 cm 다르다 — 그만큼 첫 순간에 튀지 않게). 0.3 초 넘게 쉬면 새 끌기로 본다
  struct DragOffset {
    int id = -1;
    double dx = 0.0, dy = 0.0;
    std::chrono::steady_clock::time_point last{};
  };
  auto drag = std::make_shared<DragOffset>();  // 시뮬레이션 스레드만 만진다
  shared_scene.edits.move = [&simulator, drag](int id, double x, double y) {
    simulator.runner().post([=](srf_simulator::World& current) {
      auto& objects = current.objects();
      const auto index = static_cast<std::size_t>(id - 1);
      if (id < 1 || index >= objects.size()) return;
      auto& object = objects[index];
      if (!object || object->held || object->is_static) return;
      const auto now = std::chrono::steady_clock::now();
      if (drag->id != id || now - drag->last > std::chrono::milliseconds(300)) *drag = {id, object->pose.x - x, object->pose.y - y, now};
      drag->last = now;
      object->move_to(srf_engine::msgs::Pose2D{x + drag->dx, y + drag->dy, object->pose.theta}, object->z);
    });
  };
  shared_scene.edits.lift = [move_object](int id, double z, bool) { move_object(id, std::nullopt, std::nullopt, z, std::nullopt); };
  shared_scene.edits.rotate = [move_object](int id, double yaw) { move_object(id, std::nullopt, std::nullopt, std::nullopt, yaw); };

  // 이동 매니퓰레이터의 카메라 셋: realsense-srf 의 시뮬 RealSense (큰 팔 D435 · 작은 팔 둘 D405). 로봇의 카메라 자리마다 하나, 화면 오른쪽 탭
  std::vector<std::unique_ptr<realsense_srf::simulator::SimulatedRealSenseHardware>> cameras;
  std::vector<std::unique_ptr<realsense_srf::simulator::RealSenseSimulatorUiPlugin>> camera_tabs;
  std::unique_ptr<scenario::TeleopPlugin> teleop_tab;  // 오른쪽 탭: 수동 주행 + 팔 셋
  if (auto* m = dynamic_cast<scenario::MobileManipulator*>(robot)) {
    teleop_tab = std::make_unique<scenario::TeleopPlugin>(*m);
    for (const auto cam : {scenario::Camera::Main, scenario::Camera::Left, scenario::Camera::Right}) {
      realsense_srf::simulator::SimulatedRealSenseOptions camera_options;
      camera_options.model = cam == scenario::Camera::Main ? realsense_srf::simulator::DepthModel::d435() : realsense_srf::simulator::DepthModel::d405();
      camera_options.serial = cam == scenario::Camera::Main ? "main" : cam == scenario::Camera::Left ? "left" : "right";
      camera_options.urdf_path = std::string(SRF_SCENARIO_URDF_DIR) + "/mobile_manipulator.urdf";
      camera_options.color_link = camera_options.depth_link = scenario::MobileManipulator::arm_prefix(cam) + "camera_optical_frame";
      camera_options.seed = 42 + static_cast<std::uint32_t>(cam);
      camera_options.lighting = office_light;
      auto camera = std::make_unique<realsense_srf::simulator::SimulatedRealSenseHardware>(camera_options);
      camera->attach(m->camera_mount(cam), nullptr, &world);
      camera->start();
      camera_tabs.push_back(std::make_unique<realsense_srf::simulator::RealSenseSimulatorUiPlugin>(camera.get()));
      cameras.push_back(std::move(camera));
    }
  }
  // 창: 키보드 텔레옵 (WASD 주행 · Q/Z 속도) 은 cmd_vel 로 낸다 → WindowNode 가 로봇에 준다
  srf_simulator::SceneWindow window(shared_scene, simulator.snapshots(), node, "cmd_vel");
  window.setWindowTitle(QString::fromStdString("srf simulator — " + scene->name));
  window.resize(1500, 900);
  window.set_simulation(&simulator.host());
  // 위쪽 메뉴 (창 툴바) 의 리셋: 움직이는 물건과 로봇을 시작 자리로 되돌린다
  if (auto* toolbar = window.findChild<QToolBar*>()) {
    toolbar->addSeparator();
    QObject::connect(toolbar->addAction(QStringLiteral("⟲ 위치 리셋")), &QAction::triggered, &window, [&simulator, &home] {
      simulator.runner().post([&home](srf_simulator::World&) {
        for (const auto& h : home) h.object->move_to(h.pose, h.z);
      });
    });
  }
  if (teleop_tab) window.add_plugin(*teleop_tab);
  for (auto& tab : camera_tabs) window.add_plugin(*tab);
  if (!headless) window.show();
  simulator.start();

  int result = 0;
  QTimer poll;
  poll.setInterval(100);
  QObject::connect(&poll, &QTimer::timeout, [&] {
    if (!finished) return;
    poll.stop();
    simulator.stop();  // 월드는 시뮬레이션 스레드만 만진다 — 멈춘 뒤에 읽는다
    if (auto* m = dynamic_cast<scenario::MobileManipulator*>(robot); m != nullptr && tf_listener) {
      const srf_engine::msgs::Transform base{{robot->pose.x, robot->pose.y, m->base_height()}, srf_engine::math::from_yaw(robot->pose.theta)};
      for (const auto cam : {scenario::Camera::Main, scenario::Camera::Left, scenario::Camera::Right}) {
        const std::string frame = scenario::MobileManipulator::arm_prefix(cam) + "camera_optical_frame";
        try {
          const auto tf = tf_buffer.lookup_transform("base_link", frame, std::nullopt, 1.0).transform;
          const auto world_tf = srf_engine::math::compose(base, tf);
          const auto truth = m->camera_optical_pose(cam);
          const double d = std::hypot(world_tf.translation.x - truth.translation.x, world_tf.translation.y - truth.translation.y,
                                      world_tf.translation.z - truth.translation.z);
          std::printf("[tf] base_link -> %-28s 진실과 위치 차 %.4f m\n", frame.c_str(), d);
        } catch (const std::exception& error) {
          std::printf("[tf] base_link -> %s 조회 실패: %s\n", frame.c_str(), error.what());
        }
      }
    }
    const std::string why = scene->verdict(*robot);
    std::printf("[scenario] %s %s%s\n", scene->name.c_str(), why.empty() ? "ok" : "FAIL — ", why.c_str());
    result = why.empty() ? 0 : 1;
    if (!hold || headless) {
      application.quit();
      return;
    }
    // --hold: 판정 뒤에도 계속 돌린다 (WASD 주행 · 물체 끌기는 시뮬레이션이 돌아야 반영된다)
    simulator.runner().set_speed(1.0);
    simulator.start();
    std::printf("[scenario] --hold: 시뮬레이션 계속 (WASD 주행 · Ctrl+끌기 편집)\n");
  });
  poll.start();
  // --screenshot 파일.png [--shot-after 초]: 창이 뜬 뒤 그 장면 (HUD 포함) 을 저장하고 끝낸다 — 화면을 사람 대신 눈으로 확인할 때
  const std::string shot = args.get("--screenshot", std::string());
  if (!shot.empty() && !headless) {
    QTimer::singleShot(static_cast<int>(args.get("--shot-after", 3.0) * 1000.0), [&] {
      const bool saved = window.grab().save(QString::fromStdString(shot));
      std::printf("[scenario] screenshot %s %s\n", shot.c_str(), saved ? "saved" : "FAILED");
      application.quit();
    });
  }
  application.exec();
  for (auto& camera : cameras) {  // 시뮬레이션을 멈추기 전에 카메라를 떼어 낸다 (콜백이 사라진 카메라를 부르지 않게)
    camera->stop();
    camera->detach();
  }
  simulator.stop();
  return result;
}
