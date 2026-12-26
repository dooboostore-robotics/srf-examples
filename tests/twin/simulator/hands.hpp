#pragma once
// 사람의 손: 시뮬 창에서 상자와 로봇을 잡아 옮기고 돌리고 기울인다. twin-meter 가 부탁하는 일 ("상자를 1 m 에", "앞으로 15° 기울여") 을 시뮬에서도 할 수 있게 한다
//   마우스: 누르면 고르고, 끌면 옮긴다. 로봇의 고리를 끌면 기울고, 놓으면 내려온다.   "손으로 하기" 탭: 줄자 · 15° 기울이기 · 잰 세상 열기
//   줄자 (M): 바닥에 끌어 긋는다. 렌즈 가까이에서 시작하면 렌즈 바로 아래에 붙고, 상자는 줄자 끝에 붙는다. 창에만 보인다 (로봇의 카메라 · 라이다에는 없다)
#include <QCoreApplication>
#include <QComboBox>
#include <QEvent>
#include <QGridLayout>
#include <QLabel>
#include <QMainWindow>
#include <QMouseEvent>
#include <QPointer>
#include <QPushButton>
#include <QShortcut>
#include <QVBoxLayout>
#include <QWidget>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <mutex>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "simulator/world/twin_world.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_simulator/scene/scene_pick.hpp"
#include "srf_simulator/scene/shared_scene.hpp"
#include "srf_simulator/scene/sim_ui_plugin.hpp"

namespace twin_test {

class Hands final : public QObject, public srf_simulator::SimUiPlugin {
 public:
  // lens = 카메라 렌즈의 link. worlds = 열 수 있는 잰 세상 (이름), open = 고른 것을 연다 (빈 이름 = 처음 방)
  Hands(srf_simulator::SimulationRunner& runner, srf_simulator::SharedScene& scene, TwinWorld& world, srf_simulator::robots::WheeledRobot& robot, std::string lens, std::vector<std::string> worlds, std::string now, std::function<void(const std::string&)> open)
      : SimUiPlugin(srf_simulator::SimPluginInfo{"twin.hands", "Hands", "1.0", {}}), runner_(runner), scene_(scene), robot_(robot), lens_(std::move(lens)), worlds_(std::move(worlds)), now_(std::move(now)), open_(std::move(open)), start_(robot.pose) {
    const auto& objects = world.objects();
    for (std::size_t i = 0; i < objects.size(); ++i) {
      if (objects[i].get() == &robot_) robot_id_ = static_cast<int>(i) + 1;
      else if (objects[i]->name == "a4_box") box_id_ = static_cast<int>(i) + 1;
      if (const auto& at = objects[i]->pose; objects[i]->is_static) inside_ = {std::min(inside_[0], at.x + kWall), std::max(inside_[1], at.x - kWall), std::min(inside_[2], at.y + kWall), std::max(inside_[3], at.y - kWall)};
    }
  }

  // 시뮬레이션 스레드, 걸음마다: 단추로 시킨 기울이기 · 지금 자리
  void step(TwinWorld& world) {
    if (lean_) {
      const double t = world.time() - lean_->began, up = std::clamp(std::min(t / kRise, (2.0 * kRise + kStay - t) / kRise), 0.0, 1.0), angle = kLean * up;
      if (t >= 2.0 * kRise + kStay) robot_.hold(std::nullopt), lean_.reset();
      else robot_.hold(srf_simulator::ObjectPose{lean_->at.x, lean_->at.y, 0.0, lean_->roll * angle, lean_->pitch * angle, lean_->at.theta});
    }
    const auto [eye, eye_height] = world.lens(lens_);
    std::lock_guard<std::mutex> lock(mutex_);
    places_.clear();
    const auto& objects = world.objects();
    for (std::size_t i = 0; i < objects.size(); ++i)
      if (const auto& one = *objects[i]; !one.is_static) places_[static_cast<int>(i) + 1] = {one.pose, one.z, &one == &robot_ ? robot_.base_tilt() : std::array<double, 2>{}};
    eye_ = eye, eye_height_ = eye_height;
  }

  // 줄자 (시뮬레이션 스레드, 그릴 때). scene 의 잠금은 부르는 쪽이 안 잡고 있다
  void draw(std::vector<srf_simulator::render::Instance>& out) {
    namespace render = srf_simulator::render;
    std::vector<srf_simulator::SharedScene::Label> labels;
    std::lock_guard<std::mutex> lock(mutex_);
    if (tape_ && tape_->length > 0.0) {
      const double c = std::cos(tape_->yaw), s = std::sin(tape_->yaw);
      const auto strip = [&](double ahead, double along, double across, double z, float red, float green, float blue) {
        render::Instance one;
        one.mesh = render::make_box(along, across, 0.002), one.material = render::solid({red, green, blue});
        one.pose = render::Pose::translation(tape_->x + c * ahead, tape_->y + s * ahead, z) * render::Pose::yaw(tape_->yaw);
        out.push_back(std::move(one));
      };
      const auto label = [&](double ahead, const char* format, double value) {
        char text[32];
        std::snprintf(text, sizeof(text), format, value);
        labels.push_back({{tape_->x + c * ahead + s * 0.06, tape_->y + s * ahead - c * 0.06, 0.02}, text});
      };
      strip(0.5 * tape_->length, tape_->length, 0.03, kAbove, 1.0F, 0.8F, 0.1F);
      for (int i = 1; 0.1 * i < tape_->length - 0.005; ++i) {  // 10 cm 마다 눈금, 50 cm 마다 숫자
        strip(0.1 * i, 0.004, i % 5 == 0 ? 0.08 : 0.03, kAbove + 0.002, 0.1F, 0.1F, 0.1F);
        if (i % 5 == 0 && tape_->length - 0.1 * i > 0.15) label(0.1 * i, "%.1f", 0.1 * i);
      }
      strip(tape_->length, 0.006, 0.25, kAbove + 0.002, 0.9F, 0.15F, 0.1F);  // 끝: 여기에 놓는다
      label(tape_->length, "%.2f m", tape_->length);
    }
    std::lock_guard<std::mutex> scene_lock(scene_.mutex);
    scene_.labels = std::move(labels);
  }

  void initialize(srf_simulator::SimWindowHost& host) override {
    using srf_simulator::SceneEdits;
    using srf_simulator::render::Vec3;
    host.scene_view().installEventFilter(this);  // 누른 때의 자리와 놓은 때
    host.scene_view().setMouseTracking(true);
    auto& edits = scene_.edits;
    edits.select = [this](int id, const Vec3&) { selected_ = place(id) ? id : 0; };
    edits.grabs = [this](int id) { return place(id).has_value(); };
    edits.liftable = [this](int id) { return place(id).has_value(); };
    edits.place = [this](int id) {
      const auto at = place(id).value_or(Place{});
      return Vec3{at.pose.x, at.pose.y, at.z};
    };
    edits.handles = [this]() -> std::optional<SceneEdits::Handles> {
      const auto at = place(selected_);
      if (!at || selected_ != robot_id_) return std::nullopt;  // 상자는 그냥 끈다: 손잡이가 앞면을 가리면 그것이 잡힌다
      SceneEdits::Handles out{selected_, {at->pose.x, at->pose.y, at->z + kHandles}, {}, {}};
      out.axes[2] = Vec3{0.0, 0.0, 1.0};
      out.axes[0] = Vec3{std::cos(at->pose.theta), std::sin(at->pose.theta), 0.0}, out.axes[1] = Vec3{-std::sin(at->pose.theta), std::cos(at->pose.theta), 0.0};
      return out;
    };
    edits.move = [this](int id, double x, double y) {
      const auto from = grabbed(id);
      if (!from) return;
      if (inside_[1] > inside_[0] && inside_[3] > inside_[2]) x = std::clamp(x, inside_[0], inside_[1]), y = std::clamp(y, inside_[2], inside_[3]);
      srf_engine::msgs::Pose2D at{x, y, from->pose.theta};
      if (std::lock_guard<std::mutex> lock(mutex_); id == box_id_ && tape_) {  // 앞면을 줄자 끝에 맞춘다
        const srf_engine::msgs::Pose2D end{tape_->x + std::cos(tape_->yaw) * tape_->length, tape_->y + std::sin(tape_->yaw) * tape_->length, tape_->yaw};
        if (std::hypot(x - end.x, y - end.y) < 0.05) at = end;
      }
      put(id, at, 0.0);
    };
    edits.rotate = [this](int id, double yaw) {
      if (const auto from = grabbed(id)) put(id, {from->pose.x, from->pose.y, yaw}, 0.0);
    };
    edits.lift = [this](int id, double z, bool hold) {
      const auto from = grabbed(id);
      if (!from || !hold) return;
      const double up = std::clamp(id == selected_ && id == robot_id_ ? z - kHandles : z, 0.0, 1.0);
      if (id == robot_id_) runner_.post([this, pose = from->pose, up](srf_simulator::World&) { lean_.reset(), robot_.hold(srf_simulator::ObjectPose{pose.x, pose.y, up, 0.0, 0.0, pose.theta}); });
      else put(id, from->pose, up);
    };
    edits.turn = [this](int id, int axis, double by) {
      const auto from = grabbed(id);
      if (!from) return;
      if (axis == 2) return put(id, {from->pose.x, from->pose.y, std::remainder(from->pose.theta + by, 2.0 * std::numbers::pi)}, 0.0);
      const double lean = std::clamp(by, -0.6, 0.6);  // 더 기울이면 넘어진다
      runner_.post([this, pose = from->pose, roll = axis == 0 ? lean : 0.0, pitch = axis == 1 ? lean : 0.0](srf_simulator::World&) { lean_.reset(), robot_.hold(srf_simulator::ObjectPose{pose.x, pose.y, 0.0, roll, pitch, pose.theta}); });
    };

    auto* tab = new QWidget;
    auto* column = new QVBoxLayout(tab);
    const auto title = [&](const QString& text) { column->addWidget(new QLabel(QStringLiteral("<b>%1</b>").arg(text))); };
    const auto button = [&](QGridLayout* grid, int row, int col, const QString& text, std::function<void()> does) {
      auto* one = new QPushButton(text);
      one->setFocusPolicy(Qt::NoFocus);  // W A S D 는 창에 남는다
      QObject::connect(one, &QPushButton::clicked, tab, std::move(does));
      grid->addWidget(one, row, col);
    };
    title(QStringLiteral("줄자"));
    tape_button_ = new QPushButton(QStringLiteral("줄자로 재기 (M)"));
    tape_button_->setCheckable(true), tape_button_->setFocusPolicy(Qt::NoFocus);
    QObject::connect(tape_button_, &QPushButton::toggled, &host.scene_view(), [view = &host.scene_view()](bool on) { on ? view->setCursor(Qt::CrossCursor) : view->unsetCursor(); });
    QObject::connect(new QShortcut(QKeySequence(Qt::Key_M), &host.window()), &QShortcut::activated, tape_button_, [this] { tape_button_->toggle(); });
    column->addWidget(tape_button_);
    auto* how = new QLabel(QStringLiteral("<small>켜고, 카메라 렌즈에서부터 바닥에 끌어 긋는다. 다 그으면 상자를 끌어 줄자 끝에 놓는다.</small>"));
    how->setWordWrap(true), column->addWidget(how);
    auto* tools = new QGridLayout;
    column->addLayout(tools);
    button(tools, 0, 0, QStringLiteral("줄자 걷기"), [this] {
      std::lock_guard<std::mutex> lock(mutex_);
      tape_.reset();
    });
    if (box_id_ > 0) button(tools, 0, 1, QStringLiteral("상자 치우기 · 가져오기"), [this] {
      const auto at = place(box_id_);
      if (!at) return;
      const bool away = at->pose.x < kOutside + 0.5;
      if (!away) box_home_ = at->pose;
      put(box_id_, away ? box_home_ : srf_engine::msgs::Pose2D{kOutside, 0.0, 0.0}, 0.0);
    });
    title(QStringLiteral("로봇을 들어 15° 기울이기"));
    auto* grid = new QGridLayout;
    column->addLayout(grid);
    button(grid, 0, 1, QStringLiteral("앞으로"), [this] { lean(0.0, 1.0); });
    button(grid, 1, 0, QStringLiteral("왼쪽으로"), [this] { lean(-1.0, 0.0); });
    button(grid, 1, 2, QStringLiteral("오른쪽으로"), [this] { lean(1.0, 0.0); });
    button(grid, 2, 1, QStringLiteral("뒤로"), [this] { lean(0.0, -1.0); });
    button(grid, 1, 1, QStringLiteral("처음 자리로"), [this] { put(robot_id_, start_, 0.0); });
    if (!worlds_.empty()) {
      title(QStringLiteral("twin 이 잰 세상 열기"));
      auto* list = new QComboBox;
      list->setFocusPolicy(Qt::NoFocus);
      list->addItem(QStringLiteral("처음 방"));
      for (const auto& one : worlds_) list->addItem(QString::fromStdString(one));
      list->setCurrentText(now_.empty() ? QStringLiteral("처음 방") : QString::fromStdString(now_));
      column->addWidget(list);
      QObject::connect(list, &QComboBox::activated, tab, [this, list](int at) {
        if (const std::string next = at > 0 ? list->itemText(at).toStdString() : std::string(); next != now_) open_(next);
      });
    }
    auto* help = new QLabel(QStringLiteral("<small>마우스: 상자나 로봇을 끌면 옮긴다. Ctrl+Alt+끌기는 돌린다. 로봇을 누르면 손잡이가 나온다: 빨강 · 초록 고리는 기울이고 (놓으면 내려온다), 파란 화살표는 든다.</small>"));
    help->setWordWrap(true);
    column->addWidget(help), column->addStretch(1);
    host.add_tab(tab, QStringLiteral("손으로 하기"), true);
  }

  void lean(double roll, double pitch) {
    runner_.post([this, roll, pitch](srf_simulator::World& world) { if (!lean_) lean_ = Lean{robot_.pose, roll, pitch, world.time()}; });
  }
  void put(int id, const srf_engine::msgs::Pose2D& at, double z) {
    runner_.post([this, id, at, z](srf_simulator::World& world) {
      if (id < 1 || static_cast<std::size_t>(id) > world.objects().size()) return;
      if (id == robot_id_) lean_.reset(), robot_.hold(std::nullopt);
      world.objects()[static_cast<std::size_t>(id - 1)]->move_to(at, z);
    });
  }

 private:
  static constexpr double kLean = 17.0 * std::numbers::pi / 180.0, kRise = 2.0, kStay = 1.0;  // rad · s. 사람처럼 15° 를 조금 넘긴다
  static constexpr double kWall = 0.25;    // m, 벽의 가운데에서 이만큼 안쪽까지
  static constexpr double kHandles = 0.3;  // m, 로봇의 손잡이는 위에 떠 있다: 몸통은 바로 끌리게
  static constexpr double kAbove = 0.012, kOutside = -3.0;                                      // m. 물결치는 바닥 위로 · 방 밖 (x)
  struct Tape {
    double x = 0.0, y = 0.0, yaw = 0.0, length = 0.0;
  };
  struct Place {
    srf_engine::msgs::Pose2D pose;
    double z = 0.0;
    std::array<double, 2> tilt{};
  };
  struct Lean {
    srf_engine::msgs::Pose2D at;
    double roll = 0.0, pitch = 0.0, began = 0.0;
  };

  // 줄자를 켠 동안의 왼쪽 끌기. 먹었으면 true
  bool measure(QEvent* event) {
    const auto type = event->type();
    if (type != QEvent::MouseButtonPress && type != QEvent::MouseMove && type != QEvent::MouseButtonRelease) return false;
    const auto* mouse = static_cast<QMouseEvent*>(event);
    if (type == QEvent::MouseButtonPress ? mouse->button() != Qt::LeftButton : !measuring_) return false;
    if (type == QEvent::MouseButtonRelease) {  // 한 번 그으면 끈다: 이어서 상자를 끌 수 있게
      measuring_ = false, tape_button_->setChecked(false);
      return true;
    }
    const auto camera = scene_.camera();
    const QPointF cursor = mouse->position();
    const auto ground = srf_simulator::ground_point(camera, cursor.x(), cursor.y());
    if (!ground) return true;
    std::lock_guard<std::mutex> lock(mutex_);
    if (type == QEvent::MouseButtonPress) {
      measuring_ = true, from_lens_ = std::hypot(ground->first - eye_.x, ground->second - eye_.y) < 0.12;
      if (const auto lens = srf_simulator::project_point(camera, {eye_.x, eye_.y, eye_height_}); lens && std::hypot(lens->first - cursor.x(), lens->second - cursor.y()) < 30.0) from_lens_ = true;
      tape_ = from_lens_ ? Tape{eye_.x, eye_.y, eye_.theta, 0.0} : Tape{ground->first, ground->second, 0.0, 0.0};
      return true;
    }
    const double dx = ground->first - tape_->x, dy = ground->second - tape_->y;
    tape_->yaw = std::atan2(dy, dx), tape_->length = std::round(std::hypot(dx, dy) * 100.0) / 100.0;  // 1 cm 눈금
    if (from_lens_ && std::abs(std::remainder(tape_->yaw - eye_.theta, 2.0 * std::numbers::pi)) < 0.1) tape_->yaw = eye_.theta;  // 카메라 바로 앞으로
    return true;
  }

  bool eventFilter(QObject*, QEvent* event) override {
    if (tape_button_ && (tape_button_->isChecked() || measuring_) && measure(event)) return true;
    if (event->type() == QEvent::MouseButtonPress) {
      std::lock_guard<std::mutex> lock(mutex_);
      grabbed_ = places_;
    } else if (event->type() == QEvent::MouseButtonRelease) {
      runner_.post([this](srf_simulator::World&) { if (!lean_) robot_.hold(std::nullopt); });
    }
    return false;
  }
  [[nodiscard]] std::optional<Place> place(int id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto found = places_.find(id);
    return found == places_.end() ? std::nullopt : std::optional(found->second);
  }
  [[nodiscard]] std::optional<Place> grabbed(int id) const {
    const auto found = grabbed_.find(id);
    return found == grabbed_.end() ? std::nullopt : std::optional(found->second);
  }

  srf_simulator::SimulationRunner& runner_;
  srf_simulator::SharedScene& scene_;
  srf_simulator::robots::WheeledRobot& robot_;
  std::string lens_;
  std::vector<std::string> worlds_;
  std::string now_;
  std::function<void(const std::string&)> open_;
  srf_engine::msgs::Pose2D start_;
  std::array<double, 4> inside_{1e9, -1e9, 1e9, -1e9};  // 끌어서 갈 수 있는 곳 (x 작은 · 큰, y 작은 · 큰): 벽들의 안쪽. 벽이 따로 없는 세상 (잰 것) 은 안 막는다
  int robot_id_ = 0, box_id_ = 0, selected_ = 0;
  QPointer<QPushButton> tape_button_;  // 창이 만들어지고 사라지는 동안에는 없다
  bool measuring_ = false, from_lens_ = false;
  srf_engine::msgs::Pose2D box_home_{1.2, 0.0, 0.0};  // 치우기 전의 자리
  std::optional<Lean> lean_;        // 시뮬레이션 스레드만
  std::map<int, Place> grabbed_;    // 누른 때의 자리 (GUI 스레드만)
  mutable std::mutex mutex_;
  std::map<int, Place> places_;     // 움직이는 것의 지금 자리
  srf_engine::msgs::Pose2D eye_;    // 렌즈: 바닥에서의 자리와 보는 쪽
  double eye_height_ = 0.0;
  std::optional<Tape> tape_;        // 바닥에 그은 줄자
};

}  // namespace twin_test
