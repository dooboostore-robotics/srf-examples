#pragma once
// "내가 아는 나" 의 표: 묶음 (눈 · 몸 · 높이 · 한계 · 세상) 마다 잰 값과, 다시 알아보는 단추 — 묶음을 모두, 또는 끝낸 동작 하나만
#include <QGridLayout>
#include <QLabel>
#include <QStyle>
#include <QPushButton>
#include <QVBoxLayout>
#include <QWidget>

#include <functional>
#include <map>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

#include "srf_twin/calibration/meter.hpp"
#include "srf_twin/real/guide.hpp"
#include "srf_twin/real/mover.hpp"

class FactsView final : public QWidget {
 public:
  using Part = srf_twin::GuideStep::Part;
  FactsView(QWidget* parent, std::function<void(Part)> again, std::function<void(std::size_t)> again_one) : QWidget(parent), again_(std::move(again)), again_one_(std::move(again_one)) {
    setStyleSheet(R"(
      QLabel { color: #aab8cc; }
      QLabel#title { font-size: 15px; font-weight: bold; color: #dfe8f5; }
      QLabel#value { font-size: 15px; font-weight: bold; color: #ffc65c; }
      QLabel#unknown, QLabel#sigma { color: #6b7a90; }
      QLabel#note { color: #ffc65c; }
      QPushButton { padding: 3px 8px; font-size: 12px; border-radius: 6px; })");
    auto* column = new QVBoxLayout(this);
    column->setContentsMargins(0, 0, 0, 0), column->setSpacing(10);
    constexpr double kDegrees = 180.0 / std::numbers::pi;
    group(Part::Camera, "눈", {{"fov_h", "가로로 보는 넓이", "°", kDegrees, 1}, {"fov_v", "세로로 보는 넓이", "°", kDegrees, 1}, {"depth_fov", "뎁스로 보는 넓이 (가로)", "°", kDegrees, 1}, {"pitch", "아래로 숙인 각", "°", kDegrees, 1}, {"height", "땅에서 눈까지", "mm", 1e3, 0}, {"camera_x", "라이다에서 눈까지 (앞으로)", "mm", 1e3, 0}});
    group(Part::Drive, "몸", {{"wheel_left", "왼 바퀴 반지름", "mm", 1e3, 1}, {"wheel_right", "오른 바퀴 반지름", "mm", 1e3, 1}, {"separation", "두 바퀴 사이", "mm", 1e3, 0}, {"axle_x", "라이다에서 바퀴 축 (앞으로)", "mm", 1e3, 0}});
    group(Part::Tilt, "높이", {{"lidar_z", "땅에서 라이다까지", "mm", 1e3, 0}, {"lidar_pitch", "라이다가 앞으로 숙은 각", "°", kDegrees, 1}, {"lidar_roll", "라이다가 옆으로 기운 각", "°", kDegrees, 1}, {"base_length", "딛고 선 크기 (앞뒤)", "mm", 1e3, 0}, {"base_width", "딛고 선 크기 (좌우)", "mm", 1e3, 0}});
    group(Part::Limit, "한계", {{"speed_max", "바퀴가 낸 가장 빠른 속도", "m/s", 1.0, 2}, {"turn_max", "가장 빨리 도는 속도", "°/s", kDegrees, 0}, {"delay", "시키고 움직이기까지", "ms", 1e3, 0}});
    group(Part::World, "세상", {{"area", "본 넓이", "m²", 1.0, 1}});
  }

  void set(const srf_twin::Meter::State& now, const srf_twin::Guide* guide, double area) {
    auto values = now.values;
    if (area > 0.0) values["area"] = {area, 0.0};
    for (auto& row : rows_) {
      const auto found = values.find(row.fact.name);
      const bool known = found != values.end();
      if (row.value->objectName() != (known ? "value" : "unknown")) row.value->setObjectName(known ? "value" : "unknown"), row.value->style()->unpolish(row.value), row.value->style()->polish(row.value);
      const QString over = known && row.fact.name == "turn_max" && found->second.value > 0.95 * srf_twin::kFastTurn ? QStringLiteral(" 넘게") : QString();
      row.value->setText(known ? QStringLiteral("%1 %2").arg(found->second.value * row.fact.scale, 0, 'f', row.fact.digits).arg(QString::fromUtf8(row.fact.unit)) + over : QStringLiteral("?"));
      row.sigma->setText(known && found->second.sigma > 0.0 ? QStringLiteral("±%1").arg(found->second.sigma * row.fact.scale, 0, 'f', row.fact.digits) : QString());
    }
    QStringList moved;  // 줄자대로 안 놓였던 상자
    for (const auto& [said, found] : now.moved) moved << QStringLiteral("%1 m에 놓은 상자는 %2 m에 있었던 것 같아요. %2 m로 계산했어요").arg(said, 0, 'f', 1).arg(found, 0, 'f', 2);
    note_->setText(moved.join('\n')), note_->setVisible(!moved.isEmpty());
    if (guide == nullptr) return;
    if (steps_.size() != guide->steps().size()) make_steps(*guide);
    for (std::size_t i = 0; i < steps_.size(); ++i)
      if (steps_[i] != nullptr) steps_[i]->setVisible(guide->steps()[i].done || guide->steps()[i].skipped);
  }

 private:
  struct Fact { std::string name; const char *title, *unit; double scale; int digits; };
  struct Row { Fact fact; QLabel *value, *sigma; };

  void group(Part part, const char* title, const std::vector<Fact>& facts) {
    auto* box = new QVBoxLayout;
    box->setSpacing(3), static_cast<QVBoxLayout*>(layout())->addLayout(box);
    auto* head = new QHBoxLayout;
    auto* name = new QLabel(QString::fromUtf8(title), this);
    name->setObjectName("title");
    auto* all = new QPushButton(QStringLiteral("모두 다시"), this);
    all->setFocusPolicy(Qt::NoFocus), connect(all, &QPushButton::clicked, this, [this, part] { again_(part); });
    head->addWidget(name), head->addStretch(1), head->addWidget(all), box->addLayout(head);
    auto* grid = new QGridLayout;
    grid->setColumnStretch(0, 1), grid->setHorizontalSpacing(6), grid->setVerticalSpacing(2), box->addLayout(grid);
    for (const auto& fact : facts) {
      const int row = grid->rowCount();
      Row made{fact, new QLabel(this), new QLabel(this)};
      made.sigma->setObjectName("sigma"), made.sigma->setMinimumWidth(34);
      grid->addWidget(new QLabel(QString::fromUtf8(fact.title), this), row, 0), grid->addWidget(made.value, row, 1, Qt::AlignRight), grid->addWidget(made.sigma, row, 2);
      rows_.push_back(std::move(made));
    }
    if (part == Part::Camera) note_ = new QLabel(this), note_->setObjectName("note"), note_->setWordWrap(true), box->addWidget(note_);
    auto* ones = new QGridLayout;
    ones->setSpacing(4), box->addLayout(ones), ones_[part] = ones;
  }

  void make_steps(const srf_twin::Guide& guide) {  // 묶음에 동작이 하나뿐이면 "모두 다시" 와 같다
    using Kind = srf_twin::GuideStep::Kind;
    for (auto* old : steps_) delete old;
    steps_.assign(guide.steps().size(), nullptr);
    std::map<Part, int> count;
    for (std::size_t i = 0; i < steps_.size(); ++i) {
      const auto& step = guide.steps()[i];
      if (step.part == Part::Limit || step.part == Part::World || step.kind == Kind::BoxMake || step.kind == Kind::Still) continue;
      auto* one = steps_[i] = new QPushButton(QStringLiteral("%1 다시").arg(QString::fromStdString(srf_twin::title(step))), this);
      one->setFocusPolicy(Qt::NoFocus), connect(one, &QPushButton::clicked, this, [this, i] { again_one_(i); });
      const int at = count[step.part]++;
      ones_[step.part]->addWidget(one, at / 2, at % 2);
    }
  }

  std::function<void(Part)> again_;
  std::function<void(std::size_t)> again_one_;
  std::vector<Row> rows_;
  std::map<Part, QGridLayout*> ones_;
  std::vector<QPushButton*> steps_;  // 동작의 번호 → 단추 (없으면 nullptr)
  QLabel* note_ = nullptr;
};
