// twin-meter app: 돌고 있는 로봇의 App (실기 real/ · 시뮬 simulator/ · 아이폰, configs/twin-meter/*.yaml) 에 붙어 감각 (스캔 · 영상 · 뎁스 · 관절) 만 받고,
//   로봇을 스스로 움직여 보며 그 몸과 세상을 알아낸다. 사람은 상자를 놓고 시작을 누른다. 계산은 모두 libs/srf-twin 이고 여기는 그것을 띄우는 창이다 (./run-twin-meter.sh)
//   남기는 것 (--out 폴더 아래 켠 날짜_시각): world/world.yaml (simulator 의 --measured 가 여는 세상) · maps/<이름>/ (로봇이 쓰는 지도) · surface.ply (세상의 면) · guide.yaml (잰 값, 동작마다 한 때, 지연) · robot.urdf (알아낸 몸) · real.mcap (받은 그대로의 녹화, --record)
#include <QApplication>
#include <QComboBox>
#include <QDockWidget>
#include <QLabel>
#include <QCheckBox>
#include <QPainter>
#include <QProgressBar>
#include <QProcess>
#include <QProcessEnvironment>
#include <QPushButton>
#include <QScrollArea>
#include <QShortcut>
#include <QStatusBar>
#include <QTimer>
#include <QToolBar>
#include <QVBoxLayout>

#include <pthread.h>

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <exception>
#include <cmath>
#include <filesystem>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "body_view.hpp"
#include "srf/bag/recorder.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_engine/util/i18n.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/scene/scene_view.hpp"
#include "srf_twin/calibration/box.hpp"
#include "srf_twin/real/guide.hpp"
#include "srf_twin/real/real_robot.hpp"
#include "srf_twin/twin.hpp"
#include "srf_twin/world/live_world.hpp"
#include "srf_twin/world/map_world.hpp"

namespace {
namespace render = srf_simulator::render;
namespace msgs = srf_engine::msgs;
constexpr double kDegree = 3.14159265358979 / 180.0;

QString milliseconds(const std::optional<double>& value) { return value ? QString::number(*value * 1e3, 'f', *value < 0.01 ? 1 : 0) : QStringLiteral("–"); }

// 로봇이 보낸 마지막 것. 콜백 (엔진의 스레드) 이 적고 화면이 읽는다
struct Incoming {
  std::mutex mutex;
  std::shared_ptr<const msgs::Image> image, depth;
  std::shared_ptr<const msgs::LaserScan> scan;
  std::map<std::string, QString> values;  // 토픽 → 사람이 읽는 지금 값
  void say(const std::string& topic, QString text) {
    std::lock_guard<std::mutex> lock(mutex);
    values[topic] = std::move(text);
  }
};

std::uint16_t depth_at(const msgs::Image& m, std::uint32_t x, std::uint32_t y) {  // mm. 0 = 못 쟀다
  const std::size_t at = static_cast<std::size_t>(y) * m.step + static_cast<std::size_t>(x) * 2;
  return m.encoding == "16UC1" && x < m.width && at + 1 < m.data.size() ? static_cast<std::uint16_t>(m.data[at] | m.data[at + 1] << 8) : 0;
}

void listen(srf_engine::Node& node, const srf_twin::RealRobotOptions& options, Incoming& in) {
  const auto sensor = srf_engine::QOS_SENSOR_DATA;
  node.subscribe<msgs::Image>(options.image_topic, [&in, topic = options.image_topic](const msgs::Image& m) {
    in.say(topic, QStringLiteral("%1 × %2 %3").arg(m.width).arg(m.height).arg(QString::fromStdString(m.encoding)));
    std::lock_guard<std::mutex> lock(in.mutex);
    in.image = std::make_shared<const msgs::Image>(m);
  }, sensor);
  node.subscribe<msgs::Image>(options.depth_topic, [&in, topic = options.depth_topic](const msgs::Image& m) {
    const std::uint16_t middle = depth_at(m, m.width / 2, m.height / 2);
    in.say(topic, QStringLiteral("%1 × %2 · 가운데 %3").arg(m.width).arg(m.height).arg(middle == 0 ? QStringLiteral("못 잼") : QStringLiteral("%1 m").arg(middle / 1000.0, 0, 'f', 2)));
    std::lock_guard<std::mutex> lock(in.mutex);
    in.depth = std::make_shared<const msgs::Image>(m);
  }, sensor);
  node.subscribe<msgs::LaserScan>(options.scan_topic, [&in, topic = options.scan_topic](const msgs::LaserScan& m) {
    int seen = 0;
    double nearest = std::numeric_limits<double>::infinity();
    for (const float range : m.ranges)
      if (std::isfinite(range) && range >= m.range_min && range <= m.range_max) ++seen, nearest = std::min<double>(nearest, range);
    {
      std::lock_guard<std::mutex> lock(in.mutex);
      in.scan = std::make_shared<const msgs::LaserScan>(m);
    }
    in.say(topic, seen == 0 ? QStringLiteral("점 0") : QStringLiteral("점 %1 · 가장 가까운 것 %2 m").arg(seen).arg(nearest, 0, 'f', 2));
  }, sensor);
  for (const char* topic : {"imu", "imu/data"})
    node.subscribe<msgs::Imu>(topic, [&in, topic](const msgs::Imu& m) { in.say(topic, QStringLiteral("도는 빠르기 %1 °/s").arg(m.angular_velocity.z / kDegree, 0, 'f', 1)); }, sensor);
  node.subscribe<msgs::JointState>("joint_states", [&in](const msgs::JointState& m) {
    QStringList lines;
    for (std::size_t i = 0; i < std::min(m.name.size(), m.position.size()); ++i) lines << QStringLiteral("%1 %2 rad").arg(QString::fromStdString(m.name[i]).toHtmlEscaped()).arg(m.position[i], 0, 'f', 2);
    in.say("joint_states", lines.join("<br>"));
  });
}

QImage shown_picture(const msgs::Image& m) {
  if (m.encoding == "16UC1") {  // 가까우면 파랑, 멀면 빨강 (0.2 → 3 m, 시뮬의 카메라 창과 같은 색). 못 잰 곳은 검정
    QImage out(static_cast<int>(m.width), static_cast<int>(m.height), QImage::Format_RGB32);
    for (std::uint32_t y = 0; y < m.height; ++y) {
      auto* line = reinterpret_cast<QRgb*>(out.scanLine(static_cast<int>(y)));
      for (std::uint32_t x = 0; x < m.width; ++x) {
        const auto depth = depth_at(m, x, y);
        const double t = std::clamp((depth / 1000.0 - 0.2) / 2.8, 0.0, 1.0);
        const auto part = [t](double at) { return static_cast<int>(std::clamp(1.5 - std::abs(4.0 * t - at), 0.0, 1.0) * 255.0); };
        line[x] = depth == 0 ? qRgb(0, 0, 0) : qRgb(part(3.0), part(2.0), part(1.0));
      }
    }
    return out;
  }
  return srf_twin::picture_of(m);
}

QString incoming_html(const srf_twin::RealState& real, const std::map<std::string, QString>& values) {
  const bool simulated = real.clock && real.clock->simulated;  // 시뮬 시간으로 도는 로봇은 늦음을 잴 수 없다: 칸을 비워 두지 않는다
  QString out = QStringLiteral("<table cellspacing=0 cellpadding=3><tr><td></td><td><b>Hz</b></td><td><b>지금 값</b></td>%1</tr>").arg(simulated ? QString() : QStringLiteral("<td><b>늦음 ms</b></td>"));
  for (const auto& [topic, d] : real.delays) {
    const auto value = values.find(topic);
    out += QStringLiteral("<tr><td>%1</td><td>%2</td><td>%3</td>").arg(QString::fromStdString(topic).toHtmlEscaped()).arg(d.rate, 0, 'f', 0).arg(value != values.end() ? value->second : QString());
    if (!simulated) out += QStringLiteral("<td>%1 / %2</td>").arg(milliseconds(d.total ? d.total : d.network), milliseconds(d.total ? d.total_worst : d.network_worst));
    out += QStringLiteral("</tr>");
  }
  out += QStringLiteral("</table>");
  if (simulated) out += QStringLiteral("<small>이 로봇은 시뮬 시간으로 돌아서 늦음을 잴 수 없습니다</small>");
  else if (real.clock) out += QStringLiteral("<small>늦음 = 센서부터 여기까지, 가운데 / 나쁠 때. 시계 차이 %1 ms (±%2)는 뺐습니다</small>").arg(real.clock->offset * 1e3, 0, 'f', 1).arg(real.clock->uncertainty * 1e3, 0, 'f', 1);
  return out;
}

// 둘레를 더듬은 것: 위에서 본 라이다의 점 (앞이 위). 안쪽 원 = 이보다 가까우면 멈춘다
QPixmap touch_picture(const msgs::LaserScan& scan, const QSize& size) {
  QPixmap out(size * 2);
  out.setDevicePixelRatio(2.0), out.fill(QColor("#0b1017"));
  QPainter painter(&out);
  painter.setRenderHint(QPainter::Antialiasing);
  const QPointF middle(size.width() / 2.0, size.height() * 0.55);
  constexpr double kScale = 45.0;  // px / m
  painter.setPen(QPen(QColor("#1d2633"), 1));
  for (int ring = 1; ring <= 4; ++ring) painter.drawEllipse(middle, ring * kScale, ring * kScale);
  painter.setPen(QPen(QColor("#7a4a45"), 1, Qt::DashLine)), painter.drawEllipse(middle, srf_twin::kKeepOut * kScale, srf_twin::kKeepOut * kScale);
  painter.setPen(Qt::NoPen), painter.setBrush(QColor("#ff6b5e"));
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double range = scan.ranges[i], a = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    if (std::isfinite(range) && range >= scan.range_min && range <= scan.range_max) painter.drawEllipse(middle + QPointF(-range * std::sin(a), -range * std::cos(a)) * kScale, 1.8, 1.8);
  }
  painter.setBrush(QColor("#ffc65c")), painter.drawPolygon(QPolygonF({middle + QPointF(0, -9), middle + QPointF(-6, 6), middle + QPointF(6, 6)}));
  return out;
}

// 알아 가는 차례의 네 가지. 지금 하는 것은 밝게, 다 안 것은 ✓
QString stages_html(const srf_twin::Guide& guide) {
  using Part = srf_twin::GuideStep::Part;
  struct Stage { Part part; const char* name; };
  static constexpr Stage kStages[] = {{Part::Camera, "눈"}, {Part::Drive, "몸"}, {Part::Tilt, "높이"}, {Part::Limit, "한계"}, {Part::World, "세상"}};
  QStringList out;
  for (const auto& stage : kStages) {
    bool any = false, all = true, skipped = false;
    for (const auto& step : guide.steps())
      if (step.part == stage.part) any = true, all = all && (step.done || step.skipped), skipped = skipped || step.skipped;
    if (!any) continue;
    const bool now = !guide.finished() && guide.steps()[guide.current()].part == stage.part;
    out << QStringLiteral("<span style='color:%1'>%2%3</span>").arg(now ? "#ffc65c" : all && !skipped ? "#5fd08a" : "#5a6a80", now ? "● " : all ? (skipped ? "– " : "✓ ") : "○ ", stage.name);
  }
  return out.join(QStringLiteral("<span style='color:#33404f'> ──── </span>"));
}

// 지금 무엇이 궁금한가
QString wonder(const srf_twin::GuideStep& step) {
  using Kind = srf_twin::GuideStep::Kind;
  switch (step.kind) {
    case Kind::BoxMake: return QStringLiteral("아직 아무것도 몰라요. 내 눈이 얼마나 넓게 보는지부터 알고 싶어요");
    case Kind::BoxPlace:
      if (step.target == srf_twin::kBoxSpots[0]) return QStringLiteral("크기를 아는 것을 보면 내 눈을 알 수 있어요");
      if (step.target == srf_twin::kBoxSpots[1]) return QStringLiteral("멀어지면 얼마나 작아지는지 볼래요");
      return QStringLiteral("한 번만 더 보면 확실해요. 이번 상자는 그 자리에 계속 두세요");
    case Kind::Still: return QStringLiteral("이제 내 몸을 알아볼래요. 먼저 가만히 있어 볼게요");
    case Kind::Forward: return QStringLiteral("바퀴를 굴리면 얼마나 갈까요?");
    case Kind::Back: return QStringLiteral("뒤로도 똑같이 갈까요?");
    case Kind::TurnLeft: return QStringLiteral("돌아 보면 두 바퀴가 얼마나 떨어져 있는지 알 수 있어요");
    case Kind::TurnRight: return QStringLiteral("반대로도 돌아 볼게요");
    case Kind::TiltForward: return QStringLiteral("내 더듬이가 얼마나 높이 있는지는 혼자 알 수 없어요. 나를 앞으로 기울여 주세요");
    case Kind::TiltLeft: case Kind::TiltBack: return step.kind == Kind::TiltLeft ? QStringLiteral("앞쪽은 알았어요. 이번에는 왼쪽으로 기울여 주세요") : QStringLiteral("왼쪽도 알았어요. 이번에는 뒤로 기울여 주세요");
    case Kind::TiltRight: return QStringLiteral("뒤쪽도 알았어요. 마지막으로 오른쪽으로 기울여 주세요");
    case Kind::Fast: return QStringLiteral("나는 얼마나 빨리 움직일 수 있을까요?");
    case Kind::BoxAway: return QStringLiteral("내 몸을 알았어요. 이제 세상을 보러 갈래요");
    case Kind::LookAround: return QStringLiteral("세상은 어떻게 생겼을까요?");
  }
  return {};
}

// 기울일 쪽이 막혔다: 옮기는 것이 먼저다. 기울이라는 말은 옮긴 다음에 한다
QString move_first(const srf_twin::GuideStep& step) {
  static constexpr const char *kNext[] = {"앞으로", "왼쪽으로", "뒤로", "오른쪽으로"}, *kSide[] = {"앞에", "왼쪽에", "뒤에", "오른쪽에"};
  const int way = static_cast<int>(step.kind) - static_cast<int>(srf_twin::GuideStep::Kind::TiltForward);
  return QStringLiteral("다음은 %1 기울이기인데, 로봇의 %2 벽이나 물건이 가까이 있어 바닥이 안 보여요. 사방이 1 m 넘게 빈 평평한 곳에 먼저 놓아 주세요. 여기서는 기울여도 넘어가지 않아요. 옮기면 이 글이 \"%1 기울여 주세요\" 로 바뀝니다").arg(QString::fromUtf8(kNext[way]), QString::fromUtf8(kSide[way]));
}

// 상자 안내의 그림. 만들 때는 붙일 종이, 놓을 때는 위에서 본 카메라와 상자 (앞이 위): 줄자로 잴 곳
QPixmap box_picture(const srf_twin::GuideStep& step, bool tight) {
  using Kind = srf_twin::GuideStep::Kind;
  constexpr int kWide = 370, kHigh = 230;
  QPixmap out(kWide * 2, kHigh * 2);  // 고해상도 화면
  out.setDevicePixelRatio(2.0), out.fill(QColor("#e9e2d4"));
  QPainter painter(&out);
  painter.setRenderHint(QPainter::Antialiasing);
  if (step.kind == Kind::BoxMake) {
    constexpr double kScale = 640.0;  // 픽셀 / m
    const QRectF box(kWide / 2.0 - 0.125 * kScale, kHigh - 12.0 - 0.32 * kScale, 0.25 * kScale, 0.32 * kScale);
    const QRectF at(kWide / 2.0 - srf_twin::kPaperShort * kScale / 2, box.bottom() - srf_twin::kPaperLong * kScale, srf_twin::kPaperShort * kScale, srf_twin::kPaperLong * kScale);
    painter.setPen(Qt::NoPen), painter.setBrush(QColor("#a06e3c")), painter.drawRect(box);
    painter.setBrush(Qt::white), painter.drawRect(at);
    painter.setPen(QPen(Qt::black, 0.01 * kScale, Qt::SolidLine, Qt::FlatCap));
    painter.drawLine(QPointF(at.center().x(), at.top()), QPointF(at.center().x(), at.bottom())), painter.drawLine(QPointF(at.left(), at.center().y()), QPointF(at.right(), at.center().y()));
    painter.setPen(QPen(QColor("#5c4a33"), 2)), painter.drawLine(QPointF(20, box.bottom()), QPointF(kWide - 20, box.bottom()));
    return out;
  }
  if (step.tilts() && tight) {  // 위에서 본 로봇 (앞이 위) 과 비워 둘 둘레
    const QPointF middle(kWide / 2.0, kHigh / 2.0);
    constexpr double kMeter = 92.0;
    painter.setPen(QPen(QColor("#1b6e3c"), 3, Qt::DashLine)), painter.setBrush(QColor(27, 110, 60, 30)), painter.drawEllipse(middle, kMeter, kMeter);
    painter.setPen(QPen(QColor("#1b6e3c"), 2)), painter.drawLine(middle, middle + QPointF(kMeter, 0));
    painter.setPen(Qt::NoPen), painter.setBrush(QColor("#1f3a5f")), painter.drawRoundedRect(QRectF(middle.x() - 13, middle.y() - 14, 26, 28), 4, 4);
    painter.setBrush(QColor("#d62828")), painter.drawEllipse(middle, 5, 5);
    QFont font = painter.font();
    font.setPixelSize(15), font.setBold(true), painter.setFont(font), painter.setPen(QColor("#1b6e3c"));
    painter.drawText(QRectF(middle.x() + 20, middle.y() - 24, 66, 20), Qt::AlignCenter, QStringLiteral("1 m")), painter.drawText(QRectF(middle.x() - 70, middle.y() + 34, 140, 22), Qt::AlignCenter, QStringLiteral("비워 두기"));
    return out;
  }
  if (step.tilts()) {  // 옆 · 앞에서 본 로봇: 한쪽을 든 모습과 바닥에 닿는 라이다
    const bool mirrored = step.kind == Kind::TiltLeft || step.kind == Kind::TiltBack, sideways = step.kind == Kind::TiltLeft || step.kind == Kind::TiltRight;
    painter.setPen(QPen(QColor("#5c4a33"), 2)), painter.drawLine(QPointF(20, 190), QPointF(kWide - 20, 190));
    if (mirrored) painter.translate(kWide, 0), painter.scale(-1.0, 1.0);
    painter.save(), painter.translate(125, 190), painter.scale(0.75, 0.75), painter.rotate(15.0), painter.translate(-174, -190);
    painter.setPen(Qt::NoPen), painter.setBrush(QColor("#1f3a5f")), painter.drawRoundedRect(QRectF(80, 135, 110, 40), 5, 5), painter.drawRoundedRect(QRectF(112, 100, 46, 35), 4, 4);
    painter.setBrush(QColor("#333")), painter.drawEllipse(QPointF(174, 176), 14, 14), painter.drawEllipse(QPointF(96, 176), sideways ? 14 : 8, sideways ? 14 : 8);
    painter.setBrush(QColor("#d62828")), painter.drawRect(QRectF(118, 92, 34, 9));
    painter.setPen(QPen(QColor("#d62828"), 2, Qt::DashLine)), painter.drawLine(QPointF(154, 97), QPointF(535, 97));
    painter.restore();
    painter.setPen(QPen(QColor("#1b6e3c"), 5)), painter.drawLine(QPointF(30, 165), QPointF(30, 100)), painter.drawLine(QPointF(30, 100), QPointF(20, 114)), painter.drawLine(QPointF(30, 100), QPointF(40, 114));  // 이쪽을 든다
    painter.resetTransform(), painter.scale(1.0, 1.0);
    QFont font = painter.font();
    font.setPixelSize(16), font.setBold(true), painter.setFont(font), painter.setPen(QColor("#1b6e3c"));
    static constexpr const char* kLift[] = {"뒤를 든다", "오른쪽을 든다", "앞을 든다", "왼쪽을 든다"};
    painter.drawText(mirrored ? QRectF(kWide - 150, 14, 135, 24) : QRectF(15, 14, 135, 24), Qt::AlignCenter, QString::fromUtf8(kLift[static_cast<int>(step.kind) - static_cast<int>(Kind::TiltForward)]));
    return out;
  }
  constexpr double kScale = 90.0, kMiddle = kWide / 2.0, kFront = kHigh - 42.0;  // 카메라 렌즈
  const auto box_at = [&](double distance, bool now) {
    const double face = kFront - distance * kScale;
    painter.setOpacity(now ? 1.0 : 0.25), painter.setPen(Qt::NoPen), painter.setBrush(QColor("#a06e3c")), painter.drawRect(QRectF(kMiddle - 0.11 * kScale, face - 0.25 * kScale, 0.22 * kScale, 0.25 * kScale));
    painter.setPen(QPen(QColor("#d62828"), 4)), painter.drawLine(QPointF(kMiddle - 0.105 * kScale, face), QPointF(kMiddle + 0.105 * kScale, face));
    painter.setOpacity(1.0);
  };
  if (step.kind == Kind::BoxPlace) {
    for (const double spot : srf_twin::kBoxSpots)
      if (spot != step.target) box_at(spot, false);
    box_at(step.target, true);
    const double face = kFront - step.target * kScale, x = kMiddle + 50.0;
    painter.setPen(QPen(QColor("#1f3a5f"), 2)), painter.drawLine(QPointF(x, face), QPointF(x, kFront));
    for (const double y : {face, kFront}) painter.drawLine(QPointF(x - 8, y), QPointF(x + 8, y));
    QFont font = painter.font();
    font.setPixelSize(24), font.setBold(true), painter.setFont(font);
    painter.drawText(QPointF(x + 14, 0.5 * (face + kFront) + 8), QStringLiteral("%1 m").arg(step.target, 0, 'f', 1));
    font.setPixelSize(12), font.setBold(false), painter.setFont(font), painter.setPen(QColor("#a01818"));
    painter.drawText(QPointF(kMiddle - 125, face + 5), QStringLiteral("A4 붙인 앞면"));
  }
  painter.setPen(Qt::NoPen), painter.setBrush(QColor("#1f3a5f")), painter.drawRoundedRect(QRectF(kMiddle - 15, kFront + 8, 30, 20), 3, 3), painter.drawRect(QRectF(kMiddle - 7, kFront, 14, 9));  // 카메라. 앞 끝이 렌즈
  QFont font = painter.font();
  font.setPixelSize(12), painter.setFont(font), painter.setPen(QColor("#1f3a5f")), painter.drawText(QPointF(kMiddle - 90, kFront + 22), QStringLiteral("카메라 렌즈"));
  return out;
}

// 나에 대해 아는 것. 제목 옆을 누르면 그것만 다시 알아본다
QString facts_html(const srf_twin::Meter::State& now, double area) {
  using Part = srf_twin::GuideStep::Part;
  struct Fact { const char *name, *title, *unit; double scale; int digits; };
  static constexpr Fact kEye[] = {{"fov_h", "가로로 보는 넓이", "°", 1.0 / kDegree, 1}, {"fov_v", "세로로 보는 넓이", "°", 1.0 / kDegree, 1}, {"depth_fov", "뎁스로 보는 넓이 (가로)", "°", 1.0 / kDegree, 1}, {"pitch", "아래로 숙인 각", "°", 1.0 / kDegree, 1}, {"height", "땅에서 눈까지", "mm", 1e3, 0}, {"camera_x", "라이다에서 눈까지 (앞으로)", "mm", 1e3, 0}};
  static constexpr Fact kBody[] = {{"wheel_left", "왼 바퀴 반지름", "mm", 1e3, 1}, {"wheel_right", "오른 바퀴 반지름", "mm", 1e3, 1}, {"separation", "두 바퀴 사이", "mm", 1e3, 0}, {"axle_x", "라이다에서 바퀴 축 (앞으로)", "mm", 1e3, 0}};
  static constexpr Fact kTilt[] = {{"lidar_z", "땅에서 라이다까지", "mm", 1e3, 0}, {"lidar_pitch", "라이다가 앞으로 숙은 각", "°", 1.0 / kDegree, 1}, {"lidar_roll", "라이다가 옆으로 기운 각", "°", 1.0 / kDegree, 1}, {"base_length", "딛고 선 크기 (앞뒤)", "mm", 1e3, 0}, {"base_width", "딛고 선 크기 (좌우)", "mm", 1e3, 0}};
  static constexpr Fact kLimit[] = {{"speed_max", "바퀴가 낸 가장 빠른 속도", "m/s", 1.0, 2}, {"turn_max", "가장 빨리 도는 속도", "°/s", 1.0 / kDegree, 0}, {"delay", "시키고 움직이기까지", "ms", 1e3, 0}};
  QString out = QStringLiteral("<table cellspacing=0 cellpadding=2 width='100%'>");
  const auto head = [&](const char* name, Part part) { out += QStringLiteral("<tr><td style='padding-top:7px'><b style='font-size:15px; color:#dfe8f5'>%1</b></td><td align=right style='padding-top:7px'><a href='%2' style='color:#6fa8dc; text-decoration:none'><small>다시 알아보기</small></a></td></tr>").arg(name).arg(static_cast<int>(part)); };
  const auto group = [&](const char* name, Part part, const auto& facts) {
    head(name, part);
    for (const Fact& fact : facts) {
      const auto found = now.values.find(fact.name);
      out += QStringLiteral("<tr><td style='color:%1'>%2</td>").arg(found == now.values.end() ? "#5a6a80" : "#aab8cc", fact.title);
      if (found == now.values.end()) out += QStringLiteral("<td align=right style='color:#5a6a80'>?</td></tr>");
      else out += QStringLiteral("<td align=right><b style='font-size:15px; color:#ffc65c'>%1 %2</b> <small style='color:#6b7a90'>±%3</small></td></tr>").arg(found->second.value * fact.scale, 0, 'f', fact.digits).arg(fact.unit + (std::string(fact.name) == "turn_max" && found->second.value > 0.95 * srf_twin::kFastTurn ? QStringLiteral(" 넘게") : QString())).arg(found->second.sigma * fact.scale, 0, 'f', fact.digits);
    }
  };
  group("눈", Part::Camera, kEye), group("몸", Part::Drive, kBody), group("높이", Part::Tilt, kTilt), group("한계", Part::Limit, kLimit);
  head("세상", Part::World);
  out += QStringLiteral("<tr><td style='color:%1'>본 넓이</td><td align=right>%2</td></tr></table>").arg(area > 0.0 ? "#aab8cc" : "#5a6a80", area > 0.0 ? QStringLiteral("<b style='font-size:15px; color:#ffc65c'>%1 m²</b>").arg(area, 0, 'f', 1) : QStringLiteral("<span style='color:#5a6a80'>?</span>"));
  return out;
}

// 지금 느끼는 것 한마디
QString feeling(const srf_twin::Meter::State& now, const srf_twin::GuideStep* step) {
  using Kind = srf_twin::GuideStep::Kind;
  if (step == nullptr) return {};
  if (step->kind == Kind::BoxPlace) {
    if (!now.seen) return QStringLiteral("<span style='color:#ff8d82'>상자가 안 보여요</span>");
    if (!now.placed) return QStringLiteral("<span style='color:#ff8d82'>상자가 %1 m 쯤에 있는 것 같아요</span>").arg(now.box->x, 0, 'f', 2);
    return QStringLiteral("<span style='color:#5fd08a'>상자가 보여요!</span>");
  }
  if (step->tilts()) {
    if (!now.tilt) return QStringLiteral("<span style='color:#aab8cc'>기울기 (IMU) 가 느껴지기를 기다려요. 안 느껴지면 건너뛰어 주세요</span>");
    return QStringLiteral("<span style='color:%1'>지금 <b>%2°</b> 기울었어요</span>").arg(*now.tilt > srf_twin::kTiltEnough ? "#5fd08a" : "#aab8cc").arg(*now.tilt / kDegree, 0, 'f', 0);
  }
  if (step->part != srf_twin::GuideStep::Part::Drive) return {};
  if (!now.box) return QStringLiteral("<span style='color:#aab8cc'>지금은 상자가 안 보여요. 다 움직이고도 안 보이면 상자를 카메라 앞에 두고 \"다시 알아보기\" 를 눌러 주세요</span>");
  return QStringLiteral("<span style='color:#aab8cc'>상자까지 <b>%1 m</b>%2</span>").arg(std::hypot(now.box->x, now.box->y), 0, 'f', 3).arg(now.forward ? QStringLiteral(" · 처음보다 %1 cm %2").arg(std::abs(*now.forward) * 100.0, 0, 'f', 1).arg(*now.forward >= 0.0 ? "다가갔어요" : "멀어졌어요") : QString());
}

int run(int argc, char** argv) {
  const srf_engine::Args args(argc, argv, {"--headless", "--record", "--go"});
  const std::string file = args.get("--config", ""), server = args.get("--server", ""), lang = args.get("--lang", ""), bind = args.get("--bind", "127.0.0.1"), screenshot = args.get("--screenshot", ""), robot_world = args.get("--robot-world", ""), simulator = args.get("--simulator", "");
  char started[32];
  const std::time_t now = std::time(nullptr);
  std::strftime(started, sizeof(started), "%Y-%m-%d_%H-%M-%S", std::localtime(&now));
  const std::string out = (std::filesystem::path(args.get("--out", "artifacts/twin-meter")) / started).string();  // 한 번 켜면 한 번 재는 것. 폴더는 처음 적을 때 생긴다
  const double duration = args.get("--duration", 0.0);
  const int port = args.get("--port", 0);
  const bool headless = args.flag("--headless"), record = args.flag("--record"), go = args.flag("--go");
  if (args.help() || file.empty() || !args.unknown().empty()) {
    std::fprintf(stderr, "usage: twin_meter --config configs/twin-meter/simulator.yaml [--server HOST:PORT] [--port PORT] [--bind 127.0.0.1] [--out DIR] [--robot-world FILE.yaml] [--simulator run-simulator.sh] [--record] [--headless] [--go] [--lang ko|en] [--duration SEC] [--screenshot FILE.png]\n"
                         "  --server: 붙을 로봇의 App (안 주면 설정 파일의 network.servers). 시작을 누르면 로봇이 움직인다 (cmd_vel_teleop)\n"
                         "  --port · --bind: 주면 문을 연다: viz 가 twin-meter 에 붙어 본다. 안 주면 아무도 못 붙는다\n"
                         "  --robot-world: 로봇만 있는 월드 파일. 내보내는 월드 (DIR/날짜_시각/world/world.yaml) 에 이 로봇이 들어간다\n"
                         "  --simulator: \"이 세상으로 시뮬레이터 띄우기\" 가 켜는 것 (--measured 날짜_시각 을 준다. PORT=9100)\n"
                         "  --record: 받은 것을 그대로 녹화한다 (DIR/날짜_시각/real.mcap)\n"
                         "  --go: 시범 · 시험: 단추를 대신 누른다. 상자가 보이면 넘어가고 로봇을 바로 움직인다. 상자 놓기와 기울이기는 사람이 한다\n");
    return args.help() ? 0 : 2;
  }
  srf_engine::i18n::set_language(srf_engine::i18n::choose_language(lang));

  const auto config = srf_engine::AppConfig::load(file);
  const auto robot = config.config("robot"), world = config.config("world"), slam = config.config("slam");
  if (!robot || !world || !slam) throw std::runtime_error(file + " 의 configs 에 robot · world · slam 이 있어야 한다");
  srf_twin::RealRobotOptions options;
  if (!server.empty()) options.network.servers = {srf_engine::net::PeerServer(server)};
  config.add_network(options.network);
  if (!server.empty()) options.network.servers.erase(options.network.servers.begin() + 1, options.network.servers.end());
  if (options.network.servers.size() != 1) throw std::runtime_error("붙을 로봇은 하나여야 한다 (--server 나 network.servers)");
  config.add_network(options.viewers);
  options.viewers.servers.clear();  // 로봇에 붙는 것은 network 하나뿐이다
  options.viewers.host = port > 0 ? bind : std::string(), options.viewers.port = static_cast<std::uint16_t>(port);  // 시킬 때만 문을 연다
  options.scan_topic = (*robot)["scan_topic"].as_string(options.scan_topic);
  options.image_topic = (*robot)["image_topic"].as_string(options.image_topic);
  options.depth_topic = (*robot)["depth_topic"].as_string(options.depth_topic);
  options.drive_topic = (*robot)["drive_topic"].as_string(options.drive_topic);

  sigset_t stop;
  sigemptyset(&stop), sigaddset(&stop, SIGINT), sigaddset(&stop, SIGTERM);
  pthread_sigmask(SIG_BLOCK, &stop, nullptr);  // 스레드를 만들기 전에: 아래 스레드가 받아 창을 닫는다 (녹화가 온전히 끝나게)
  if (headless) qputenv("QT_QPA_PLATFORM", "offscreen");
  if (!screenshot.empty()) qputenv("SRF_SIM_VIEW", "cpu");  // 그림으로 저장할 때는 CPU 렌더러
  QApplication application(argc, argv);

  srf_twin::RealRobot real(std::move(options));
  std::unique_ptr<srf::bag::Recorder> recorder;
  if (record) {
    std::filesystem::create_directories(out);
    recorder = std::make_unique<srf::bag::Recorder>(srf::bag::RecorderOptions{.path = (std::filesystem::path(out) / "real.mcap").string(), .topics = {}, .compress = true});
    recorder->start(real.link());
  }
  Incoming incoming;
  srf_engine::Node data(real.context(), "twin_meter_data");  // 이 PC 안에서 듣는다: 로봇에는 아무것도 안 간다
  listen(data, real.options(), incoming);
  srf_twin::LiveWorld live(real, srf_engine::to_parameters(*world), srf_engine::to_parameters(*slam));
  srf_twin::Twin twin(real, live, out);
  std::unique_ptr<srf_twin::MapWorld> map;  // 시뮬의 세상으로 만든 것
  std::vector<render::Instance> boxes;      // 그 부딪히는 상자

  srf_simulator::SharedScene scene;
  scene.view_distance = 5.0;
  srf_simulator::SnapshotStore snapshots;
  srf_engine::Context keys;  // 이 창의 키보드는 아무 로봇에도 가지 않는다
  srf_engine::Node node(keys, "twin_ui");
  srf_simulator::SceneWindow window(scene, snapshots, node, "cmd_vel_teleop");
  window.setWindowTitle(QStringLiteral("twin-meter — 세상을 알아 가는 중"));
  for (auto* bar : window.findChildren<QToolBar*>()) bar->hide();  // 배속 · 멈춤은 시뮬의 것: 진짜는 멈출 수 없다
  window.statusBar()->showMessage(QStringLiteral("드래그 회전 · 오른쪽 드래그 이동 · 휠 줌 · F 따라가기 · Space 멈춤"));
  constexpr const char* kStyle = R"(
    QWidget#panel { background: #111720; }
    QLabel, QCheckBox { color: #aab8cc; }
    QPushButton { background: #243042; color: #dfe8f5; border: 1px solid #354459; border-radius: 8px; padding: 7px 12px; }
    QPushButton:hover { background: #2f3e55; }
    QPushButton:disabled { color: #5a6a80; background: #18202b; }
    QPushButton#main { background: #ffc65c; color: #1b1405; border: 0; font-size: 18px; font-weight: bold; padding: 14px 26px; }
    QPushButton#main:hover { background: #ffd680; }
    QPushButton#main:disabled { background: #3a3526; color: #857a5e; }
    QPushButton#stop { background: #d63a2f; color: white; border: 0; font-size: 22px; font-weight: bold; padding: 18px 44px; }
    QComboBox { background: #243042; color: #dfe8f5; border: 1px solid #354459; border-radius: 8px; padding: 5px 10px; }
    QProgressBar { background: #1d2633; border: 0; border-radius: 3px; max-height: 6px; }
    QProgressBar::chunk { background: #ffc65c; border-radius: 3px; }
    QScrollArea { border: 0; background: #111720; }
    QScrollBar:vertical { background: #111720; width: 8px; }
    QScrollBar::handle:vertical { background: #354459; border-radius: 4px; min-height: 30px; }
    QScrollBar::add-line, QScrollBar::sub-line, QScrollBar::add-page, QScrollBar::sub-page { background: none; height: 0; })";
  // 칸 셋: 왼쪽 = 느끼는 것, 오른쪽 = 나, 아래 = 지금 궁금한 것. 가운데는 알아 가는 세상
  const auto panel = [&](Qt::DockWidgetArea area, QBoxLayout::Direction direction, int margin) {
    auto* dock = new QDockWidget(&window);
    dock->setTitleBarWidget(new QWidget(dock)), dock->setFeatures(QDockWidget::NoDockWidgetFeatures), dock->setStyleSheet(kStyle);
    auto* body = new QWidget(dock);
    body->setObjectName("panel");
    auto* column = new QBoxLayout(direction, body);
    column->setContentsMargins(margin, 10, margin, 10), column->setSpacing(7);
    if (area == Qt::BottomDockWidgetArea) dock->setWidget(body);
    else {
      auto* scroll = new QScrollArea(dock);  // 칸이 창보다 길면 굴린다
      scroll->setWidgetResizable(true), scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff), scroll->setWidget(body), dock->setWidget(scroll);
    }
    window.addDockWidget(area, dock);
    return std::pair{body, column};
  };
  window.setStyleSheet(window.styleSheet() + "QMainWindow::separator { width: 0px; height: 0px; }");
  window.setCorner(Qt::BottomLeftCorner, Qt::LeftDockWidgetArea), window.setCorner(Qt::BottomRightCorner, Qt::RightDockWidgetArea);
  const auto label = [](QWidget* parent, QBoxLayout* column, const QString& text = {}, const char* style = "") {
    auto* made = new QLabel(text, parent);
    made->setWordWrap(true), made->setStyleSheet(style), column->addWidget(made);
    return made;
  };
  constexpr const char* kHead = "font-size: 17px; font-weight: bold; color: #dfe8f5;";

  const auto [sense_body, sense] = panel(Qt::LeftDockWidgetArea, QBoxLayout::TopToBottom, 14);
  label(sense_body, sense, QStringLiteral("지금 느끼는 것"), kHead);
  auto* status = label(sense_body, sense);
  const auto screen = [&](const QString& name, int high) {
    label(sense_body, sense, name);
    auto* made = new QLabel(QStringLiteral("아직 안 느껴져요"), sense_body);
    made->setFixedSize(328, high), made->setAlignment(Qt::AlignCenter), made->setStyleSheet("background: #0b1017; color: #5a6a80; border-radius: 8px;");
    sense->addWidget(made);
    return made;
  };
  auto *camera = screen(QStringLiteral("눈 — 카메라"), 185), *depth = screen(QStringLiteral("멀고 가까움 — 뎁스 <small>(파랑 0.2 m → 빨강 3 m)</small>"), 185), *touch = screen(QStringLiteral("둘레 — 라이다 <small>(원 하나에 1 m)</small>"), 215);
  auto* details = new QCheckBox(QStringLiteral("숫자로 자세히"), sense_body);
  sense->addWidget(details);
  auto* table = label(sense_body, sense);
  table->setTextInteractionFlags(Qt::TextSelectableByMouse), sense->addStretch(1);
  sense_body->setFixedWidth(356), sense_body->parentWidget()->parentWidget()->setFixedWidth(370);

  const auto [me_body, me] = panel(Qt::RightDockWidgetArea, QBoxLayout::TopToBottom, 14);
  label(me_body, me, QStringLiteral("내가 아는 나"), kHead);
  auto* picture_of_me = new BodyView(me_body);
  me->addWidget(picture_of_me);
  auto* facts = label(me_body, me);
  facts->setTextInteractionFlags(Qt::LinksAccessibleByMouse | Qt::LinksAccessibleByKeyboard);
  me->addStretch(1);
  auto* use = new QWidget(me_body);  // 세상을 조금이라도 본 뒤에 나온다
  auto* use_column = new QVBoxLayout(use);
  use_column->setContentsMargins(0, 0, 0, 0);
  auto *make = new QPushButton(QStringLiteral("시뮬 세상으로 만들기"), use), *launch = new QPushButton(QStringLiteral("이 세상으로 시뮬레이터 띄우기"), use), *keep = new QPushButton(QStringLiteral("로봇이 쓸 지도로 저장"), use);
  launch->setVisible(!simulator.empty());
  auto* shown = new QComboBox(use);
  shown->addItems({QStringLiteral("보이는 것: 알아 가는 세상"), QStringLiteral("보이는 것: 시뮬 세상"), QStringLiteral("보이는 것: 시뮬에서 부딪히는 상자")});
  use_column->addWidget(make), use_column->addWidget(launch), use_column->addWidget(keep), use_column->addWidget(shown);
  auto* kept = label(use, use_column);
  me->addWidget(use);
  me_body->setFixedWidth(400), me_body->parentWidget()->parentWidget()->setFixedWidth(414);

  const auto [ask_body, ask] = panel(Qt::BottomDockWidgetArea, QBoxLayout::LeftToRight, 22);
  auto* words = new QVBoxLayout;
  auto* stages = label(ask_body, words, {}, "font-size: 14px;");
  auto* thought = label(ask_body, words, {}, "font-size: 23px; font-weight: bold; color: #ffe2a8;");
  auto* order = label(ask_body, words, {}, "font-size: 15px; color: #dfe8f5;");
  auto* felt = label(ask_body, words, {}, "font-size: 15px;");
  words->addStretch(1);
  auto* progress = new QProgressBar(ask_body);
  progress->setRange(0, 100), progress->setTextVisible(false), words->addWidget(progress);
  auto* small = new QHBoxLayout;
  auto *skip = new QPushButton(QStringLiteral("이건 건너뛰기"), ask_body), *again = new QPushButton(QStringLiteral("모두 잊고 처음부터"), ask_body);
  small->addWidget(skip), small->addWidget(again), small->addStretch(1), words->addLayout(small);
  ask->addLayout(words, 1);
  auto* picture = new QLabel(ask_body);
  picture->setFixedSize(290, 180), picture->setScaledContents(true), ask->addWidget(picture);
  auto *confirm = new QPushButton(QStringLiteral("놓았어요"), ask_body), *go_button = new QPushButton(QStringLiteral("움직여 봐"), ask_body), *stop_button = new QPushButton(QStringLiteral("멈춤"), ask_body);
  confirm->setObjectName("main"), go_button->setObjectName("main"), stop_button->setObjectName("stop");
  for (auto* button : {confirm, go_button, stop_button}) ask->addWidget(button), button->setFocusPolicy(Qt::NoFocus);
  ask_body->setFixedHeight(214);
  auto* halt = new QShortcut(Qt::Key_Space, &window);

  auto* dark = new QLabel(QStringLiteral("아직 세상을 몰라요"), &window.view());  // 눈을 알기 전에는 아무것도 못 그린다
  dark->setAlignment(Qt::AlignCenter), dark->setAttribute(Qt::WA_TransparentForMouseEvents), dark->setStyleSheet("background: rgba(6, 9, 14, 225); color: #5a6a80; font-size: 20px;");

  const auto build = [&] {
    if (!twin.save()) return false;
    const std::string ply = twin.surface_path();
    map = std::make_unique<srf_twin::MapWorld>(ply);
    boxes.clear();
    for (const auto& box : map->boxes()) {
      render::Instance one;
      const double x = box.high[0] - box.low[0], y = box.high[1] - box.low[1], z = box.high[2] - box.low[2];
      one.mesh = render::make_box(x, y, z), one.material = render::solid({0.95F, 0.55F, 0.2F});
      one.pose = render::Pose::translation(0.5 * (box.high[0] + box.low[0]), 0.5 * (box.high[1] + box.low[1]), 0.5 * (box.high[2] + box.low[2]));
      boxes.push_back(std::move(one));
    }
    // 시뮬레이터의 월드 파일로: 로봇만 있는 세상 (--robot-world) + 다시 만든 방. simulator --measured 가 연다
    const auto packages = srf_simulator::with_simulator_package(config.packages());
    const std::string folder = (std::filesystem::path(out) / "world").string(), file = folder + "/world.yaml";
    auto exported = robot_world.empty() ? srf_simulator::WorldConfig() : srf_simulator::WorldConfig::load(robot_world, packages);
    exported.objects.push_back(map->object("room", folder));
    exported.save(file, packages);
    std::printf("[twin-meter] 월드 파일: %s · 부딪히는 상자 %zu 개\n", file.c_str(), map->boxes().size());
    return true;
  };
  QObject::connect(confirm, &QPushButton::clicked, &window, [&] { twin.confirm(); });
  QObject::connect(halt, &QShortcut::activated, &window, [&] { twin.stop(); });
  QObject::connect(go_button, &QPushButton::clicked, &window, [&] { twin.go(); });
  QObject::connect(stop_button, &QPushButton::clicked, &window, [&] { twin.stop(); });
  QObject::connect(skip, &QPushButton::clicked, &window, [&] { twin.skip(); });
  QObject::connect(again, &QPushButton::clicked, &window, [&] { twin.restart(); });
  QObject::connect(facts, &QLabel::linkActivated, &window, [&](const QString& part) { twin.restart(static_cast<srf_twin::GuideStep::Part>(part.toInt())); });
  QObject::connect(keep, &QPushButton::clicked, &window, [&] {
    const std::string problem = twin.save_map();
    kept->setText(problem.empty() ? QStringLiteral("저장했습니다: %1").arg(QString::fromStdString((std::filesystem::path(out) / "maps").string())) : QString::fromStdString(problem));
  });
  QObject::connect(make, &QPushButton::clicked, &window, [&] {
    if (build()) shown->setCurrentIndex(1);
    else kept->setText(QStringLiteral("아직 본 세상이 없습니다"));
  });

  QObject::connect(launch, &QPushButton::clicked, &window, [&] {
    if (!build()) return kept->setText(QStringLiteral("아직 본 세상이 없습니다"));
    QProcess process;  // 따로 산다: twin-meter 를 닫아도 남는다
    auto environment = QProcessEnvironment::systemEnvironment();
    environment.insert(QStringLiteral("PORT"), QStringLiteral("9100"));  // 재고 있는 로봇의 9000 과 다르게
    process.setProcessEnvironment(environment);
    process.setProgram(QString::fromStdString(simulator)), process.setArguments({QStringLiteral("--measured"), QString::fromStdString(std::filesystem::path(out).filename().string())});
    kept->setText(process.startDetached() ? QStringLiteral("시뮬레이터를 켭니다") : QStringLiteral("시뮬레이터를 켜지 못했습니다: %1").arg(process.errorString()));
  });

  QTimer draw;
  QObject::connect(&draw, &QTimer::timeout, &window, [&] {
    const auto now = real.state();
    std::vector<render::Instance> instances;
    if (shown->currentIndex() == 0 || !map) live.add_render_instances(instances);
    else if (shown->currentIndex() == 1) map->add_render_instances(instances, true);
    else instances = boxes;
    real.add_render_instances(instances);
    if (now.body) {
      auto snapshot = std::make_shared<srf_simulator::SimulatorSnapshot>();
      snapshot->time = now.time.value_or(0.0);
      snapshot->robot_pose = {now.body->translation.x, now.body->translation.y, srf_engine::math::yaw_of(now.body->rotation)};
      snapshots.set(std::move(snapshot));
    }
    std::lock_guard<std::mutex> lock(scene.mutex);
    scene.instances = std::move(instances);
  });
  std::shared_ptr<const msgs::Image> shown_image, shown_depth;
  std::shared_ptr<const msgs::LaserScan> shown_scan;
  const auto show_picture = [](QLabel* screen, const std::shared_ptr<const msgs::Image>& now, std::shared_ptr<const msgs::Image>& before, const srf_twin::Meter::State* found = nullptr) {
    if (!now || now == before) return;
    before = now;
    QImage picture = shown_picture(*now);
    if (found != nullptr && picture.width() == found->width && picture.height() == found->height && !found->lines.empty()) {  // 영상에서 찾은 A4 의 줄
      picture = picture.convertToFormat(QImage::Format_RGB32);
      QPainter painter(&picture);
      painter.setPen(QPen(QColor("#19e36b"), 3));
      for (const auto& line : found->lines) painter.drawLine(QPointF(line[0], line[1]), QPointF(line[2], line[3]));
    }
    if (!picture.isNull()) screen->setPixmap(QPixmap::fromImage(picture).scaled(screen->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
    else screen->setText(QStringLiteral("이 영상은 그릴 수 없습니다: %1").arg(QString::fromStdString(now->encoding)));
  };
  QObject::connect(&draw, &QTimer::timeout, &window, [&] {
    std::shared_ptr<const msgs::Image> image, far;
    std::shared_ptr<const msgs::LaserScan> scan;
    {
      std::lock_guard<std::mutex> lock(incoming.mutex);
      image = incoming.image, far = incoming.depth, scan = incoming.scan;
    }
    const auto found = twin.measured();
    show_picture(camera, image, shown_image, &found), show_picture(depth, far, shown_depth);
    if (scan && scan != shown_scan) shown_scan = scan, touch->setPixmap(touch_picture(*scan, touch->size()));
  });
  draw.start(50);
  QTimer text;
  std::optional<std::size_t> pictured;  // 지금 그려 둔 안내 그림의 동작
  QObject::connect(&text, &QTimer::timeout, &window, [&] {
    const auto now = real.state();
    const auto world_now = live.state();
    const auto guide = twin.guide();
    status->setText(now.connected ? QStringLiteral("<span style='color:#5fd08a'>●</span> %1 의 몸 안에 있어요").arg(QString::fromStdString(now.name).toHtmlEscaped()) : QStringLiteral("<span style='color:#ff8d82'>●</span> 로봇을 기다려요. 로봇을 켜면 저절로 붙습니다"));
    const auto* step = guide && !guide->finished() ? &guide->steps()[guide->current()] : nullptr;
    const auto moving = twin.moving();
    const auto known = twin.measured();
    const bool by_hand = step != nullptr && step->by_hand(), tight = by_hand && step->tilts() && known.tight;
    stages->setText(guide ? stages_html(*guide) : QString());
    if (!guide) thought->setText(QStringLiteral("깨어나는 중이에요")), order->setText(QStringLiteral("라이다 (scan) 가 들어오기를 기다립니다"));
    else if (step == nullptr) thought->setText(QStringLiteral("나와 세상을 알았어요")), order->setText(QStringLiteral("오른쪽에서 시뮬 세상으로 만들 수 있습니다"));
    else {
      thought->setText(tight ? QStringLiteral("먼저 나를 넓은 곳으로 옮겨 주세요") : wonder(*step));
      QString text = tight ? move_first(*step) : QString::fromStdString(srf_twin::instruction(*step));
      if (!by_hand && !step->handheld && !moving.moving) text += QStringLiteral(". 둘레를 비우고 \"움직여 봐\" 를 누르세요");
      if (!moving.stopped.empty()) text = QStringLiteral("<b style='color:#ff8d82'>%1</b><br>").arg(QString::fromStdString(moving.stopped)) + text;
      order->setText(text);
    }
    felt->setText(tight ? QString() : feeling(known, step));
    confirm->setVisible(by_hand && !step->tilts()), confirm->setEnabled(by_hand && (step->kind != srf_twin::GuideStep::Kind::BoxPlace || known.placed));
    if (by_hand) confirm->setText(step->kind == srf_twin::GuideStep::Kind::BoxMake ? QStringLiteral("만들었어요") : step->kind == srf_twin::GuideStep::Kind::BoxAway ? QStringLiteral("치웠어요") : QStringLiteral("놓았어요"));
    go_button->setVisible(step != nullptr && !by_hand && !step->handheld && !moving.moving), stop_button->setVisible(moving.moving);
    skip->setEnabled(step != nullptr), progress->setVisible(step != nullptr && !by_hand);
    picture->setVisible(by_hand && step->kind != srf_twin::GuideStep::Kind::BoxAway);
    if (picture->isVisible() && pictured != 2 * guide->current() + tight) picture->setPixmap(box_picture(*step, tight)), pictured = 2 * guide->current() + tight;
    progress->setValue(guide ? static_cast<int>(guide->progress() * 100.0) : 0);
    picture_of_me->set(known.values);
    if (const QString text_now = facts_html(known, world_now.area); facts->text() != text_now) facts->setText(text_now);  // 같은 글을 다시 넣으면 누르던 링크가 끊긴다
    use->setVisible(world_now.area > 0.0);
    dark->setVisible(world_now.area <= 0.0), dark->resize(window.view().size());
    table->setVisible(details->isChecked());
    std::map<std::string, QString> values;
    {
      std::lock_guard<std::mutex> lock(incoming.mutex);
      values = incoming.values;
    }
    table->setText(incoming_html(now, values));
  });
  text.start(250);
  QTimer log;
  QObject::connect(&log, &QTimer::timeout, &window, [&] {
    const auto now = real.state();
    const auto world_now = live.state();
    const auto guide = twin.guide();
    std::printf("[twin-meter] %s %s", now.connected ? "연결" : "끊김", now.name.c_str());
    if (now.body) std::printf(" · 몸 %.2f %.2f %.0f°", now.body->translation.x, now.body->translation.y, srf_engine::math::yaw_of(now.body->rotation) / kDegree);
    std::printf(" · 세상 %.1f m² (구름 %llu, 갱신 %llu)", world_now.area, static_cast<unsigned long long>(world_now.clouds), static_cast<unsigned long long>(world_now.updates));
    if (guide && !guide->finished()) std::printf(" · 지침 %zu/%zu %s %.0f%%", guide->current() + 1, guide->steps().size(), srf_twin::name(guide->steps()[guide->current()].kind), guide->progress() * 100.0);
    for (const auto& [name, one] : twin.measured().values) std::printf(" · %s %.4f±%.4f", name.c_str(), one.value, one.sigma);
    if (const auto moving = twin.moving(); !moving.stopped.empty()) std::printf(" · %s", moving.stopped.c_str());
    std::printf("\n");
    std::fflush(stdout);
  });
  if (headless || go) log.start(2000);
  QTimer hands;  // --go: 사람 대신 누른다. 상자를 옮기고 로봇을 기울이는 것은 남이 한다 (시뮬 창의 "손으로 하기")
  QObject::connect(&hands, &QTimer::timeout, &window, [&] {
    const auto guide = twin.guide();
    if (!guide || guide->finished()) return;
    if (!guide->steps()[guide->current()].by_hand()) { if (!twin.moving().moving) twin.go(); }
    else if (twin.confirm()) std::printf("[twin-meter] 넘어감 %s\n", srf_twin::name(guide->steps()[guide->current()].kind));
  });
  if (go) hands.start(5000);

  std::thread([&stop] {
    int signal = 0;
    sigwait(&stop, &signal);
    QMetaObject::invokeMethod(QCoreApplication::instance(), [] { QApplication::quit(); });
  }).detach();
  if (duration > 0.0)
    QTimer::singleShot(static_cast<int>(duration * 1000.0), &window, [&] {
      if (!screenshot.empty()) window.grab().save(QString::fromStdString(screenshot));
      QApplication::quit();
    });
  window.resize(1600, 1000);
  window.show();
  QApplication::exec();
  draw.stop(), text.stop(), log.stop();
  data.shutdown();
  if (recorder) recorder->shutdown();
  if (live.state().area <= 0.0) return 0;  // 본 것이 없으면 빈 폴더를 남기지 않는다
  if (headless) std::printf("[twin-meter] 지도: %s\n", twin.save_map("twin").c_str());  // 창이 없으면 단추 대신
  build();
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  try {
    return run(argc, argv);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[twin-meter] %s\n", error.what());
    return 1;
  }
}
