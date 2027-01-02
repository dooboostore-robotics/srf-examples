// object-detector (PC 전용 — 로봇 Pi 4 에서는 무겁다): 로봇에 PeerNetwork 로 붙어, 로봇이 내는 토픽만으로
//   TSDF 3D 재구성 (ReconstructionNode — cuda → gpu → mps → cpu) 을 하고 바닥 위 물체의 3D 상자를 찾는다 (사용자 2026-12-15).
//   다음: 엔진의 object_detector (YOLO 종류 · shape_* 마커) 를 이리로 옮겨 3D 마커를 로봇에 보낸다.
//   창: 다시 만든 세계 (로봇 · 2D 지도 · 표면 · 지금 장 · 시야 · 물체 상자) — 진실과 견주면 시뮬 ↔ 실기 괴리다.
//   srf_recycling_ws_object_detector [--server HOST:PORT] [--secret-key-file FILE] [--server-public-key KEY]
//     --server 기본: 환경 변수 SRF_SERVER, 없으면 127.0.0.1:9000 (srf 명령과 같다)
#include <cstdlib>
#include <QApplication>
#include <QAbstractItemView>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QSpinBox>
#include <QDockWidget>
#include <QPushButton>
#include <QVBoxLayout>
#include <QLabel>
#include <QMainWindow>
#include <QPainter>
#include <QPixmap>
#include <QStatusBar>
#include <QTimer>

#include <atomic>
#include <cmath>
#include <cstdint>
#include <csignal>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>
#include <tuple>
#include <vector>

#include "object_detector_node.hpp"
#include "scene_view_node.hpp"
#include "srf_point_cloud_reconstruction/nodes/point_cloud_reconstruction_node.hpp"
#include "srf_engine/net/keys.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_engine/util/env.hpp"
#include "srf_simulator/scene/gpu_scene_view.hpp"

#ifndef SRF_RECYCLING_WS_URDF_PATH
#define SRF_RECYCLING_WS_URDF_PATH "configs/robots/srf_recycling_ws_description/urdf/turtlebot3_manipulation.urdf"
#endif
#ifndef SRF_RECYCLING_WS_CALIBRATION_DIR
#define SRF_RECYCLING_WS_CALIBRATION_DIR "artifacts/srf_recycling_ws/configs"
#endif

namespace {
std::atomic<bool> g_stop{false};
void request_stop(int signal) {
  if (g_stop.exchange(true) && signal == SIGINT) std::_Exit(130);  // 두 번째 Ctrl+C: 끝나기를 기다리지 않는다
}
}  // namespace

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv);
  if (args.help()) {
    std::cout << "usage: srf_recycling_ws_object_detector [--server HOST:PORT] [--secret-key-file FILE] [--server-public-key KEY] [--sim] [--detect-url URL] [--port 9001] [--config APP_YAML]\n"
                 "  물체 검출 (object_detector — YOLO 종류 · shape_* 마커) 과 3D 재구성 (srf-point-cloud-reconstruction) 을 로봇 밖 PC 에서 한다\n"
                 "  --server     붙을 App (예: pak.local:9000). 안 주면 환경 변수 SRF_SERVER, 그것도 없으면 127.0.0.1:9000\n"
                 "  --sim        로봇이 시뮬레이터다: 거르기 · 그리퍼 마스크를 sim_ 파일로, 검출을 실기에 맞춰 늦추고 버린다\n"
                 "               (SRF_SIM_DETECT_LATENCY 0.55 s · SRF_SIM_DETECT_DROP 0.30 · SRF_SIM_DETECT_FLIP 0.08)\n"
                 "  --detect-url 검출기 서버 (기본: SRF_RECYCLING_WS_DETECT_URL, 없으면 http://127.0.0.1:8768/detect)\n"
                 "  --port       이 프로그램도 다른 프로그램을 받는다 (기본 0 = 안 받음 — 로봇에만 붙는다)\n"
                 "  --config     App 설정 (app.yaml) — packages: 재구성의 자기 몸 거르기 package:// 메시. 없으면 메시를 못 찾는다\n"
                 "  --headless   창 없이 (오래 도는 시험 · QT_QPA_PLATFORM=offscreen) — 상태 줄을 10 s 마다 표준 출력에\n";
    return 0;
  }
  const std::string robot = args.get("--server", srf_engine::env::get("SRF_SERVER", "127.0.0.1:9000"));
  const std::string secret_key = srf_engine::net::secret_key_argument(args), server_public_key = args.get("--server-public-key", "");  // 로봇이 목록의 App 만 받을 때
  const bool sim = args.flag("--sim");
  const bool headless = args.flag("--headless");
  const std::string detect_url = args.get("--detect-url", srf_engine::env::get("SRF_RECYCLING_WS_DETECT_URL", "http://127.0.0.1:8768/detect"));
  const int port = args.get("--port", 0);
  const std::string config = args.get("--config", std::string());
  for (const auto& list : {args.unknown(), args.positional()}) {
    if (!list.empty()) {
      std::cerr << "알 수 없는 인자: " << list.front() << " (--help)\n";
      return 2;
    }
  }
  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);

  QApplication application(argc, argv);
  // App: 로봇 (server) 주소로 붙는다. 재구성 (라이브러리) 이 3D 마커 · 표면을 내고, 장면 노드가 그걸 받아 창에 그린다
  srf_engine::net::PeerNetworkOptions network;
  network.name = "srf_recycling_ws_object_detector";
  network.servers.emplace_back(robot, server_public_key);  // 끊기면 1초마다 다시 붙는다
  network.secret_key = secret_key;
  if (port > 0) {
    network.host = "0.0.0.0";
    network.port = static_cast<std::uint16_t>(port);
  }
  srf_engine::Context::Options options;
  options.network = std::move(network);
  const auto app_config = config.empty() ? srf_engine::AppConfig() : srf_engine::AppConfig::load(config);
  options.packages = app_config.packages();                // package:// 메시 (재구성의 자기 몸 거르기)
  app_config.add_tool_network(options.network, port > 0);  // network 절: 보안 · 열쇠 · 받는 App 의 목록 (명령줄이 이긴다). 붙기만 할 때 열쇠를 하나도 안 주면 보안 끔
  // 물체 검출기: 엔진에 있던 것 그대로 (사용자 2026-12-15 — 로봇에서 PC 로). 로봇의 가공 깊이 (depth_processor) 를 받는다
  srf_recycling_ws::ObjectDetectorNode::Options detector;
  detector.detect_url = detect_url;
  const std::filesystem::path calibration = srf_engine::env::get("SRF_RECYCLING_WS_CALIBRATION_DIR", SRF_RECYCLING_WS_CALIBRATION_DIR);
  detector.ignore_path_realsense = (calibration / (sim ? "detector/sim_realsense_ignore.json" : "detector/real_realsense_ignore.json")).string();
  detector.gripper_mask_path = (calibration / (sim ? "detector/sim_realsense_gripper_ignore_mask.json" : "detector/real_realsense_gripper_ignore_mask.json")).string();
  detector.depth_topic = "camera/depth/image_rect_raw/process";  // depth_processor 출력 (컬러 크기 · 컬러 화각, 고친 카메라 프레임)
  detector.camera_frame = detector.depth_frame = "camera_color_optical_frame_fitted";
  // 실기: 점구름은 이 PC 에서 (컬러 + 가공 깊이) 만든다 — 로봇 점구름을 WiFi 로 받으면 링크가 막힌다. 시뮬은 같은 PC 라 로봇 것을 쓴다
  const std::string cloud_topic = "camera/depth/color/points";  // 로봇 RealSenseNode 가 낸 점구름 (그리퍼 마스크 적용)
  {  // 받는 쪽 카메라 모델: 깊이 화각 = 컬러 화각 (가공 깊이는 컬러에 맞췄다), 세로는 16:9 에서 — 엔진 (미션) 과 같은 식
    const double hfov = 70.36, vfov = 2.0 * std::atan(std::tan(hfov * 3.14159265358979323846 / 360.0) * 9.0 / 16.0) * 360.0 / (2.0 * 3.14159265358979323846);
    detector.camera = srf_recycling_ws::detector::CameraModel{hfov, hfov, vfov};
  }
  if (sim) {  // 시뮬레이터 렌더 + 가까운 검출기는 실기보다 빠르고 잘 본다 → 실기 검출에 맞춘다 (2026-12-08 실기 lock on 비교)
    detector.min_latency = std::stod(srf_engine::env::get("SRF_SIM_DETECT_LATENCY", "0.55"));
    detector.item_drop_rate = std::stod(srf_engine::env::get("SRF_SIM_DETECT_DROP", "0.30"));
    detector.item_flip_rate = std::stod(srf_engine::env::get("SRF_SIM_DETECT_FLIP", "0.08"));
  }
  srf_recycling_ws::sim::SceneViewNode* node_ptr = nullptr;
  srf_point_cloud_reconstruction::PointCloudReconstructionNode* reconstruction_ptr = nullptr;
  srf_recycling_ws::ObjectDetectorNode* detector_ptr = nullptr;
  srf_engine::App app(
      [&node_ptr, &reconstruction_ptr, &detector_ptr, &detector, sim, cloud_topic](srf_engine::Context& context) {
        std::vector<std::unique_ptr<srf_engine::Node>> nodes;
        // 자기 몸 거르기: robot_description 의 package:// 메시는 --config 의 packages (context.packages()) 로 찾는다
        auto reconstruction = std::make_unique<srf_point_cloud_reconstruction::PointCloudReconstructionNode>(
            context, "point_cloud_reconstruction",
            std::map<std::string, srf_engine::ParamValue>{
                // 실기: 팔 끝 카메라 자세 오차 (바닥이 2 m 에서 ~8 cm 뜬다 · 2026-12-16 녹화) 로 다시 본 표면이 "꿰뚫음" 으로 지워진다 — 판정 문턱을 넓힌다 (0.005 → 0.01: 남는 표면 51 → 57 %)
                {"depth_noise", sim ? 0.005 : 0.01}, {"floor_fit", !sim},
                {"cloud_topic", cloud_topic}});
        reconstruction_ptr = reconstruction.get();
        nodes.push_back(std::move(reconstruction));
        // package:// 메시는 이 PC 의 description 에서 찾는다 (ROS 의 RViz 처럼 — robot_description 에는 경로만 온다)
        auto node = std::make_unique<srf_recycling_ws::sim::SceneViewNode>(
            context, std::filesystem::path(SRF_RECYCLING_WS_URDF_PATH).parent_path().string(), "scene_view",
            std::map<std::string, srf_engine::ParamValue>{{"cloud_topic", cloud_topic}});
        node_ptr = node.get();
        nodes.push_back(std::move(node));
        auto object_detector = std::make_unique<srf_recycling_ws::ObjectDetectorNode>(context, detector);
        detector_ptr = object_detector.get();
        nodes.push_back(std::move(object_detector));
        return nodes;
      },
      options);
  auto& node = *node_ptr;
  auto& reconstruction = *reconstruction_ptr;
  // 표면은 점 대신 색 있는 메시로 (같은 프로세스 — 메시 메시지 타입이 아직 없다)
  reconstruction.set_mesh_listener([&node](std::shared_ptr<const srf_point_cloud_reconstruction::TsdfMesh> mesh) { node.set_mesh(mesh); });

  QMainWindow window;
  window.setWindowTitle(QString("object-detector — 로봇 %1 이 본 세계 (TSDF · 물체)").arg(QString::fromStdString(robot)));
  // 시뮬레이터 진실 화면과 같은 뷰 · 같은 조작 (드래그 회전 · 오른쪽 드래그 이동 · 휠 · F 따라가기 · L 라이다 · W/A/S/D 주행)
  if (headless) window.setCentralWidget(new QLabel("headless"));  // offscreen 에는 OpenGL 화면이 없다 (QOpenGLWidget 가 죽는다)
  else window.setCentralWidget(srf_simulator::make_scene_view(node.scene(), node.snapshots(), node, "cmd_vel_teleop", &window));
  auto* status = new QLabel;
  window.statusBar()->addWidget(status);
  // 오른쪽 패널: 지금 쓰는 YOLO 검출 서버 · 모델 (viz 분리수거 탭에서 바꾸면 따라간다)
  auto* yolo = new QLabel;
  yolo->setTextInteractionFlags(Qt::TextSelectableByMouse);
  yolo->setAlignment(Qt::AlignTop | Qt::AlignLeft);
  yolo->setMargin(8);
  auto* dock = new QDockWidget("YOLO 검출기", &window);
  dock->setFeatures(QDockWidget::NoDockWidgetFeatures);
  auto* side = new QWidget;
  auto* side_layout = new QVBoxLayout(side);
  auto* reset_button = new QPushButton("3D 재구성 (voxel) 초기화");
  QObject::connect(reset_button, &QPushButton::clicked, [&reconstruction] { reconstruction.reset(); });
  side_layout->addWidget(reset_button);
  // 검출기 모델: 목록은 노드가 3 s 마다 읽는 서버 /health 의 "models", 고르면 select_model (model.json 에 남는다)
  auto* model_box = new QComboBox;
  model_box->setToolTip("검출 서버 (detect_server) 의 모델 — 고르면 artifacts/srf_recycling_ws/configs/ml/model.json 에 남는다");
  QObject::connect(model_box, &QComboBox::activated, [detector_ptr, model_box](int index) {
    const auto name = model_box->itemData(index).toString().toStdString();
    if (!name.empty()) (void)detector_ptr->select_model(name);
  });
  side_layout->addWidget(new QLabel("검출기 모델"));
  side_layout->addWidget(model_box);
  // 3D 재구성 설정: 재구성 노드의 진짜 매개변수를 바꾼다 (파라미터 서비스와 같다) — 칸을 바꾸면 지도 · 물체 상자 · 바닥이 그 칸으로 처음부터 다시 쌓인다
  {
    auto* grid = new QGridLayout;
    int row = 0;
    const auto add_double = [&](const char* label, const char* parameter, double low, double high, double step, int decimals, const char* tip) {
      auto* box = new QDoubleSpinBox;
      box->setRange(low, high), box->setSingleStep(step), box->setDecimals(decimals), box->setKeyboardTracking(false), box->setToolTip(tip);
      box->setValue(reconstruction.get_parameter_as<double>(parameter));
      const std::string name = parameter;
      QObject::connect(box, &QDoubleSpinBox::valueChanged, [&reconstruction, name, box](double v) {
        try {
          if (name == "voxel_size")  // truncation 은 칸의 4 배로 따라간다 (기본 1 cm · 4 cm 와 같은 비) — 칸만 키우면 표면이 끊긴다
            reconstruction.set_parameter("truncation", 4.0 * v);
          reconstruction.set_parameter(name, v);
        } catch (const std::exception& e) {
          std::fprintf(stderr, "[object-detector] %s = %g 못 바꿨다: %s\n", name.c_str(), v, e.what());
          const QSignalBlocker block(box);
          box->setValue(reconstruction.get_parameter_as<double>(name));
        }
      });
      grid->addWidget(new QLabel(label), row, 0), grid->addWidget(box, row++, 1);
    };
    add_double("칸 크기 voxel_size (m)", "voxel_size", 0.005, 0.10, 0.005, 3, "TSDF 칸 = 메시 격자 간격. 물체 상자도 이 칸으로 찾는다 — 바꾸면 지도를 다시 쌓는다");
    {
      auto* box = new QSpinBox;
      box->setRange(0, 100), box->setKeyboardTracking(false), box->setToolTip("표면을 Taubin 으로 다듬는 번 수 (0 = 칸 그대로) — 바닥 높이 · 기울기, 물체 상자 높이, 메시가 다듬은 표면으로 나온다");
      box->setValue(static_cast<int>(reconstruction.get_parameter_as<std::int64_t>("smooth")));
      QObject::connect(box, &QSpinBox::valueChanged, [&reconstruction](int v) { reconstruction.set_parameter("smooth", v); });
      grid->addWidget(new QLabel("다듬는 횟수 smooth (번)"), row, 0), grid->addWidget(box, row++, 1);
    }
    {  // 메시 방법 (재구성 노드 mesher — SurfaceMesher 하위 클래스): 기본 Surface Nets
      auto* box = new QComboBox;
      box->addItem("Surface Nets (부드러움 · 기본)", "surface_nets");
      box->addItem("Marching Cubes (모서리에 딱 맞음)", "marching_cubes");
      box->setToolTip("표면 메시를 만드는 방법 — 보이는 메시만 바뀐다 (바닥 · 물체 상자는 다듬은 표면 칸으로)");
      box->setCurrentIndex(std::max(0, box->findData(QString::fromStdString(reconstruction.get_parameter_as<std::string>("mesher")))));
      QObject::connect(box, &QComboBox::activated, [&reconstruction, box](int index) {
        reconstruction.set_parameter("mesher", box->itemData(index).toString().toStdString());
      });
      grid->addWidget(new QLabel("메시 방법 mesher"), row, 0), grid->addWidget(box, row++, 1);
    }
    side_layout->addWidget(new QLabel("<b>3D 재구성 설정</b>"));
    side_layout->addLayout(grid);
  }
  // 3D 화면 보기 토글
  for (const auto& [label, parameter, on] : std::vector<std::tuple<const char*, const char*, bool>>{
           {"RGB (카메라 지금 장 · 색 그대로)", "show_live", true},
           {"Depth (카메라 지금 장 · 가까움 빨강 → 멂 파랑)", "show_depth", false},  // 그 장의 2 ~ 98 % 거리로 펼친다
           {"3D 마커 (물체 상자 · 종류)", "show_markers", true},
           {"메시 면 (카메라 색)", "show_mesh", true},
           {"메시 면 (바닥에서 높이 색)", "show_mesh_height", false},
           {"메시 이음선 (바닥에서 높이 색)", "show_mesh_edges", false},
           {"표면 점 (메시 전 · 칸마다 점 하나)", "show_surface_points", false}}) {
    auto* box = new QCheckBox(QString::fromUtf8(label));
    box->setChecked(on);
    const std::string name = parameter;
    QObject::connect(box, &QCheckBox::toggled, [&node, name](bool checked) { node.set_parameter(name, checked); });
    side_layout->addWidget(box);
  }
  // 손목 카메라 RGB 영상 + YOLO 가 찾은 상자 (object_detector/seen — 0~1000 좌표, OBB 면 네 꼭짓점)
  auto* yolo_boxes = new QCheckBox("YOLO 상자 그리기");
  yolo_boxes->setChecked(true);
  side_layout->addWidget(yolo_boxes);
  auto* video = new QLabel;
  video->setMinimumSize(320, 180);
  video->setAlignment(Qt::AlignCenter);
  video->setStyleSheet("background:#111");
  side_layout->addWidget(video);
  side_layout->addWidget(yolo, 1);
  dock->setWidget(side);
  window.addDockWidget(Qt::RightDockWidgetArea, dock);
  QTimer yolo_timer;
  QObject::connect(&yolo_timer, &QTimer::timeout, yolo, [detector_ptr, yolo, model_box] {
    const auto p = detector_ptr->panel();
    const std::string& url = p.detect_url;
    {  // 모델 콤보: 서버 목록 + 지금 고른 것 (목록에 없으면 "(서버에 없음)")
      const auto chosen_at = url.find("/detect/");
      const QString chosen = chosen_at == std::string::npos ? QString() : QString::fromStdString(url.substr(chosen_at + 8));
      QStringList names;
      const auto health = srf_engine::Json::parse(p.server).value_or(srf_engine::Json::object());
      if (health["models"].is_array())
        for (const auto& m : health["models"].as_array()) names << QString::fromStdString(m.as_string());
      QStringList items = names;
      if (chosen.isEmpty()) items.prepend("");
      else if (!names.contains(chosen)) items.prepend(chosen);
      QStringList current;
      for (int i = 0; i < model_box->count(); ++i) current << model_box->itemData(i).toString();
      if (current != items) {
        const QSignalBlocker block(model_box);
        model_box->clear();
        for (const auto& n : items)
          model_box->addItem(n.isEmpty() ? "(안 고름)" : names.contains(n) ? n : n + " (서버에 없음)", n);
      }
      if (!model_box->view()->isVisible()) model_box->setCurrentIndex(std::max(0, static_cast<int>(items.indexOf(chosen))));
    }
    const auto at = url.find("/detect");
    const std::string server = at == std::string::npos ? url : url.substr(0, at);
    const auto slash = url.find("/detect/");
    const std::string model = slash == std::string::npos ? "(안 고름 — viz 분리수거 탭)" : url.substr(slash + 8);
    const auto esc = [](const std::string& s) { return QString::fromStdString(s).toHtmlEscaped(); };
    const std::string state = !p.error.empty() ? "<span style='color:#e66'>오류</span>" : p.responses > 0 ? "<span style='color:#6c6'>응답 중</span>" : "대기";
    QString body = esc(p.last_body.substr(0, 160));
    yolo->setText(QString("<b>서버</b><br>%1<br>상태: %2<br>%3<br><br><b>모델</b><br>%4<br><br><b>검출</b><br>%5<br>요청 %6 · 응답 %7<br>%8 장/s · 왕복 %9 ms (평균 %10 ms)<br>보낸 양 %11 KB<br><br><b>마지막 응답</b><br><small>%12</small>")
                      .arg(esc(server), QString::fromStdString(state), esc(p.server.empty() ? "" : p.server.substr(0, 120)), esc(model),
                           p.watching ? "켜짐 (미션)" : "형태 마커가 화면에 있을 때")
                      .arg(p.requests).arg(p.responses)
                      .arg(p.rate, 0, 'f', 1).arg(p.round_ms, 0, 'f', 0).arg(p.mean_ms, 0, 'f', 0).arg(p.sent_kb, 0, 'f', 0)
                      .arg(body)
                      + (p.error.empty() ? QString() : QString("<br><br><b style='color:#e66'>오류</b><br>%1").arg(esc(p.error))));
    yolo->setWordWrap(true);
    yolo->setMinimumWidth(240);
  });
  yolo_timer.start(500);
  QTimer video_timer;
  QObject::connect(&video_timer, &QTimer::timeout, video, [detector_ptr, video, yolo_boxes] {
    const auto v = detector_ptr->view();
    const auto& c = v.color;
    QImage image;
    if ((c.encoding == "rgb8" || c.encoding == "bgr8") && c.width > 0 && c.height > 0 && c.data.size() >= std::size_t{c.step} * c.height) {
      image = QImage(c.data.data(), static_cast<int>(c.width), static_cast<int>(c.height), static_cast<int>(c.step), QImage::Format_RGB888).copy();
      if (c.encoding == "bgr8") image = image.rgbSwapped();
    } else if (!c.data.empty()) {
      image.loadFromData(c.data.data(), static_cast<int>(c.data.size()));  // jpeg · png
    }
    if (image.isNull()) return;
    if (yolo_boxes->isChecked() && !v.seen.empty()) {
      QPainter painter(&image);
      painter.setRenderHint(QPainter::Antialiasing);
      QFont font = painter.font();
      font.setPixelSize(std::max(12, image.height() / 22));
      font.setBold(true);
      painter.setFont(font);
      const double sx = image.width() / 1000.0, sy = image.height() / 1000.0;
      const auto seen = srf_engine::Json::parse(v.seen).value_or(srf_engine::Json::object());
      if (seen["objects"].is_array())
        for (const auto& o : seen["objects"].as_array()) {
          const auto& b = o["bbox"];
          if (!b.is_array() || b.as_array().size() < 4) continue;
          const QRectF box(QPointF(b.as_array()[0].as_double() * sx, b.as_array()[1].as_double() * sy),
                           QPointF(b.as_array()[2].as_double() * sx, b.as_array()[3].as_double() * sy));
          painter.setPen(QPen(QColor(255, 210, 40), 2));
          painter.setBrush(Qt::NoBrush);
          if (o["polygon"].is_array() && o["polygon"].as_array().size() >= 3) {
            QPolygonF polygon;
            for (const auto& p : o["polygon"].as_array())
              if (p.is_array() && p.as_array().size() >= 2) polygon << QPointF(p.as_array()[0].as_double() * sx, p.as_array()[1].as_double() * sy);
            painter.drawPolygon(polygon);
          } else {
            painter.drawRect(box);
          }
          const QString text = QString::fromStdString(o["label"].as_string(o["category"].as_string()));
          QRectF tag = QFontMetricsF(font).boundingRect(text).adjusted(-3, -1, 3, 1);
          tag.moveBottomLeft(box.topLeft() - QPointF(0, 1));
          if (tag.top() < 0) tag.moveTopLeft(box.topLeft() + QPointF(0, 1));  // 영상 위로 넘치면 상자 안쪽에
          painter.fillRect(tag, QColor(0, 0, 0, 190));
          painter.drawText(tag, Qt::AlignCenter, text);
        }
    }
    video->setPixmap(QPixmap::fromImage(image).scaled(video->width(), video->height(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
  });
  video_timer.start(100);
  QTimer status_timer;
  QObject::connect(&status_timer, &QTimer::timeout, status, [&node, &reconstruction, detector_ptr, status, &application, headless] {
    if (g_stop.load()) application.quit();
    {  // 3D 상자 위 종류 (형태 마커의 YOLO 표) · 크기 (바닥 긴 변 × 짧은 변 × 높이, cm)
      std::vector<srf_simulator::SharedScene::Label> labels;
      for (const auto& l : detector_ptr->shape_labels()) {
        const auto cm = [](double m) { return std::to_string(static_cast<int>(std::lround(m * 100.0))); };
        const std::string size = cm(l.scale.x) + "×" + cm(l.scale.y) + "×" + cm(l.scale.z) + " cm";
        labels.push_back({{l.pose.position.x, l.pose.position.y, l.pose.position.z + l.scale.z / 2.0 + 0.04}, l.klass.empty() ? size : l.klass + " " + size});
      }
      node.set_labels(std::move(labels));
    }
    const auto s = node.stats();
    const auto r = reconstruction.stats();
    const auto mark = [](bool on) { return on ? "O" : "-"; };
    const QString floor = QString(" · 바닥 칸 %1 (%2 ~ %3 cm)").arg(static_cast<qulonglong>(r.floor_cells))
                              .arg(r.floor_lowest * 100, 0, 'f', 1).arg(r.floor_highest * 100, 0, 'f', 1) +
                          (r.floor_fit ? QString(" · 바닥 보정 %1 cm %2° (못 찾은 장 %3)").arg(r.floor_fit_dz * 100, 0, 'f', 1)
                                             .arg(r.floor_fit_tilt_deg, 0, 'f', 1).arg(static_cast<qulonglong>(r.floor_fit_misses))
                                       : QString(" · 바닥 보정 꺼짐"));
    status->setText(QString("robot_description %1 · map %2 · 위치 (map→base_footprint) %3 · TSDF [%4] 블록 %5 · 표면 %6 (삼각형 %9) · 물체 %7 · 쌓은 클라우드 %8")
                        .arg(mark(s.robot), mark(s.map), mark(s.pose))
                        .arg(QString::fromStdString(r.device.empty() ? "-" : r.device))
                        .arg(static_cast<qulonglong>(r.blocks))
                        .arg(static_cast<qulonglong>(r.surface))
                        .arg(static_cast<qulonglong>(r.objects))
                        .arg(static_cast<qulonglong>(r.clouds))
                        .arg(static_cast<qulonglong>(r.mesh_triangles)) + floor);
    static int ticks = 0;
    if (headless && ++ticks % 40 == 0) std::printf("[object-detector] %s\n", status->text().toStdString().c_str()), std::fflush(stdout);
  });
  status_timer.start(250);
  window.resize(1100, 760);
  if (!headless) window.show();
  std::printf("[object-detector] 로봇 %s 에 붙는다. Ctrl+C 또는 창을 닫으면 끝난다.\n", robot.c_str());
  std::fflush(stdout);
  const int code = application.exec();
  reconstruction.set_mesh_listener(nullptr);  // 장면 노드가 먼저 사라져도 부르지 않게
  app.shutdown();
  return code;
}
