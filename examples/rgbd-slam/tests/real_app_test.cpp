// 장치 없이 실기 앱 (real_app.cpp) 의 흐름 전부: 가짜 D435 + 가짜 usbmuxd 뒤의 폰으로 켜기 → (시작 → 끝) × 3, 첫 걷기에서 세 축으로 돌려 폰의 각도 찾기, 두 번째에서 카메라가 빠졌다 다시 꽂힘 → 끄기 → 마지막 기록을 --replay.
//   밖에서는 웹 Viz 처럼 붙는다 (다른 Context, 서비스 handheld/start · stop, 토픽 handheld/session · rates)
//   --color-encoding rgb8|jpeg · --jpeg-quality Q: 실기 앱과 같다
//   --config F: 기본 configs/real.yaml (자이로까지는 configs/real_gyro.yaml)
//   --hold S: 첫 시작 전에 이만큼 기다린다 (화면을 띄워 볼 때)
//   --seconds S: 걷기 하나의 길이 (기본 6 — 길게 주면 기록의 크기 · CPU 를 재는 데 쓴다)   --walks N   --port P   --records DIR (기본: 임시 폴더, 끝나면 지운다)
#include <signal.h>
#include <stdlib.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "camera_calibration_json.hpp"
#include "engine/engine_options_json.hpp"
#include "hardware/fake_camera.hpp"
#include "iphone_srf/simulator/fake_usbmuxd.hpp"
#include "iphone_srf/simulator/sensor_stream_messages.hpp"
#include "phone_align.hpp"
#include "real_app.hpp"
#include "srf/bag/mcap.hpp"
#include "srf_engine/app.hpp"
#ifdef SRF_ENGINE_HAS_OPENCL
#include "srf_engine/compute/opencl_device.hpp"
#endif
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/msgs/rcl_interfaces.hpp"
#include "srf_engine/net/topic_codec.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_map/map_srv.hpp"

namespace {
using namespace srf_engine;

int failures = 0;
void check(bool ok, const std::string& what) {
  std::printf("[%s] %s\n", ok ? "ok" : "FAIL", what.c_str());
  std::fflush(stdout);
  failures += !ok;
}

constexpr double kPhoneClock = -1234.5;  // s: 폰의 시계 - 이 PC 의 시계
void phone(const rgbd_slam::FakeCamera& body, const iphone_srf::simulator::FakeUsbmuxd::Connection& connection) {  // 50 Hz: 진짜 아이폰에서 잰 것
  namespace stream = iphone_srf::simulator::sensor_stream;
  while (!connection.done()) {
    const double time = rgbd_slam::FakeCamera::now();
    if (!connection.send(stream::frame(stream::imu(static_cast<std::uint64_t>((time + kPhoneClock) * 1e9), {0.0, 0.0, 0.1}, body.phone_rate(time), {0.0, 0.0, 0.0, 1.0})))) return;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
}

// 웹 Viz 자리
class Viewer {
 public:
  explicit Viewer(int port) : app_(nullptr, options(port)) {
    session_ = app_.context().topics().subscribe<msgs::String>("handheld/session", [this](const msgs::String& m) { keep(m, now_); }, QOS_LATCHED);
    align_ = app_.context().topics().subscribe<msgs::String>("handheld/phone_align", [this](const msgs::String& m) { keep(m, phone_); }, QOS_LATCHED);
    diagnostics_ = app_.context().topics().subscribe<msgs::DiagnosticArray>("diagnostics", [this](const msgs::DiagnosticArray& m) {
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto& status : m.status)
        if (status.name == "cartographer_node: map_mesh") mesh_ = status.message;
    });
    rates_ = app_.context().topics().subscribe<msgs::String>("handheld/rates", [this](const msgs::String& m) { keep(m, fps_); }, QOS_DEFAULT);
  }
  // 그 상태가 될 때까지. 돌려주는 값 = 화면의 글 (시간이 다 되면 빈 글)
  std::string wait(const std::string& state, double seconds) {
    const auto give_up = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < give_up) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (now_["state"].as_string() == state) return now_["text"].as_string();
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return {};
  }
  bool press(const std::string& button) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      now_ = Json::object();
    }
    for (int tries = 0; tries < 50; ++tries) try {  // 앱이 판을 새로 만드는 동안은 끊겨 있다
        return app_.context().services().call<msgs::TriggerRequest, msgs::TriggerResponse>("handheld/" + button, msgs::TriggerRequest{}).success;
      } catch (const std::exception&) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    return false;
  }
  // 화면의 "저장할 때 채우기" 자리: 노드 파라미터 하나 (글). set 의 답 = 거절한 까닭 ("" = 됐다)
  std::string get(const std::string& node, const std::string& name) {
    const auto values = app_.context().services().call<msgs::rcl_interfaces::GetParametersRequest, msgs::rcl_interfaces::GetParametersResponse>(node + "/get_parameters", {{name}}).values;
    return values.empty() ? std::string() : values.front().string_value;
  }
  std::string set(const std::string& node, const std::string& name, const std::string& value) {
    msgs::rcl_interfaces::SetParametersRequest request;
    msgs::rcl_interfaces::Parameter parameter;
    parameter.name = name, parameter.value.type = static_cast<std::uint8_t>(msgs::rcl_interfaces::ParameterType::String), parameter.value.string_value = value;
    request.parameters.push_back(parameter);
    const auto results = app_.context().services().call<msgs::rcl_interfaces::SetParametersRequest, msgs::rcl_interfaces::SetParametersResponse>(node + "/set_parameters", request).results;
    return results.empty() ? "답이 없다" : results.front().successful ? std::string() : results.front().reason;
  }
  // 앱이 "시작 전" 이라고 하나 (화면은 이것으로 띄울 노드를 읽는다)
  bool planned() {
    try {
      const auto plan = Json::parse(app_.context().services().call<msgs::Empty, msgs::String>("planned_nodes", {}).data).value_or(Json());
      const auto& endpoints = plan["endpoints"].as_array();
      const auto has = [&](const char* node, const char* topic, bool publisher) {
        return std::any_of(endpoints.begin(), endpoints.end(), [&](const Json& e) { return e["node"].as_string() == node && e["topic"].as_string() == topic && e["publisher"].as_bool() == publisher; });
      };
      return has("icp_odometry", "odom", true) && has("cartographer_node", "slam_status", true) && has("icp_odometry", "camera/depth/color/points", false);
    } catch (const std::exception&) {
      return false;
    }
  }
  bool save(const std::string& name) {
    srf_map::SaveMapRequest request;
    request.map_url = name;
    return app_.context().services().call<srf_map::SaveMapRequest, srf_map::SaveMapResponse>("map_catalog/save_map", request).result;
  }
  std::string map_mesh() {  // 저장 뒤 면을 만든 결과 (cartographer 의 진단)
    std::lock_guard<std::mutex> lock(mutex_);
    return mesh_;
  }
  Json fps() {
    std::lock_guard<std::mutex> lock(mutex_);
    return fps_;
  }
  Json phone_align() {
    std::lock_guard<std::mutex> lock(mutex_);
    return phone_;
  }

 private:
  static Context::Options options(int port) {
    Context::Options o;
    o.network.name = "real_app_test";
    o.network.security = false;  // configs/real.yaml 과 같게
    o.network.add_server("127.0.0.1", static_cast<std::uint16_t>(port), "");
    return o;
  }
  void keep(const msgs::String& m, Json& to) {
    if (auto json = Json::parse(m.data)) {
      std::lock_guard<std::mutex> lock(mutex_);
      to = std::move(*json);
    }
  }
  std::mutex mutex_;
  Json now_ = Json::object(), fps_ = Json::object(), phone_ = Json::object();
  std::string mesh_;
  App app_;
  Subscription<msgs::String> session_, align_, rates_;
  Subscription<msgs::DiagnosticArray> diagnostics_;
};

void check_record(const std::filesystem::path& path, double seconds, double pressed, const std::string& encoding) {
  std::map<std::string, int> count;
  Json options;
  double offset = 0.0, last_imu = 0.0, late = 0.0, first_image = 0.0;
  std::string color;
  srf::bag::Reader reader(path.string());
  for (srf::bag::Message message; reader.next(message);) {
    ++count[message.channel->topic];
    const auto* codec = net::find_topic_type(message.channel->type);
    const auto decoded = codec ? codec->decode(message.data.data(), message.data.size()) : nullptr;
    if (!decoded) continue;
    if (message.channel->topic == rgbd_slam::ENGINE_OPTIONS_TOPIC) options = Json::parse(static_cast<const msgs::String*>(decoded.get())->data).value_or(Json());
    if (message.channel->topic == "camera/color/image_raw") color = static_cast<const msgs::Image*>(decoded.get())->encoding;
    if (first_image == 0.0 && message.channel->type == "sensor_msgs/Image") first_image = static_cast<const msgs::Image*>(decoded.get())->header.stamp;
    if (message.channel->topic == "imu/data") last_imu = static_cast<const msgs::Imu*>(decoded.get())->header.stamp, late = static_cast<double>(message.log_time) * 1e-9 - last_imu;
    if (message.channel->topic == "diagnostics")
      for (const auto& status : static_cast<const msgs::DiagnosticArray*>(decoded.get())->status)
        for (const auto& value : status.values)
          if (value.key == "clock_offset") offset = std::stod(value.value);
  }
  std::string counts;
  for (const auto& [topic, n] : count) counts += " " + topic + "=" + std::to_string(n);
  std::printf("  %s:%s\n", path.filename().c_str(), counts.c_str());
  const auto many = [&](const char* topic, double rate) { return count[topic] >= static_cast<int>(rate * seconds); };
  check(many("camera/depth/image_rect_raw", 15) && many("camera/color/image_raw", 15) && many("camera/depth/color/points", 10), "기록에 깊이 · 색 · 구름");
  check(many("tf", 5) && many("odom", 5) && count["tf_static"] > 0, "기록에 tf · tf_static · odom");
  check(color == encoding && options["color_encoding"].as_string() == encoding, "색은 " + encoding + " (설정에도 남는다)");
  check(first_image > pressed, "첫 영상은 시작을 누른 뒤에 찍은 것 (" + std::to_string(first_image - pressed) + " 초 뒤)");
  check(many("imu/data", 25) && std::abs(offset + kPhoneClock) < 0.1 && late >= 0.0 && late < 0.5, "기록에 폰의 IMU 와 시계 차이 (clock_offset " + std::to_string(offset) + ")");
  const auto lenses = rgbd_slam::calibration_from_json(options["camera_calibration"]);
  const auto truth = *rgbd_slam::FakeCamera().calibration();
  check(lenses && lenses->depth.fx == truth.depth.fx && lenses->color.cy == truth.color.cy && lenses->color_from_depth.t[0] == truth.color_from_depth.t[0], "기록에 렌즈 값 (비트까지 같다)");
  check(count["handheld/phone_align"] > 0, "기록에 폰의 각도 찾기");
  check(options["build"].as_string().find("srf-examples") != std::string::npos && options["configs"].is_object() && options["configs"].as_object().size() >= 5, "기록에 빌드 · 설정 전문");
}
}  // namespace

int main(int argc, char** argv) {
  check(rgbd_slam::engine_options_from_json(*Json::parse(R"({"concatenate_fixed_frame":""})")).merge_fixed_frame.empty(), "2026-12-24 전의 녹화: 옛 이름의 설정도 읽는다");
  const Args args(argc, argv);
  const double seconds = args.get("--seconds", 6.0);
  const int walks = args.get("--walks", 3), port = args.get("--port", 19431);
  std::string made = "/tmp/rgbd_slam_real_test_XXXXXX";
  std::filesystem::path records = args.get("--records", std::string());
  const bool keep = !records.empty();
  if (keep) std::filesystem::create_directories(records);
  else records = ::mkdtemp(made.data());
  sigset_t stop_signals;
  sigemptyset(&stop_signals);
  sigaddset(&stop_signals, SIGINT);
  sigaddset(&stop_signals, SIGTERM);
  pthread_sigmask(SIG_BLOCK, &stop_signals, nullptr);  // 앱이 sigtimedwait 로 받는다: 다른 스레드가 먼저 받으면 죽는다

  const auto app = [&](std::vector<std::string> more, rgbd_slam::FakeCamera& camera, const std::string& usbmuxd, const std::function<void(Viewer&)>& use) {
    std::vector<std::string> words{"rgbd_slam_real", "--config", args.get("--config", std::string(RGBD_SLAM_CONFIG)), "--port", std::to_string(port), "--records", records.string(), "--maps", records.string()};
    words.insert(words.end(), more.begin(), more.end());
    std::vector<char*> pointers;
    for (auto& word : words) pointers.push_back(word.data());
    int code = -1;
    std::thread running([&] { code = rgbd_slam::run_real(Args(static_cast<int>(pointers.size()), pointers.data()), camera, rgbd_slam::FakeCamera::kFps, usbmuxd); });
    {
      Viewer viewer(port);
      use(viewer);
    }
    ::kill(::getpid(), SIGTERM);
    running.join();
    check(code == 0, "앱이 깨끗이 꺼진다");
  };
  const auto recordings = [&] {
    std::vector<std::filesystem::path> files;
    for (const auto& entry : std::filesystem::directory_iterator(records))
      if (entry.path().extension() == ".mcap") files.push_back(entry.path());
    std::sort(files.begin(), files.end());
    return files;
  };
  const std::size_t before = recordings().size();
  std::vector<double> pressed;

  const std::string encoding = args.get("--color-encoding", std::string(rgbd_slam::kColorEncoding));
  const int quality = args.get("--jpeg-quality", rgbd_slam::kJpegQuality);
  rgbd_slam::FakeCamera camera(encoding == "jpeg" ? quality : 0);
  iphone_srf::simulator::FakeUsbmuxd usbmuxd([&camera](const auto& connection, int) { phone(camera, connection); });
  app({"--phone", "--label", "B", "--color-encoding", encoding, "--jpeg-quality", std::to_string(quality)}, camera, usbmuxd.path, [&](Viewer& viewer) {
    check(viewer.wait("idle", 20.0).find("[B]") != std::string::npos, "켜면 준비됐다고 한다 (설정 이름 B 와 함께)");
    // 시작 전에 고른 채우기는 다음 SLAM 들에 먹힌다 (설정 파일: 3D full · 2D surface)
    const auto chosen = [&](const std::string& fill_3d, const std::string& fill_2d) {
      return viewer.get("cartographer_node", "fill_holes_3d") == fill_3d && viewer.get("cartographer_node", "fill_holes_2d") == fill_2d && viewer.get("cartographer_node", "fill_holes_3d_initial") == "full" &&
             viewer.get("cartographer_node", "fill_holes_2d_initial") == "surface";
    };
    check(viewer.planned() && chosen("full", "surface"), "시작 전: 띄울 SLAM 노드의 값이 보인다");
    check(viewer.set("cartographer_node", "fill_holes_2d", "none").empty() && chosen("full", "none"), "시작 전: 2D 채우기를 끈다");
    check(viewer.set("cartographer_node", "fill_holes_3d", "0.15").empty() && viewer.set("cartographer_node", "fill_holes_2d", "surface").empty() && chosen("0.15", "surface"), "시작 전: 채우기를 고른다");
    check(!viewer.set("cartographer_node", "fill_holes_3d", "none").empty() && !viewer.set("cartographer_node", "mode", "mapping").empty() && chosen("0.15", "surface"), "시작 전: 못 쓰는 값과 다른 파라미터는 거절");
    std::this_thread::sleep_for(std::chrono::duration<double>(args.get("--hold", 0.0)));
    // 화면이 묻는 동안 판을 갈아도 (시작 · 끝) 죽지 않는다
    std::atomic<bool> asked_enough{false};
    std::thread asking([&] {
      while (!asked_enough) try {
          (void)viewer.get("cartographer_node", "fill_holes_3d");
        } catch (const std::exception&) {  // 판을 가는 동안은 끊겨 있다
        }
    });
    for (int walk = 1; walk <= walks; ++walk) {
      const std::string name = "걷기 " + std::to_string(walk) + ": ";
      pressed.push_back(std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count());
      check(viewer.press("start") && !viewer.wait("running", 20.0).empty(), name + "시작");
      check(!viewer.planned() && chosen("0.15", "surface"), name + "고른 채우기로 돈다 (설정 파일 값은 그대로 적혀 있다)");
      if (walk == 1) camera.swing();
      std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
      const Json fps = viewer.fps();
      std::printf("  %s\n", fps.dump().c_str());
      check(fps["icp"].as_double() > 0.0 && fps["phone"].as_double() > 0.0 && fps["record_mb"].as_double() > 0.0 && fps["record_dropped"].as_int(-1) == 0, name + "ICP · 폰 · 기록이 흐르고 버림 0");
      if (walk == 1) {
        Json found = viewer.phone_align();
        for (int i = 0; i < 700 && found["state"].as_string() == "turning"; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100)), found = viewer.phone_align();
        std::printf("  %s\n", found.dump().c_str());
        const auto& q = found["base_from_phone"];
        const msgs::Quaternion answer{q["x"].as_double(), q["y"].as_double(), q["z"].as_double(), q["w"].as_double()};
        const double off = rgbd_slam::align::angle_between(math::multiply(math::from_rpy(0.0, rgbd_slam::FakeCamera::kPitch, 0.0), rgbd_slam::FakeCamera::phone_mount()), answer) * rgbd_slam::align::kDeg;
        check(found["state"].as_string() == "found" && off < 3.0, name + "폰이 묶인 각도를 찾는다: " + found["text"].as_string() + " · 참값에서 " + std::to_string(off) + "°");
        if (fps["phone_gyro"].as_bool()) {  // 각도를 찾은 뒤에는 icp_odometry 가 정말 쓴다 (PC 가 바빠 구름이 밀려도)
          Json rates = viewer.fps();
          for (int i = 0; i < 100 && !rates["phone_used"].as_bool(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100)), rates = viewer.fps();
          check(rates["phone_used"].as_bool(), name + "각도를 찾은 뒤 자이로를 쓴다: " + rates.dump());
        }
      }
      if (walk == 2) {
        camera.plug(false);
        check(!viewer.wait("error", 10.0).empty(), name + "카메라가 빠지면 알린다");
        camera.plug(true);
        check(viewer.wait("running", 15.0).find("다시 온다") != std::string::npos, name + "다시 꽂으면 이어진다");
      }
      if (walk == 1) {
        const auto folder = records / "chosen_fill";
        check(viewer.save("chosen_fill"), name + "지도 저장");
        std::string line, fill;
        for (int i = 0; i < 600 && fill.empty(); ++i) {  // 면은 저장 뒤에 뒤에서 만든다
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
          std::ifstream ply(folder / "surface.ply", std::ios::binary);
          while (std::getline(ply, line) && line != "end_header")
            if (line.starts_with("comment srf_fill_holes ")) fill = line.substr(23);
        }
        check(fill == "0.15", name + "저장한 3D 면은 고른 대로 채웠다 (" + folder.string() + ": '" + fill + "')");
        std::string said = viewer.map_mesh();
        for (int i = 0; i < 100 && said.find("2D 의 모름") == std::string::npos; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100)), said = viewer.map_mesh();
        check(said.find("2D 의 모름") != std::string::npos, name + "2D 지도의 모름도 고른 대로 3D 면으로 정했다 (" + said + ")");
      }
      const std::string text = viewer.press("stop") ? viewer.wait("stopped", 10.0) : "";
      check(text.find("버림 0") != std::string::npos, name + "끝 (" + text + ")");
    }
    asked_enough = true;
    asking.join();
  });
  const auto files = recordings();
  check(files.size() == before + static_cast<std::size_t>(walks) && files.back().stem().string().ends_with("-B"), "걷기마다 기록 하나, 이름 끝은 -B");
  for (std::size_t i = before; i < files.size(); ++i) check_record(files[i], seconds, pressed.at(i - before), encoding);

  if (!files.empty())
    app({"--replay", files.back().string(), "--splats", (std::filesystem::path(args.get("--config", std::string(RGBD_SLAM_CONFIG))).parent_path() / "gaussian_splatting_real.yaml").string()}, camera, "", [&](Viewer& viewer) {
      const std::string text = viewer.wait("stopped", 300.0);  // PC 가 바쁘면 걷기보다 몇 배 느리다
      int made_clouds = 0, compared = 0, same = 0;
      const auto at = text.find("원본에서");
      if (at != std::string::npos) std::sscanf(text.c_str() + at, "원본에서 만든 구름 %d 장, 기록된 %d 장 가운데 똑같은 것 %d", &made_clouds, &compared, &same);
      check(made_clouds >= compared && compared > 0 && same * 10 >= compared * 9, "원본에서 다시 만든 구름 = 기록된 구름 (" + text + ")");
      check(viewer.save("replayed") && std::filesystem::exists(records / "replayed" / "map.yaml"), "다시 돌린 지도도 --maps 의 폴더에 저장한다");
      bool gpu = false;
#ifdef SRF_ENGINE_HAS_OPENCL
      std::string why;
      gpu = srf_engine::compute::select_opencl_device("auto", why).has_value();
#endif
      if (encoding == "rgb8" && gpu) {  // 스플랫은 rgb8 만, GPU 로만 배운다
        const auto splats = records / "replayed" / "splats.ply";
        for (int i = 0; i < 1800 && !std::filesystem::exists(splats); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100));  // 면이 들어간 뒤에 뒤에서 적는다
        check(std::filesystem::exists(splats), "--splats: 지도를 저장하면 splats.ply 도 생긴다");
      }
    });
  if (!keep) std::filesystem::remove_all(records);
  std::printf("%s: %d\n", failures == 0 ? "PASS" : "FAILED", failures);
  return failures == 0 ? 0 : 1;
}
