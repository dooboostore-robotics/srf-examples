// vla_pilot: 서버 요청 (multipart) · 답 (행동 묶음) · 앞 라이다 (학습 데이터와 같게)
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <mutex>
#include <thread>

#include "nodes/server_health.hpp"
#include "nodes/vla/vla_pilot_node.hpp"
#include "test_framework.hpp"
#include "srf_engine/action/action_client.hpp"

SRF_TEST(vla_reply_parse) {
  using namespace rl_recycling;
  std::string error;
  const auto ok = parse_vla_reply(R"({"actions": [[0.1, -0.2, 0, -1, 0.3, 0.7, 0.019, 0], [0, 0, 0, 0, 0, 0, 0, 1]], "ms": 300})", error);
  CHECK(ok.has_value());
  CHECK_EQ(2u, ok->size());
  CHECK_NEAR(-0.2, (*ok)[0][1], 1e-9);
  CHECK_NEAR(1.0, (*ok)[1][7], 1e-9);
  CHECK(!parse_vla_reply(R"({"error": "ValueError: state"})", error));
  CHECK_EQ(std::string("ValueError: state"), error);
  CHECK(!parse_vla_reply(R"({"actions": [[1, 2, 3]]})", error));
  CHECK(!parse_vla_reply("not json", error));
}

SRF_TEST(vla_request_parts) {
  using namespace rl_recycling;
  srf_engine::msgs::Image color, depth;
  color.encoding = "rgb8", color.width = 2, color.height = 1, color.data = {1, 2, 3, 4, 5, 6};
  depth.encoding = "16UC1", depth.width = 1, depth.height = 1, depth.data = {0x10, 0x27};
  const auto r = vla_request("pick up the can", std::vector<double>(13, 0.5), color, depth);
  CHECK(r.content_type.find("boundary=") != std::string::npos);
  for (const char* name : {"name=\"info\"", "name=\"realsense\"", "name=\"depth\"", "\"task\":\"pick up the can\"", "\"encoding\":\"16UC1\""})
    CHECK(r.body.find(name) != std::string::npos);
}

SRF_TEST(server_base_url) {
  CHECK_EQ(std::string("http://pa200.local:8766"), rl_recycling::server_base("http://pa200.local:8766/act"));
  CHECK_EQ(std::string("http://127.0.0.1:8768"), rl_recycling::server_base("http://127.0.0.1:8768"));
}

// 서버 주소에 열쇠가 있어도 상태 토픽에는 없다: 붙은 App 모두가 받고 녹화에도 남는다
SRF_TEST(vla_status_hides_the_secrets_of_the_address) {
  using srf_engine::msgs::String;
  const std::string url = "http://user:hunter2@127.0.0.1:9/act?key=K3Y";
  const auto hidden = [](const std::string& text) { return text.find("hunter2") == std::string::npos && text.find("K3Y") == std::string::npos; };
  const auto health = rl_recycling::server_health(url, 0.5);
  CHECK_EQ(std::string("http://127.0.0.1:9"), health["url"].as_string());
  CHECK(hidden(health.dump()));
  srf_engine::Context context;
  rl_recycling::VlaPilotNode pilot(context, "");
  std::mutex mutex;
  std::string running;
  bool clean = true;
  const auto status = context.topics().subscribe<String>("vla_pilot/status", [&](const String& text) {
    std::lock_guard<std::mutex> lock(mutex);
    clean = clean && hidden(text.data);
    if (text.data.find("\"running\"") != std::string::npos) running = text.data;
  }, srf_engine::QOS_LATCHED);
  srf_engine::ActionClient<String, String, String> client(context, "vla_pick");
  const auto goal = client.send_goal(String{R"({"url":")" + url + R"(","timeout_s":30})"});
  for (int i = 0; i < 100 && goal->result(0.05).status == srf_engine::GoalStatus::Accepted; ++i) {}
  std::lock_guard<std::mutex> lock(mutex);
  CHECK(running.find("http://127.0.0.1:9/act") != std::string::npos);  // 어느 서버인지는 보인다
  CHECK(clean);
}

// 주소의 ? 뒤 (여기서는 "a") 가 답의 낱말 안에 있어도 답은 온 그대로 읽힌다. 밖으로 나가는 글에서만 가린다
SRF_TEST(vla_reply_is_read_as_it_came_whatever_the_query_is) {
  using namespace srf_engine::msgs;
  const int door = socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in address{};
  address.sin_family = AF_INET, address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  socklen_t size = sizeof(address);
  CHECK(bind(door, reinterpret_cast<sockaddr*>(&address), size) == 0 && listen(door, 8) == 0 && getsockname(door, reinterpret_cast<sockaddr*>(&address), &size) == 0);
  std::string rows;
  for (int i = 0; i < 100; ++i) rows += std::string(i ? "," : "") + "[0,0,0,0,0,0,0,1]";  // 어느 칸을 봐도 "끝"
  const std::string body = R"({"asked":"/act?a","actions":[)" + rows + "]}";
  std::thread server([&] {
    for (int guest; (guest = accept(door, nullptr, nullptr)) >= 0; close(guest)) {
      const timeval wait{0, 200000};
      setsockopt(guest, SOL_SOCKET, SO_RCVTIMEO, &wait, sizeof(wait));
      std::string request;
      char part[4096];
      std::size_t head = std::string::npos, length = 0;
      for (ssize_t n; (head == std::string::npos || request.size() < head + 4 + length) && (n = recv(guest, part, sizeof(part), 0)) > 0;) {
        request.append(part, static_cast<std::size_t>(n));
        if (head == std::string::npos && (head = request.find("\r\n\r\n")) != std::string::npos)
          if (const auto at = request.find("Content-Length: "); at < head) length = std::stoul(request.substr(at + 16));
      }
      const std::string answer = "HTTP/1.1 200 OK\r\nContent-Length: " + std::to_string(body.size()) + "\r\nConnection: close\r\n\r\n" + body;
      (void)send(guest, answer.data(), answer.size(), MSG_NOSIGNAL);
    }
  });
  std::string result, shown;
  const auto folder = std::filesystem::temp_directory_path() / ("vla_reply_" + std::to_string(getpid()));  // 빈 configs: model.json 에 고른 모델이 있으면 그 경로로 묻는다
  {
    srf_engine::Context::Options options;
    options.artifacts_directory = folder.string();
    srf_engine::Context context(options);
    rl_recycling::VlaPilotNode pilot(context, "");
    std::mutex mutex;
    const auto status = context.topics().subscribe<String>("vla_pilot/status", [&](const String& text) {
      std::lock_guard<std::mutex> lock(mutex);
      if (const auto json = srf_engine::Json::parse(text.data); json && !(*json)["res_body"].as_string().empty()) shown = (*json)["res_body"].as_string();
    }, srf_engine::QOS_LATCHED);
    Image color, depth;
    color.encoding = "rgb8", color.width = 1, color.height = 1, color.data = {1, 2, 3};
    depth.encoding = "16UC1", depth.width = 1, depth.height = 1, depth.data = {0x10, 0x27};
    JointState joints;
    joints.name = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"}, joints.position = {0, 0, 0, 0, 0};
    srf_engine::ActionClient<String, String, String> client(context, "vla_pick");
    const auto goal = client.send_goal(String{R"({"url":"http://127.0.0.1:)" + std::to_string(ntohs(address.sin_port)) + R"(/act?a","timeout_s":20})"});
    for (int i = 0; i < 400; ++i) {
      context.topics().publish("camera/color/image_raw", color, srf_engine::QOS_SENSOR_DATA);
      context.topics().publish("camera/depth/image_rect_raw/process", depth, srf_engine::QOS_SENSOR_DATA);
      context.topics().publish("joint_states", joints);
      const auto answer = goal->result(0.05);
      if (answer.status == srf_engine::GoalStatus::Accepted) continue;
      result = std::any_cast<const String&>(answer.result).data;
      break;
    }
    const auto got = [&] {
      std::lock_guard<std::mutex> lock(mutex);
      return !shown.empty();
    };
    for (int i = 0; i < 100 && !got(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(50));
    std::lock_guard<std::mutex> lock(mutex);
    CHECK(result.find(R"("reason":"done")") != std::string::npos);
    CHECK(!shown.empty() && shown.find("?a") == std::string::npos);
  }
  std::filesystem::remove_all(folder);
  shutdown(door, SHUT_RDWR);
  server.join();
  close(door);
}

SRF_TEST(detect_model_is_the_name_without_the_query) {
  CHECK_EQ(std::string("sim_v3"), rl_recycling::detect_model("http://user:hunter2@127.0.0.1:8768/detect/sim_v3?key=K3Y"));
  CHECK_EQ(std::string("sim_v3"), rl_recycling::detect_model("http://127.0.0.1:8768/detect/sim_v3"));
  CHECK_EQ(std::string(), rl_recycling::detect_model("http://127.0.0.1:8768/detect?key=/detect/K3Y"));
}

SRF_TEST(vla_front_window) {
  srf_engine::msgs::LaserScan scan;
  scan.angle_min = -3.14159265358979323846, scan.angle_increment = 2.0 * 3.14159265358979323846 / 360.0;
  scan.ranges.assign(360, 5.0F);
  scan.ranges[180] = 0.4F;  // 앞 (0°)
  scan.ranges[180 + 30] = 0.2F;  // 30° — ±20° 밖
  CHECK_NEAR(0.4, rl_recycling::vla_front_m(scan), 1e-6);
  scan.ranges[180] = std::numeric_limits<float>::infinity();
  CHECK_NEAR(3.0, rl_recycling::vla_front_m(scan), 1e-6);  // 3 m 까지 (학습 데이터와 같게)
}

// 미션 없이 부른 VLA 집기도 정지 토픽 (팔 멈추기 · E-STOP) 에 스스로 끝난다
SRF_TEST(vla_pick_ends_at_the_stop_event) {
  using srf_engine::msgs::String;
  srf_engine::Context context;
  rl_recycling::VlaPilotNode pilot(context, "");
  srf_engine::Node viewer(context, "viewer");
  srf_engine::ActionClient<String, String, String> client(context, "vla_pick");
  const auto goal = client.send_goal(String{R"({"url":"http://127.0.0.1:9/act","timeout_s":30})"});  // 영상이 없어 3 s 는 기다리는 중이다
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  CHECK(goal->result(0.0).status == srf_engine::GoalStatus::Accepted);
  viewer.publish("trajectory_execution_event", String{"stop"});
  const auto end = goal->result(1.0);
  const auto* text = std::any_cast<String>(&end.result);
  CHECK(text != nullptr && text->data.find("\"reason\":\"cancel\"") != std::string::npos);
}
