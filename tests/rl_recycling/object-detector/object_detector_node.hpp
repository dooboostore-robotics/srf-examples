#pragma once

#include <atomic>
#include <chrono>
#include <deque>
#include <map>
#include <set>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "nodes/camera/detect_ignore.hpp"  // 거르기 · 그리퍼 · 트랙 · depth 기하는 엔진 (미션) 과 같이 쓴다
#include "nodes/camera/gripper_mask.hpp"
#include "object_marks.hpp"
#include "perception.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/http.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

// 물체 검출 노드: 손목 RealSense 영상을 검출기 서버 (tools/detect_server.py, pa200) 에 보내고 결과를 낸다.
//   YOLO 는 켜져 있거나 (아래 watch · set_watch) 화면 (3 m 안) 에 형태 마커가 있을 때 부른다 — 형태 마커의 종류는 YOLO 표: 한 번이라도 걸리면 그 종류, 여러 번이면 가장 많이 나온 것
//   service object_detector/watch (Trigger): 검출 보기 켜기/끄기 토글 (viz 분리수거 탭)
//           object_detector/set_watch (SetBool): 켜기/끄기를 정해서 (mission)
//   topic   object_detector/seen (String JSON): 영상마다
//             {"camera": "realsense", "stamp", "objects": [{"category","label","bbox":[x0,y0,x1,y1] (0~1000),
//              "angle" (화면 속 긴 축, 도 — 기울기), "angle_confidence", "locked"?,
//              "base": [x,y,z] (base_link m, RealSense 깊이로), "axis_yaw" (바닥 위 긴 축, 도), "elongation", "size": [w,h] m,
//              "tags": [{"id","bbox"}], "gripper": [u,v] (그리퍼 끝이 비친 자리, RealSense),
//           object_detector/status (String JSON, 래치): {"watching", "error", "detect_url", "rate": {"realsense"} 장/s, "round_ms": {…} 검출기 왕복, "last": {"realsense": {"at" epoch ms, "ms", "body" 응답 원문}} 마지막 요청,
//                    "stats": {"realsense": {"requests", "responses", "mean_ms", "sent_kb"}} 켜진 뒤 누계,
//                    "server": 검출기 서버 /health (노드가 3 s 마다 — nodes/server_health.hpp)}
//   topic   object_detector/tracks (String JSON, 래치): 트랙 전부 (detector::tracks_json — 기억 마커는 state "memory") — 바뀌면 (0.2 s 에 한 번까지) · 기억 넣고 뺄 때
//   service object_detector/remember (String JSON {"name", "x", "y", "yaw"?, "category"?}): 기억 마커 (memory_<name>) 넣기 · 고치기 → {"ok", "memory": [...]}
//           object_detector/forget (String JSON {"name"}): 기억 마커 지우기 → {"ok", "memory": [...]}  — 미션 "기억" 스킬이 부른다
//   service object_detector/model (String JSON {"name"}): 쓸 검출기 모델을 고른다 → 검출 요청이 POST <서버>/detect/<name> — viz 분리수거 탭
//           (서버에 기본 모델이 없다: detect_url 이 /detect/<모델> 로 끝나야 검출된다. status "model" 이 지금 고른 것)
//           camera/fov (String JSON, 래치): 카메라 화각 (viz 가 부채꼴·사각뿔로 그린다)
//   지도 마커: 물품 (item_<종류>_<번호>) · 박스 (box_<번호>) 를 map_marker 에 바로 올린다 (휘발성, kind=dynamic, owner=object_detector).
//           마커 = 트랙: 다시 보이면 자리 평균, 후보 → 확정 → 유지, 보일 자리에서 depth 로 빈 자리이거나 오래 못 보면 지운다 (object_marks.hpp).
//           seen 의 물체마다 "track": {"id", "state" (tentative|confirmed|coasting), "confidence"} — 마커 속성 track · state · confidence 도. 회수통 구역 안 · 몸 위 · 그리퍼 둘레는 뺀다
//   형태 마커 (늘 켜져 있다): 3D 재구성 (srf-point-cloud-reconstruction 의 objects_topic) 의 바닥 위 물체를 마커 shape_<번호> (속성 pose · height · seen,
//           수명 3 s — 회마다 다시 올린다) 로. 장마다 바뀌는 재구성 물체에 오래 가는 번호를 붙인다. 검출기 서버를 쓰지 않는다
//   topic   object_detector/shapes (String JSON): 재구성이 새로 냈을 때 {"stamp", "gripper"?, "shapes": [{"base": [x,y,z] (base_link), "axis" (base_link yaw),
//             "elongation", "size": [바닥 긴 변, 짧은 변, 높이] m, "id" (마커 shape_<id>) | "rejected" (거른 까닭)}]}
//   lock on: set_lock(트랙 id) — 그 트랙 물체에 "locked" (미션 트래킹이 쥔 것 — viz LOCK)
namespace rl_recycling {

class ObjectDetectorNode final : public srf_engine::Node {
 public:
  struct Options {
    std::string detect_url = "http://127.0.0.1:8768/detect";  // 끝에 /<모델> (예: …/detect/sim_v3) — 없으면 viz 에서 고를 때까지 검출 안 됨
    double detect_timeout = 5.0;
    // 시뮬레이터가 실기에 맞추려고 쓴다 (실기는 0): 렌더 영상 + 가까운 검출기는 실기보다 빠르고 잘 본다
    double min_latency = 0.0;     // s — 영상을 맡은 뒤 이만큼 지나서야 답을 쓴다 (실기 WiFi 왕복)
    double item_drop_rate = 0.0;  // 물품 (can · pet · paper) 검출을 이 확률로 버린다
    double item_flip_rate = 0.0;  // 남은 물품 검출의 종류를 이 확률로 다른 물품 종류로 바꾼다
    std::string color_topic = "camera/color/image_raw";
    std::string depth_topic = "camera/depth/image_rect_raw";
    std::string camera_frame = "camera_color_optical_frame";
    std::string depth_frame = "camera_depth_optical_frame";  // D435 depth = 왼쪽 IR (RGB 에서 15 mm 옆)
    std::string objects_topic = "point_cloud_reconstruction/objects";  // 3D 재구성이 낸 바닥 위 물체 (MapMarkers) — 형태 마커의 재료
    // 거르기 (artifacts/rl_recycling/configs/detector/<real|sim>_realsense_ignore.json, detect_ignore.hpp) — 없으면 거르지 않는다 (마스크 덮임만 0.6)
    std::string ignore_path_realsense;
    std::string gripper_mask_path;  // 손목 RealSense 그리퍼 무시 영역 (gripper_mask.hpp) — 비면 거르지 않는다
    std::string urdf_path;          // 로봇 모델 — 몸 위에 쌓인 것을 거른다 (robot_body.hpp)
    double tag_size = 0.08;     // 회수통 AprilTag 검은 테두리 한 변 (m) — 검출기가 태그 자세를 푼다
    detector::CameraModel camera;
    detector::TrackRules track;  // 트랙 (지도 마커) 확정 · 삭제 규칙 (object_marks.hpp)
  };

  ObjectDetectorNode(srf_engine::Context& context, Options options);
  ~ObjectDetectorNode() override;

  ObjectDetectorNode(const ObjectDetectorNode&) = delete;
  ObjectDetectorNode& operator=(const ObjectDetectorNode&) = delete;

  void set_lock(std::optional<std::string> category);
  srf_engine::Json tracks();  // 지금 트랙 (지도 마커) 전부 — detector::tracks_json

 public:
  struct Panel {  // 창 오른쪽 패널 (viz 분리수거 탭과 같은 숫자)
    std::string detect_url, server, error;  // server: 검출 서버 상태 (/health 답 원문, 없으면 "")
    bool watching = false;
    double rate = 0.0, round_ms = 0.0, mean_ms = 0.0, sent_kb = 0.0;
    long requests = 0, responses = 0;
    std::string last_body;
  };
  Panel panel() {
    std::lock_guard<std::mutex> lock(mutex_);
    return {srf_engine::http::shown_url(options_.detect_url), server_, status_error_, watching_.load(), rate_rs_.shown_rate, rate_rs_.shown_ms,
            rate_rs_.responses ? rate_rs_.response_ms / static_cast<double>(rate_rs_.responses) : 0.0, rate_rs_.sent_bytes / 1024.0,
            rate_rs_.requests, rate_rs_.responses, rate_rs_.last_body};
  }
  // 쓸 검출기 모델을 고른다 → 요청이 POST <서버>/detect/<name>, model.json detector.model 에 남긴다 (object_detector/model 서비스와 창 콤보가 부른다)
  srf_engine::Json select_model(const std::string& name);
  // 창 오른쪽 패널: 마지막 컬러 영상 + 마지막 검출 (object_detector/seen JSON — bbox 0~1000)
  struct View {
    srf_engine::msgs::Image color;
    std::string seen;
  };
  View view() {
    std::lock_guard<std::mutex> lock(mutex_);
    return {color_, seen_json_};
  }
  // 형태 마커마다 창이 3D 상자 위에 적을 것: 종류 (YOLO 표, 아직 없으면 "") 와 크기 (scale = 바닥 긴 변 · 짧은 변 · 높이)
  struct ShapeLabel {
    srf_engine::msgs::Pose pose;
    srf_engine::msgs::Vector3 scale;
    std::string klass;
  };
  std::vector<ShapeLabel> shape_labels() {
    std::lock_guard<std::mutex> lock(shape_class_mutex_);
    std::vector<ShapeLabel> out;
    for (const auto& [name, at] : shape_at_) {
      const auto it = shape_class_.find(name);
      out.push_back({at.first, at.second, it != shape_class_.end() ? it->second : std::string()});
    }
    return out;
  }
  std::string detect_url() {  // 창 오른쪽 패널도 읽는다
    std::lock_guard<std::mutex> lock(mutex_);
    return options_.detect_url;  // object_detector/model 이 바꾼다
  }

 private:
  void set_watch(bool on);
  // 형태 마커: 3D 재구성 (objects_topic) 의 바닥 위 물체를 shape_<번호> 마커로 올린다 (휘발성, 늘) — 닫힐 때까지 도는 스레드
  void shape_loop();
  // kInFlight 개가 겹쳐 보낸다 (WiFi 왕복이 길어 하나씩이면 3~5 장/s) — 영상 시각의 TF 를 같이 잡으므로 답이 늦어도 3D 는 맞다
  void watch_loop();
  // 새 영상 하나를 검출기에 보내 낸다. 새 영상이 없으면 false
  bool look(std::string& error);
  void publish_status(std::optional<std::string> error);  // nullopt: 마지막 오류를 그대로 둔다
  using Sighting = detector::Sighting;
  // 트랙 (지도 마커) 갱신: objects (seen JSON) 에 "track" {id, state, confidence} 를 붙이고 map_marker 에 보낼 것을 낸다 (보내기는 seen 을 낸 뒤)
  struct MarkUpdate {
    srf_engine::msgs::MapMarkers upsert;
    std::vector<std::string> removed;
    std::string tracks;  // object_detector/tracks 로 낼 것 ("" = 이번엔 안 낸다)
  };
  MarkUpdate update_marks(const detector::Frame& frame, std::vector<Sighting> sightings, const std::vector<detector::Polygon>& ignore, std::vector<srf_engine::Json>& objects);
  struct Rate {
    int frames = 0;           // 지난 창에서 낸 장 수
    double round_ms = 0.0;    // 검출기 왕복 합 (ms)
    double shown_rate = 0.0, shown_ms = 0.0;
    double last_at_ms = 0.0, last_ms = 0.0;
    long requests = 0, responses = 0;  // 노드가 켜진 뒤 검출기에 보낸 요청 · 받은 응답 (http ok)
    double sent_bytes = 0.0;           //   보낸 요청 바이트 합
    double response_ms = 0.0;          // 받은 응답 왕복 합 (ms)
    std::string last_body;             // 마지막 응답 원문 (8 KB 까지, 실패면 오류) — viz 분리수거 탭  // 마지막 요청 시각 (벽시계 epoch ms) · 그 왕복 (ms) — viz 분리수거 탭
    std::chrono::steady_clock::time_point window = std::chrono::steady_clock::now();
    double claimed = 0.0;    // 이미 보낸 (누가 맡은) 영상 시각 — 같은 영상을 두 번 보내지 않는다
    double published = 0.0;  // 낸 영상 시각 — 늦게 온 옛 답은 버린다
  };
  // 6: 요청마다 새 TCP 연결 (srf_engine::http, Connection: close) 이라 pa200 까지 WiFi 왕복 ~120 ms 에 한 장 ~0.5 s — 3 개로는 RealSense 5.6 장/s 였다 (2026-12-08 실기)
  //   → 12: keep-alive 를 넣어도 장마다 WiFi 업로드 (40 KB) 가 0.3~0.5 s (연결 하나당 느리다, 2026-12-08 curl 로 확인) — 겹친 수만큼 장/s 가 는다 (3:5.6 → 6:10.9 → 6+keep-alive:13.8)
  static constexpr int kInFlight = 12;

  Options options_;
  srf_tf::Buffer tf_buffer_;
  std::unique_ptr<srf_tf::TransformListener> tf_listener_;
  srf_engine::Subscription<srf_engine::msgs::Image> color_subscription_;
  srf_engine::Subscription<srf_engine::msgs::Image> depth_subscription_;
  std::mutex mutex_;
  srf_engine::msgs::Image color_;
  std::deque<srf_engine::msgs::Image> depths_;  // 최근 depth 몇 장 — color 와 시각이 가장 가까운 것을 짝짓는다 (회전 중 최신 depth 를 짝지어 빈 바닥으로 봤다)
  bool color_seen_ = false, depth_seen_ = false;
  std::optional<std::string> lock_;
  detector::GripperMask gripper_mask_;
  std::vector<srf_engine::msgs::Point> footprint_;  // 로봇 몸 (robot_body.hpp)
  detector::DetectIgnore ignore_realsense_;  // ignore_path_realsense 에서 (클래스별 넓이 · 버림, 마스크 덮임)
  std::atomic<bool> watching_{false};       // 미션이 켰다 (set_watch)
  std::atomic<bool> shapes_in_view_{false};  // 화면 (3 m 안) 에 형태 마커가 있다 — 이때도 YOLO 를 부른다 (shape_loop 가 정한다)
  std::vector<std::thread> watchers_;
  std::thread shape_thread_;
  std::thread health_;                 // 3 s 마다 검출기 서버 /health → status "server"
  std::atomic<bool> closing_{false};
  std::string status_error_;           // mutex_
  std::string seen_json_;              // 마지막으로 낸 object_detector/seen (mutex_)
  std::string server_ = "null";        // 마지막 /health 결과 JSON (mutex_)
  std::string servers_ = "{}";         // 고를 수 있는 검출기 서버마다 /health (mutex_) — 실행 옵션의 서버 · 이 PC · 고른 서버
  std::string default_base_;           // 실행 옵션 (RL_RECYCLING_DETECT_URL) 의 서버
  Rate rate_rs_;  // mutex_ 로 지킨다
  std::mutex watch_mutex_;
  srf_engine::Subscription<srf_engine::msgs::MapMarkers> markers_subscription_;
  srf_engine::Subscription<srf_engine::msgs::MapMarkers> objects_subscription_;
  srf_engine::msgs::MapMarkers objects_;  // 재구성이 마지막으로 낸 물체 (mutex_)
  std::uint64_t objects_seq_ = 0;          // 받은 번 수 (mutex_)
  double lock_debug_at_ = -1e9;            // lock on 물체가 안 맞았을 때 남긴 마지막 로그 시각 (shape_loop 스레드만)
  srf_engine::Subscription<srf_engine::msgs::OccupancyGrid> map_subscription_;
  srf_engine::Subscription<srf_engine::msgs::String> lock_subscription_;  // object_detector/lock (String: 트랙 id, 빈 문자열 = 끔) — 미션 트래킹이 쥔 것
  std::optional<srf_engine::msgs::OccupancyGrid> map_;  // 지도 밖 · 벽 속 검출은 버린다 (mutex_)
  srf_engine::msgs::MapMarkers markers_;  // 회수통 구역 (mutex_)
  bool stale_checked_ = false;            // 처음 받은 map_markers 를 봤다 (mutex_)
  std::vector<std::string> stale_;        // 앞서 돌던 검출기가 남긴 마커 — health_ 스레드가 지운다 (mutex_)
  std::mutex marks_mutex_;
  std::mutex shape_class_mutex_;
  std::map<std::string, std::string> shape_class_;
  // YOLO 종류 표 (사용자 2026-12-14): 형태 마커에만 적는다 — 이 장의 형태 마커 가운데 (map) · 마커마다 종류별 표 (shape_class_mutex_)
  std::map<std::string, std::pair<srf_engine::msgs::Pose, srf_engine::msgs::Vector3>> shape_at_;  // 자리 · 긴 축 · (긴, 짧은, 높이)
  std::map<std::string, std::map<std::string, int>> shape_votes_;
  std::string shape_lock_;
  srf_engine::msgs::Pose shape_lock_at_;     // lock on 마커의 마지막 자리 · 긴 축 (map) — 지워지면 그 상자와 겹치는 (또는 15 cm 안) 새 마커가 이어받는다 (shape_class_mutex_)
  srf_engine::msgs::Vector3 shape_lock_size_;  // 그때 상자 크기 (긴 · 짧은 · 높이)            // lock on 한 형태 마커 이름 (미션이 다가가는 대상) — 진한 색 · locked 표시, 합쳐지면 넘겨받는다 (shape_class_mutex_)
  std::set<std::string> shape_reset_;  // 새로 잴 형태 마커 (미션이 건드려 움직였다) — 다음 장에서 모은 점을 비운다 (shape_class_mutex_)  // 형태 마커 이름 → 종류 (미션이 눈으로 확인해 적는다 — shape_class_mutex_)
  std::vector<detector::Mark> marks_;  // map_marker 에 올린 것과 같다 (검출 스레드들이 함께 고친다)
  int next_mark_id_ = 0;
  double tracks_at_ = -1e9;  // object_detector/tracks 를 마지막으로 낸 영상 시각 (marks_mutex_)
};

}  // namespace rl_recycling
