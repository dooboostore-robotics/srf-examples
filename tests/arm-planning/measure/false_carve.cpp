// 먼 가짜 깊이가 가까운 진짜 물체를 3D 지도에서 깎는 빈도 — 실물 D435 녹화를 재구성과 같은 식 (TsdfMap, 0.2 s 마다 한 장) 으로 쌓으며 센다. 자세는 녹화에 담긴 odom TF.
//   arm_planning_false_carve --bag FILE.mcap [--fixed odom] [--camera-still] [--period 0.2] [--from S] [--to S]
//     --camera-still: TF 없이 카메라가 가만히 있다고 본다 (정지 녹화)
//
// 잴 것 — 돌려 보기 전에 정했다 (2026-12-23), 결과를 보고 바꾸지 않는다:
//   굳은 표면 칸 = 가중치 3 이상 · 거리가 0 에서 1 칸 안. 카메라에서의 거리로 묶어 센다.
//   꿰뚫림 = 그 칸 방향의 측정이 칸보다 truncation + 3σ 넘게 멀다. 먼 측정이 따로 떨어진 작은 덩어리 (방향 격자에서 40 칸 이하) 면 "덩어리", 넓은 면이면 "면" (자세 오차 · 움직인 물체 · 모서리).
//   깎임 = 그 장 뒤에 그 칸이 없어지거나 거리가 2 칸 넘게 빈 쪽으로 간 것. 되살아남 = 깎인 뒤 2 s 안에 다시 표면이 된 것 (정말 있던 물체라는 증거)
//   첫 결과를 보고 더한 것 (위는 그대로): 부호 = 물체 쪽 (거리 < 0) 이던 칸이 그 장 뒤에 빈 쪽이 된 것 — 거리장은 부호로 물체를 가른다. 깎임 (2 칸) 은 가중치가 차 있으면 한 장으로는 안 난다
//   실수: "깎임" 은 한 장으로는 나올 수 없는 기준이었다 (가중치 3 · 1 칸에서 2 칸을 넘으려면 한 장에 1.4 cm 넘게 움직여야 하는데 많아야 0.75 cm) — 늘 0 이고 아무것도 말해 주지 않는다.
//     그래서 곧장 견준다: 같은 녹화를 덩어리 (40 칸 이하) 를 뺀 것과 그대로, 지도 둘로 쌓아 1 s 마다 —
//     사라짐 = 뺀 지도의 굳은 물체 칸 (가중치 3 이상, 표면에서 2 칸 안) 둘레 1 칸에 그대로 쌓은 지도의 물체 칸이 없다, 헛것 = 그대로 쌓은 지도의 물체 칸 둘레 2 칸에 뺀 지도의 물체 칸이 없다
// 손에 든 녹화는 대개 1 m 밖을 본다: 손목 카메라가 겪을 가까운 거리에서는 이 값이 하한이다.
#include <cstdio>
#include <deque>
#include <optional>
#include <unordered_map>
#include <unordered_set>

#include "srf/bag/mcap.hpp"
#include "srf_engine/cloud_io.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/net/topic_codec.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_point_cloud_reconstruction/surface_mesher.hpp"
#include "srf_point_cloud_reconstruction/tsdf_map.hpp"
#include "srf_tf/buffer.hpp"

namespace {
namespace recon = srf_point_cloud_reconstruction;
namespace msgs = srf_engine::msgs;
constexpr std::array<double, 7> kEdges{0.0, 0.3, 0.5, 0.8, 1.2, 2.0, 3.0};

struct Bin {
  std::uint64_t cells = 0, hole = 0, through_blob = 0, through_face = 0, carved_blob = 0, carved_face = 0, carved_other = 0, solid = 0, flip_blob = 0, flip_face = 0, back_blob = 0, back_face = 0;
};
struct Carved {
  double time;
  std::size_t bin;
  bool blob;
};
std::uint64_t key_of(int x, int y, int z) { return (static_cast<std::uint64_t>(x + (1 << 20)) << 42) | (static_cast<std::uint64_t>(y + (1 << 20)) << 21) | static_cast<std::uint64_t>(z + (1 << 20)); }

// 방향 격자의 이어진 덩어리 크기 (이웃 칸의 거리 차가 5 % + 2 cm 안이면 같은 덩어리)
std::vector<int> blob_sizes(const recon::TsdfView& view) {
  const auto range = [&](int at) { const auto& p = view.points[static_cast<std::size_t>(at)]; return p[2] > 0.0F ? std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]) : 0.0F; };
  std::vector<int> size(view.points.size(), 0), group;
  for (int from = 0; from < static_cast<int>(size.size()); ++from) {
    if (size[static_cast<std::size_t>(from)] != 0 || range(from) <= 0.0F) continue;
    group.assign(1, from), size[static_cast<std::size_t>(from)] = -1;
    for (std::size_t i = 0; i < group.size(); ++i) {
      const int at = group[i], c = at % view.cols, r = at / view.cols;
      for (const auto& [dc, dr] : {std::pair{1, 0}, {-1, 0}, {0, 1}, {0, -1}}) {
        if (c + dc < 0 || r + dr < 0 || c + dc >= view.cols || r + dr >= view.rows) continue;
        const int to = at + dc + dr * view.cols;
        if (size[static_cast<std::size_t>(to)] != 0 || range(to) <= 0.0F || std::abs(range(to) - range(at)) > 0.05F * range(at) + 0.02F) continue;
        size[static_cast<std::size_t>(to)] = -1, group.push_back(to);
      }
    }
    for (const int at : group) size[static_cast<std::size_t>(at)] = static_cast<int>(group.size());
  }
  return size;
}
}  // namespace

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv);
  const std::string bag = args.get("--bag", std::string()), fixed = args.get("--fixed", std::string("odom"));
  if (bag.empty()) return std::fprintf(stderr, "usage: arm_planning_false_carve --bag FILE.mcap [--fixed odom] [--camera-still] [--period 0.2] [--from S] [--to S]\n"), 2;
  const bool still = args.flag("--camera-still");
  const double period = args.get("--period", 0.2), from = args.get("--from", 0.0), to = args.get("--to", 1e9);
  recon::TsdfOptions options;
  options.clear_range = 8.0;  // 먼 측정도 그 앞을 비운다
  options.device = "cpu";
  recon::TsdfMap map(options), clean(options);  // clean: 작은 덩어리를 뺀 것
  struct Versus { std::uint64_t solid = 0, missing = 0, all = 0, phantom = 0; };
  std::array<Versus, kEdges.size() - 1> versus{};
  srf_tf::Buffer tf(30.0);
  std::array<Bin, kEdges.size() - 1> bins{};
  std::unordered_map<std::uint64_t, Carved> carved;
  int frames = 0, frames_with_blob = 0, frames_lost = 0;
  double last = -1.0, first = -1.0;

  const auto process = [&](const msgs::PointCloud2& cloud, const msgs::Transform& pose) {
    const double now = cloud.header.stamp;
    std::vector<std::array<float, 3>> points;
    std::vector<std::array<std::uint8_t, 3>> colors;
    if (!srf_engine::read_cloud(cloud, points, colors)) return;
    const auto view = map.view(points, colors);
    if (view.points.empty()) return;
    const auto sizes = blob_sizes(view);
    const auto camera_from_map = srf_engine::math::inverse(pose);
    struct Watch { std::array<int, 3> cell; std::size_t bin; int through; bool solid; };  // through: 0 아님 · 1 덩어리 · 2 면
    std::vector<Watch> watched;
    std::vector<recon::TsdfMap::Block> near;
    const double block = options.voxel_size * 8;
    for (const auto& b : map.changed_since(0))
      if (std::hypot((b[0] + 0.5) * block - pose.translation.x, (b[1] + 0.5) * block - pose.translation.y, (b[2] + 0.5) * block - pose.translation.z) < kEdges.back() + block) near.push_back(b);
    const auto before = map.voxels(near);
    for (std::size_t b = 0; b < before.blocks.size(); ++b)
      for (int k = 0; k < 512; ++k) {
        const float* v = &before.data[(b * 512 + static_cast<std::size_t>(k)) * recon::TsdfVoxels::kFloats];
        if (v[1] < 3.0F || std::abs(v[0]) > options.voxel_size) continue;
        const std::array<int, 3> cell{before.blocks[b][0] * 8 + (k & 7), before.blocks[b][1] * 8 + ((k >> 3) & 7), before.blocks[b][2] * 8 + (k >> 6)};
        const auto p = srf_engine::math::apply(camera_from_map, msgs::Vector3{(cell[0] + 0.5) * options.voxel_size, (cell[1] + 0.5) * options.voxel_size, (cell[2] + 0.5) * options.voxel_size});
        if (p.z < 0.05) continue;
        const int col = static_cast<int>(std::floor((p.x / p.z - view.u0) / view.step)), row = static_cast<int>(std::floor((p.y / p.z - view.v0) / view.step));
        if (col < 1 || row < 1 || col + 1 >= view.cols || row + 1 >= view.rows) continue;
        const double distance = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
        if (distance >= kEdges.back()) continue;
        std::size_t bin = 0;
        while (distance >= kEdges[bin + 1]) ++bin;
        ++bins[bin].cells;
        // TSDF 와 같은 문턱: 3x3 에서 가장 가까운 측정, 다섯 칸은 차 있어야
        float nearest = 1e9F;
        int seen = 0, own = 0;
        for (int r = row - 1; r <= row + 1; ++r)
          for (int c = col - 1; c <= col + 1; ++c) {
            const int at = r * view.cols + c;
            const auto& q = view.points[static_cast<std::size_t>(at)];
            if (q[2] <= 0.0F) continue;
            ++seen;
            if (const float d = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]); d < nearest) nearest = d, own = at;
          }
        Watch w{cell, bin, 0, v[0] < 0.0F};
        bins[bin].solid += w.solid;
        if (seen < 5) ++bins[bin].hole;
        else if (nearest - distance > options.truncation + 3.0 * options.depth_noise * nearest * nearest) {
          w.through = sizes[static_cast<std::size_t>(own)] <= 40 ? 1 : 2;
          ++(w.through == 1 ? bins[bin].through_blob : bins[bin].through_face);
        }
        watched.push_back(w);
      }
    map.integrate(view, pose, now);
    const auto after = map.voxels(near);
    const auto value = [&](const std::array<int, 3>& c) { return after.at(c[0], c[1], c[2]); };
    bool lost_any = false, blob_any = false;
    for (const auto& w : watched) {
      blob_any = blob_any || w.through == 1;
      const float* v = value(w.cell);
      if (w.solid && w.through != 0 && (v == nullptr || v[0] >= 0.0F)) ++(w.through == 1 ? bins[w.bin].flip_blob : bins[w.bin].flip_face);
      if (v != nullptr && v[0] <= 2.0F * static_cast<float>(options.voxel_size)) continue;
      auto& bin = bins[w.bin];
      ++(w.through == 1 ? bin.carved_blob : w.through == 2 ? bin.carved_face : bin.carved_other);
      if (w.through != 0) carved[key_of(w.cell[0], w.cell[1], w.cell[2])] = {now, w.bin, w.through == 1};
      lost_any = lost_any || w.through == 1;
    }
    for (auto it = carved.begin(); it != carved.end();) {  // 되살아났나
      const auto& [time, bin, blob] = it->second;
      const std::array<int, 3> c{static_cast<int>(it->first >> 42) - (1 << 20), static_cast<int>((it->first >> 21) & ((1U << 21) - 1)) - (1 << 20), static_cast<int>(it->first & ((1U << 21) - 1)) - (1 << 20)};
      const float* v = value(c);
      const bool back = time < now && v != nullptr && std::abs(v[0]) <= options.voxel_size;
      if (back) ++(blob ? bins[bin].back_blob : bins[bin].back_face);
      it = back || now - time > 2.0 ? carved.erase(it) : std::next(it);
    }
    auto filtered = view;
    for (std::size_t i = 0; i < sizes.size(); ++i)
      if (sizes[i] <= 40) filtered.points[i] = {0.0F, 0.0F, 0.0F};
    clean.integrate(filtered, pose, now);
    if (frames % 5 == 4) {
      const auto blocks_near = [&](const recon::TsdfMap& m, double reach) {
        std::vector<recon::TsdfMap::Block> out;
        for (const auto& b : m.changed_since(0))
          if (std::hypot((b[0] + 0.5) * block - pose.translation.x, (b[1] + 0.5) * block - pose.translation.y, (b[2] + 0.5) * block - pose.translation.z) < reach) out.push_back(b);
        return m.voxels(out);
      };
      const auto a = blocks_near(map, kEdges.back() + 3 * block), c = blocks_near(clean, kEdges.back() + 3 * block);
      const auto solid_near = [](const recon::TsdfVoxels& m, const std::array<int, 3>& at, int reach) {
        for (int z = -reach; z <= reach; ++z)
          for (int y = -reach; y <= reach; ++y)
            for (int x = -reach; x <= reach; ++x)
              if (const float* v = m.at(at[0] + x, at[1] + y, at[2] + z); v != nullptr && v[0] < 0.0F) return true;
        return false;
      };
      const auto each_solid = [&](const recon::TsdfVoxels& m, float weight, const auto& f) {
        for (std::size_t b = 0; b < m.blocks.size(); ++b)
          for (int k = 0; k < 512; ++k) {
            const float* v = &m.data[(b * 512 + static_cast<std::size_t>(k)) * recon::TsdfVoxels::kFloats];
            if (v[1] < weight || v[0] >= 0.0F || v[0] < -2.0F * static_cast<float>(options.voxel_size)) continue;
            const std::array<int, 3> cell{m.blocks[b][0] * 8 + (k & 7), m.blocks[b][1] * 8 + ((k >> 3) & 7), m.blocks[b][2] * 8 + (k >> 6)};
            const double d = std::hypot((cell[0] + 0.5) * options.voxel_size - pose.translation.x, (cell[1] + 0.5) * options.voxel_size - pose.translation.y, (cell[2] + 0.5) * options.voxel_size - pose.translation.z);
            if (d >= kEdges.back()) continue;
            std::size_t bin = 0;
            while (d >= kEdges[bin + 1]) ++bin;
            f(cell, versus[bin]);
          }
      };
      each_solid(c, 3.0F, [&](const std::array<int, 3>& cell, Versus& v) { ++v.solid, v.missing += !solid_near(a, cell, 1); });
      each_solid(a, static_cast<float>(options.min_weight), [&](const std::array<int, 3>& cell, Versus& v) { ++v.all, v.phantom += !solid_near(c, cell, 2); });
    }
    ++frames, frames_with_blob += blob_any, frames_lost += lost_any;
  };

  srf::bag::Reader reader(bag);
  srf::bag::Message message;
  std::deque<msgs::PointCloud2> waiting;  // 자세 (TF) 가 올 때까지
  int no_pose = 0;
  while (reader.next(message)) {
    const auto& channel = *message.channel;
    const bool is_tf = channel.topic == "tf" || channel.topic == "tf_static", is_cloud = channel.topic == "camera/depth/color/points";
    if (!is_tf && !is_cloud) continue;
    const double t = static_cast<double>(message.log_time) * 1e-9;
    if (first < 0.0) first = t;
    if (t - first > to) break;
    if (is_cloud && (t - first < from || (last >= 0.0 && t - last < period - 0.005))) continue;
    const auto* codec = srf_engine::net::find_topic_type(channel.type);
    const auto decoded = codec == nullptr ? nullptr : codec->decode(message.data.data(), message.data.size());
    if (!decoded) continue;
    if (is_tf) {
      for (const auto& s : static_cast<const msgs::TFMessage*>(decoded.get())->transforms) tf.set_transform(s, channel.topic == "tf_static");
    } else {
      last = t, waiting.push_back(*static_cast<const msgs::PointCloud2*>(decoded.get()));
    }
    while (!waiting.empty()) {
      const auto& cloud = waiting.front();
      std::optional<msgs::Transform> pose;
      if (still) pose = msgs::Transform{};
      else if (tf.can_transform(fixed, cloud.header.frame_id, cloud.header.stamp)) pose = tf.lookup_transform(fixed, cloud.header.frame_id, cloud.header.stamp).transform;
      if (pose) process(cloud, *pose);
      else if (t - cloud.header.stamp < 1.0) break;  // 아직 올 수 있다
      else ++no_pose;
      waiting.pop_front();
    }
  }
  std::printf("%s: %d 장 (자세 없음 %d), 덩어리에 꿰뚫린 장 %d, 덩어리에 깎인 장 %d\n", bag.substr(bag.rfind('/') + 1).c_str(), frames, no_pose, frames_with_blob, frames_lost);
  std::printf("  %-10s %12s | 구멍 %% | 꿰뚫림 ppm: 덩어리     면 | 깎임 ppm: 덩어리     면   그밖 | 되살아남 %%: 덩어리   면 | 부호 ppm: 덩어리     면 | 덩어리 탓: 사라짐 %%  헛것 %%\n", "거리 m", "굳은 칸 x 장");
  for (std::size_t b = 0; b < bins.size(); ++b) {
    const auto& x = bins[b];
    if (x.cells == 0) continue;
    const double n = static_cast<double>(x.cells);
    const auto ppm = [&](std::uint64_t a) { return 1e6 * static_cast<double>(a) / n; };
    const auto percent = [](std::uint64_t a, std::uint64_t total) { return total > 0 ? 100.0 * static_cast<double>(a) / static_cast<double>(total) : 0.0; };
    const auto& pair = versus[b];
    std::printf("  %.1f - %.1f  %12llu | %5.1f  | %16.1f %8.0f | %14.1f %8.0f %6.0f | %14.0f %6.0f | %14.1f %8.0f | %8.3f  %6.3f\n", kEdges[b], kEdges[b + 1], static_cast<unsigned long long>(x.cells), 100.0 * static_cast<double>(x.hole) / n, ppm(x.through_blob), ppm(x.through_face),
                ppm(x.carved_blob), ppm(x.carved_face), ppm(x.carved_other), percent(x.back_blob, x.carved_blob), percent(x.back_face, x.carved_face), x.solid > 0 ? 1e6 * static_cast<double>(x.flip_blob) / static_cast<double>(x.solid) : 0.0, x.solid > 0 ? 1e6 * static_cast<double>(x.flip_face) / static_cast<double>(x.solid) : 0.0, percent(pair.missing, pair.solid), percent(pair.phantom, pair.all));
  }
}
