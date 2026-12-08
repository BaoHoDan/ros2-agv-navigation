// Khám phá tự động môi trường mới (frontier exploration) cho AGV - C++ (v1.5).
//
//   Terminal 1 (trên Pi): ros2 launch agv_navigation explore.launch.py     # SLAM + Nav2, xe đứng yên chờ
//   Terminal 2 (trên Pi): ros2 run agv_nav_cpp explorer                    # gõ OK -> xe tự đi quét
//   Laptop Ubuntu       : rviz2 -d agv_explore.rviz                         # bản đồ hiện dần khi xe chạy
//
// Không cần bản đồ có sẵn hay điểm mốc: slam_toolbox lấy chỗ xe đứng lúc bật làm gốc bản đồ.
// Mỗi chu kỳ (replan_period): lấy /map, tìm FRONTIER = mép của vùng trống "đặc" (đã quét kín) giáp vùng chưa
// biết hoặc vùng chỉ có tia LiDAR lưa thưa. Gom cụm (mỗi cụm dài tối đa max_frontier_len), bỏ cụm ngắn hơn
// min_frontier_size. Từ chỗ xe loang (BFS) qua các ô trống đặc, đủ rộng cho thân xe (cách vật >= clearance), tới ô
// đầu tiên trong vòng approach_dist của mỗi cụm, cách xe >= min_goal_dist, thoáng >= goal_clearance (không có thì
// nhận ô thoáng >= goal_clearance_min, bị cộng điểm phạt) -> mục tiêu của cụm. Chọn cụm có
// (quãng đường - gain_weight x độ dài cụm) nhỏ nhất, gửi goal Nav2. Tới nơi -> chờ bản đồ cập nhật rồi chọn cụm khác;
// cụm đã quét xong giữa đường -> đổi mục tiêu; thất bại / không tiến -> bỏ qua chỗ đó.
// Hết cụm done_confirm lần liền -> quay về chỗ xuất phát -> lưu bản đồ (save_map) -> ghi ket_qua.md.
// Chưa tới được mục tiêu nào mà bản đồ còn nhỏ hơn min_known_area -> KHÔNG báo XONG mà báo CHƯA XONG kèm lý do.
//
// v1.5 (sửa lỗi xe thật 28/11: xe đứng yên, bản đồ chỉ có 1 lần quét hình nan quạt, explorer báo XONG sau 12 s):
//   - tia LiDAR mảnh không còn bị coi là frontier / đường đi (chỉ dùng ô trống có >= dense_min_neighbors ô trống quanh)
//   - cụm frontier dài bị cắt thành đoạn <= max_frontier_len (trước: cả nan quạt dính thành 1 cụm khổng lồ)
//   - ô quá gần xe chỉ bị bỏ qua, loang tiếp trong cùng cụm (trước: bỏ luôn cả cụm)
//   - nới goal_clearance có kiểm soát; done_confirm 5; kiểm tra min_known_area trước khi báo XONG
//
// An toàn: chỉ chạy khi người vận hành gõ lệnh + OK. nav_mode_gate vẫn quyết định có cho Nav2 lái không (App/PLC giữ
// quyền, odom reset, mất LiDAR/TF/bản đồ -> chặn, xe dừng). Ctrl+C: huỷ goal, đưa về 0x01, VẪN lưu phần bản đồ đã quét.
// /agv/nav_pause = true hoặc camera (nếu robot_main_controller bật nav_use_external_pause): tạm dừng, nhả ra chạy tiếp.

#include <fcntl.h>
#include <signal.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int8.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace fs = std::filesystem;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;
using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

static std::atomic<bool> g_stop{false};

// ------------------------------------------------------------------ tiện ích
static double now_s()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
static void sleep_s(double s) {std::this_thread::sleep_for(std::chrono::duration<double>(s));}
static double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
static std::string expand(const std::string & p)
{
  if (!p.empty() && p[0] == '~') {
    const char * h = std::getenv("HOME");
    return std::string(h ? h : "") + p.substr(1);
  }
  return p;
}
static std::string stamp_str()
{
  std::time_t t = std::time(nullptr);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", std::localtime(&t));
  return buf;
}
static std::string fmt(const char * f, double v)
{
  char buf[64];
  std::snprintf(buf, sizeof(buf), f, v);
  return buf;
}

struct Pose2 {double x, y, yaw;};

// ------------------------------------------------------------------ node
class ExploreNode : public rclcpp::Node
{
public:
  ExploreNode()
  : Node("explorer")
  {
    declare_parameter<double>("min_frontier_size", 0.40);   // m: cụm frontier ngắn hơn -> bỏ (nhiễu, khe ghế)
    declare_parameter<double>("max_frontier_len", 1.5);     // m: cụm dài hơn -> cắt thành nhiều cụm (v1.5)
    declare_parameter<int>("dense_min_neighbors", 6);       // ô trống "đặc" = có >= N/8 ô trống quanh (v1.5)
    declare_parameter<double>("approach_dist", 1.0);        // m: mục tiêu cách frontier tối đa (LiDAR thấy từ xa)
    declare_parameter<double>("clearance", 0.35);           // m: ô đường đi cách vật >= (nửa thân xe 0.30)
    // m: ô MỤC TIÊU cách vật >= : đầu xe nhô 0.54 m trước base_link (+ padding 0.08). Gần hơn thì RPP báo
    // "collision ahead" khi tới nơi (thấy trong mô phỏng) -> chọn chỗ đứng thoáng, nhìn frontier từ xa.
    declare_parameter<double>("goal_clearance", 0.60);
    declare_parameter<double>("goal_clearance_min", 0.45);  // m: cụm không có chỗ >= goal_clearance -> nhận tới mức này
    declare_parameter<double>("tight_penalty", 1.0);        // m cộng vào điểm của mục tiêu "chật" (ưu tiên chỗ thoáng)
    declare_parameter<double>("min_goal_dist", 0.60);       // m: mục tiêu cách xe tối thiểu (v1.5)
    declare_parameter<double>("gain_weight", 0.5);          // ưu tiên cụm dài: điểm = quãng đường - w x độ dài
    declare_parameter<double>("replan_period", 3.0);        // s
    declare_parameter<double>("settle_time", 3.5);          // s: tới nơi, chờ slam vẽ lại bản đồ (map_update 3 s)
    declare_parameter<double>("goal_timeout", 120.0);       // s / mục tiêu
    declare_parameter<double>("no_progress_timeout", 30.0); // s không đi được progress_dist -> bỏ mục tiêu
    declare_parameter<double>("progress_dist", 0.10);
    declare_parameter<double>("blacklist_radius", 0.50);
    declare_parameter<double>("max_radius", 12.0);          // m tính từ chỗ xuất phát: không đi xa hơn
    declare_parameter<double>("max_time", 1800.0);          // s cho cả lần khám phá
    declare_parameter<int>("max_goals", 80);
    declare_parameter<int>("done_confirm", 5);              // số lần liền không còn cụm -> coi là xong
    // m²: chưa tới được mục tiêu nào mà bản đồ nhỏ hơn -> không báo XONG (v1.5; 0 = tắt kiểm tra)
    declare_parameter<double>("min_known_area", 10.0);
    declare_parameter<int>("free_thresh", 25);              // giá trị ô /map < -> trống (slam_toolbox: 0 / 100 / -1)
    declare_parameter<int>("occ_thresh", 65);
    declare_parameter<bool>("return_home", true);
    declare_parameter<bool>("save_map", true);
    declare_parameter<std::string>("map_name", "");         // rỗng -> kham_pha_<thời gian>
    declare_parameter<std::string>("map_dir", "~/agv_maps");
    declare_parameter<std::string>("out_dir", "~/agv_runs");
    declare_parameter<bool>("yes", false);                  // bỏ câu hỏi OK (chỉ dùng cho mô phỏng)
    declare_parameter<std::string>("pause_topic", "/agv/nav_pause");
    declare_parameter<std::string>("watch_external_pause", "auto");   // auto | true | false

    client = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    tf_buffer = std::make_shared<tf2_ros::Buffer>(get_clock(), tf2::durationFromSec(10.0));
    tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);
    auto latched = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    mode_pub = create_publisher<std_msgs::msg::Int8>("/robot_mode", 10);
    marker_pub = create_publisher<MarkerArray>("/explore/frontiers", latched);
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", latched, [this](nav_msgs::msg::OccupancyGrid::SharedPtr m) {
        std::lock_guard<std::mutex> lk(lock);
        map_ = m;
        ++map_version;
      });
    gate_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/agv/nav_gate_active", 10, [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        gate_active = m->data;
        if (m->data) {
          gate_seen_true = true;
          gate_false_t = -1.0;
        } else if (gate_false_t < 0.0) {
          gate_false_t = now_s();
        }
      });
    reason_sub_ = create_subscription<std_msgs::msg::String>(
      "/agv/nav_gate_reason", latched, [this](std_msgs::msg::String::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(lock);
        gate_reason_ = m->data;
      });
    loc_sub_ = create_subscription<std_msgs::msg::String>(
      "/agv/loc_status", latched, [this](std_msgs::msg::String::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(lock);
        loc_status_ = m->data;
        loc_seen = true;
      });
    ext_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/external_pause_request", 10, [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        ext_pause = m->data ? 1 : 0;
        ext_t = now_s();
      });
    const auto pt = get_parameter("pause_topic").as_string();
    if (!pt.empty()) {
      pause_sub_ = create_subscription<std_msgs::msg::Bool>(
        pt, 10, [this](std_msgs::msg::Bool::ConstSharedPtr m) {nav_pause = m->data;});
    }
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {update_pause();});
  }

  nav_msgs::msg::OccupancyGrid::SharedPtr map()
  {
    std::lock_guard<std::mutex> lk(lock);
    return map_;
  }
  std::optional<Pose2> robot_pose(double timeout = 0.2)
  {
    try {
      auto t = tf_buffer->lookupTransform("map", "base_link", tf2::TimePointZero, tf2::durationFromSec(timeout));
      return Pose2{t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)};
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }
  void drop_to_stop_mode()
  {
    std_msgs::msg::Int8 m;
    m.data = 1;
    for (int i = 0; i < 3; ++i) {mode_pub->publish(m); sleep_s(0.03);}
  }
  std::string pause_reason()
  {
    std::lock_guard<std::mutex> lk(lock);
    return reason_;
  }
  std::string gate_reason()
  {
    std::lock_guard<std::mutex> lk(lock);
    return gate_reason_;
  }
  std::string loc_status()
  {
    std::lock_guard<std::mutex> lk(lock);
    return loc_status_;
  }
  double gate_false_for() const
  {
    const double t = gate_false_t;
    return t < 0.0 ? 0.0 : now_s() - t;
  }

  rclcpp_action::Client<NavigateToPose>::SharedPtr client;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener;
  rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr mode_pub;
  rclcpp::Publisher<MarkerArray>::SharedPtr marker_pub;
  std::mutex lock;
  std::atomic<long> map_version{0};
  std::atomic<bool> nav_pause{false}, watch_ext{false}, paused{false};
  std::atomic<bool> gate_active{false}, gate_seen_true{false}, loc_seen{false};
  std::atomic<int> ext_pause{-1};
  std::atomic<double> ext_t{0.0}, gate_false_t{-1.0};

private:
  void update_pause()
  {
    std::string r;
    if (nav_pause) {
      r = "/agv/nav_pause = true";
    } else if (watch_ext) {
      if (ext_pause < 0 || now_s() - ext_t > 1.0) {
        r = "mất tín hiệu /external_pause_request > 1 s";
      } else if (ext_pause == 1) {
        r = "/external_pause_request = true (camera)";
      }
    }
    std::lock_guard<std::mutex> lk(lock);
    paused = !r.empty();
    reason_ = r;
  }

  nav_msgs::msg::OccupancyGrid::SharedPtr map_;
  std::string reason_, gate_reason_, loc_status_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr gate_sub_, ext_sub_, pause_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr reason_sub_, loc_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

// ==== CORE BEGIN (phần tính frontier, kiểm thử được không cần ROS) ====
struct Frontier {int cells{0}; double cx{0}, cy{0}; std::vector<int> idx;};
struct Candidate
{
  int cluster{-1};
  double gx{0}, gy{0}, dist{0}, size{0}, cost{0}, fcx{0}, fcy{0};
  bool tight{false};
};
struct Plan
{
  bool ok{false};
  std::string err;
  int w{0}, h{0};
  double res{0.05}, ox{0}, oy{0};
  std::vector<int> near;          // ô -> cụm frontier gần (-1 không)
  std::vector<Frontier> fronts;
  std::vector<Candidate> cands;   // mục tiêu với được (mỗi cụm tối đa 1)
  double known_m2{0}, free_m2{0}, dense_m2{0};
  int cell(double x, double y) const
  {
    const int cx = static_cast<int>(std::floor((x - ox) / res)), cy = static_cast<int>(std::floor((y - oy) / res));
    return (cx < 0 || cy < 0 || cx >= w || cy >= h) ? -1 : cy * w + cx;
  }
};

struct Params
{
  double min_frontier_size, max_frontier_len, approach_dist, clearance, goal_clearance, goal_clearance_min;
  double tight_penalty, min_goal_dist, gain_weight;
  int dense_min_neighbors, free_thresh, occ_thresh;
};

static Plan compute_plan(const nav_msgs::msg::OccupancyGrid & m, const Pose2 & robot, const Params & P)
{
  Plan p;
  p.w = static_cast<int>(m.info.width);
  p.h = static_cast<int>(m.info.height);
  p.res = m.info.resolution;
  p.ox = m.info.origin.position.x;
  p.oy = m.info.origin.position.y;
  const int w = p.w, h = p.h, N = w * h;
  if (N <= 0 || p.res <= 0.0 || static_cast<int>(m.data.size()) != N) {p.err = "bản đồ rỗng"; return p;}
  if (std::fabs(yaw_of(m.info.origin.orientation)) > 1e-3) {p.err = "bản đồ có gốc xoay (chưa hỗ trợ)"; return p;}
  const auto & d = m.data;
  auto unknown = [&](int i) {return d[i] < 0;};
  auto occ = [&](int i) {return d[i] >= P.occ_thresh;};
  auto freec = [&](int i) {return d[i] >= 0 && d[i] < P.free_thresh;};
  static const int DX8[8] = {1, -1, 0, 0, 1, 1, -1, -1}, DY8[8] = {0, 0, 1, -1, 1, -1, 1, -1};

  // 0) ô trống "đặc": có >= dense_min_neighbors / 8 láng giềng trống. Tia LiDAR lẻ (nan quạt khi xe mới quét 1 lần,
  //    vùng xa) chỉ có 1-3 láng giềng trống -> không dùng làm frontier / đường đi (v1.5).
  std::vector<char> dense(N, 0);
  int known = 0, nfree = 0, ndense = 0;
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const int i = y * w + x;
      if (!unknown(i)) {++known;}
      if (!freec(i)) {continue;}
      ++nfree;
      int c = 0;
      for (int k = 0; k < 8; ++k) {
        const int nx = x + DX8[k], ny = y + DY8[k];
        if (nx >= 0 && ny >= 0 && nx < w && ny < h && freec(ny * w + nx)) {++c;}
      }
      if (c >= P.dense_min_neighbors) {dense[i] = 1; ++ndense;}
    }
  }
  p.known_m2 = known * p.res * p.res;
  p.free_m2 = nfree * p.res * p.res;
  p.dense_m2 = ndense * p.res * p.res;

  // 1) khoảng cách tới vật (số ô, chuẩn 8 hướng), dừng ở max(K, KG)
  const int K = static_cast<int>(std::ceil(P.clearance / p.res - 1e-9));
  const int KG = static_cast<int>(std::ceil(P.goal_clearance / p.res - 1e-9));
  const int KGM = std::min(KG, static_cast<int>(std::ceil(P.goal_clearance_min / p.res - 1e-9)));
  const int KMAX = std::min(254, std::max(K, KG));
  std::vector<uint8_t> dist(N, 255);
  std::deque<int> q;
  for (int i = 0; i < N; ++i) {if (occ(i)) {dist[i] = 0; q.push_back(i);}}
  while (!q.empty()) {
    const int i = q.front(); q.pop_front();
    if (dist[i] >= KMAX) {continue;}
    const int x = i % w, y = i / w;
    for (int k = 0; k < 8; ++k) {
      const int nx = x + DX8[k], ny = y + DY8[k];
      if (nx < 0 || ny < 0 || nx >= w || ny >= h) {continue;}
      const int j = ny * w + nx;
      if (dist[j] == 255) {dist[j] = dist[i] + 1; q.push_back(j);}
    }
  }
  // 2) ô frontier: ô trống đặc, có láng giềng 4 hướng là ô chưa biết, hoặc là tia lẻ còn chạm ô chưa biết
  //    (ô trống thưa quanh chân ghế / sát vật mà xung quanh đã biết hết thì không tính).
  auto touches_unknown = [&](int j) {
      const int x = j % w, y = j / w;
      for (int k = 0; k < 8; ++k) {
        const int nx = x + DX8[k], ny = y + DY8[k];
        if (nx >= 0 && ny >= 0 && nx < w && ny < h && unknown(ny * w + nx)) {return true;}
      }
      return false;
    };
  auto open_edge = [&](int j) {return unknown(j) || (freec(j) && !dense[j] && touches_unknown(j));};
  std::vector<char> fr(N, 0);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const int i = y * w + x;
      if (!dense[i]) {continue;}
      if ((x > 0 && open_edge(i - 1)) || (x < w - 1 && open_edge(i + 1)) || (y > 0 && open_edge(i - w)) ||
        (y < h - 1 && open_edge(i + w)))
      {
        fr[i] = 1;
      }
    }
  }
  // 3) gom cụm (8 hướng), mỗi cụm tối đa max_frontier_len (phần dư thành cụm mới), bỏ cụm ngắn
  std::vector<int> cl(N, -1);
  const int min_cells = std::max(1, static_cast<int>(std::ceil(P.min_frontier_size / p.res - 1e-9)));
  const int max_cells = std::max(min_cells, static_cast<int>(std::ceil(P.max_frontier_len / p.res - 1e-9)));
  for (int s = 0; s < N; ++s) {
    if (!fr[s] || cl[s] != -1) {continue;}
    std::vector<int> cells;
    cl[s] = -3;
    q.clear();
    q.push_back(s);
    while (!q.empty() && static_cast<int>(cells.size()) < max_cells) {
      const int i = q.front(); q.pop_front();
      cells.push_back(i);
      const int x = i % w, y = i / w;
      for (int k = 0; k < 8; ++k) {
        const int nx = x + DX8[k], ny = y + DY8[k];
        if (nx < 0 || ny < 0 || nx >= w || ny >= h) {continue;}
        const int j = ny * w + nx;
        if (fr[j] && cl[j] == -1) {cl[j] = -3; q.push_back(j);}
      }
    }
    for (int j : q) {cl[j] = -1;}   // ô đã xếp hàng nhưng vượt độ dài -> để cụm sau lấy
    q.clear();
    if (static_cast<int>(cells.size()) < min_cells) {
      for (int i : cells) {cl[i] = -2;}
      continue;
    }
    Frontier f;
    f.cells = static_cast<int>(cells.size());
    const int id = static_cast<int>(p.fronts.size());
    for (int i : cells) {
      cl[i] = id;
      f.cx += p.ox + (i % w + 0.5) * p.res;
      f.cy += p.oy + (i / w + 0.5) * p.res;
    }
    f.cx /= f.cells;
    f.cy /= f.cells;
    f.idx = std::move(cells);
    p.fronts.push_back(std::move(f));
  }
  // 4) nhãn "gần cụm nào" trong vòng approach_dist
  const int A = static_cast<int>(std::ceil(P.approach_dist / p.res - 1e-9));
  p.near.assign(N, -1);
  std::vector<int16_t> nd(N, -1);
  for (size_t c = 0; c < p.fronts.size(); ++c) {
    for (int i : p.fronts[c].idx) {p.near[i] = static_cast<int>(c); nd[i] = 0; q.push_back(i);}
  }
  while (!q.empty()) {
    const int i = q.front(); q.pop_front();
    if (nd[i] >= A) {continue;}
    const int x = i % w, y = i / w;
    for (int k = 0; k < 8; ++k) {
      const int nx = x + DX8[k], ny = y + DY8[k];
      if (nx < 0 || ny < 0 || nx >= w || ny >= h) {continue;}
      const int j = ny * w + nx;
      if (p.near[j] == -1) {p.near[j] = p.near[i]; nd[j] = nd[i] + 1; q.push_back(j);}
    }
  }
  p.ok = true;
  if (p.fronts.empty()) {return p;}
  // 5) loang từ chỗ xe qua ô đi được (trống đặc, thoáng >= clearance). Với mỗi cụm: ô đầu tiên chạm vùng "gần cụm",
  //    cách xe >= min_goal_dist, thoáng >= goal_clearance = mục tiêu; không có thì ô đầu tiên thoáng >=
  //    goal_clearance_min (đánh dấu "chật", cộng tight_penalty). Ô ngay cạnh xe chỉ bị bỏ qua, KHÔNG bỏ cả cụm.
  const int rx = static_cast<int>(std::floor((robot.x - p.ox) / p.res));
  const int ry = static_cast<int>(std::floor((robot.y - p.oy) / p.res));
  if (rx < 0 || ry < 0 || rx >= w || ry >= h) {p.ok = false; p.err = "xe nằm ngoài bản đồ"; return p;}
  const int R0 = static_cast<int>(std::ceil(0.6 / p.res));     // quanh xe: cho đi dù sát vật / thưa (để thoát ra)
  auto near_robot = [&](int i) {return std::max(std::abs(i % w - rx), std::abs(i / w - ry)) <= R0;};
  auto trav = [&](int i) {return near_robot(i) ? freec(i) : (dense[i] && dist[i] >= K);};
  const double min_goal2 = std::pow(P.min_goal_dist / p.res, 2);
  int start = -1;
  double best = 1e9;
  for (int y = std::max(0, ry - R0); y <= std::min(h - 1, ry + R0); ++y) {
    for (int x = std::max(0, rx - R0); x <= std::min(w - 1, rx + R0); ++x) {
      const int i = y * w + x;
      const double dd = std::hypot(x - rx, y - ry);
      if (freec(i) && dd < best) {best = dd; start = i;}
    }
  }
  if (start < 0) {p.err = "chưa có ô trống quanh xe"; return p;}
  std::vector<int> steps(N, -1);
  std::vector<int> good(p.fronts.size(), -1), loose(p.fronts.size(), -1);
  size_t n_good = 0;
  steps[start] = 0;
  q.push_back(start);
  while (!q.empty() && n_good < p.fronts.size()) {
    const int i = q.front(); q.pop_front();
    const int c = p.near[i];
    if (c >= 0 && good[c] < 0) {
      const double dx = i % w - rx, dy = i / w - ry;
      if (dx * dx + dy * dy >= min_goal2) {
        if (dist[i] >= KG) {
          good[c] = i;
          ++n_good;
        } else if (loose[c] < 0 && dist[i] >= KGM) {
          loose[c] = i;
        }
      }
    }
    const int x = i % w, y = i / w;
    for (int k = 0; k < 8; ++k) {
      const int nx = x + DX8[k], ny = y + DY8[k];
      if (nx < 0 || ny < 0 || nx >= w || ny >= h) {continue;}
      const int j = ny * w + nx;
      if (steps[j] < 0 && trav(j)) {steps[j] = steps[i] + 1; q.push_back(j);}
    }
  }
  for (size_t c = 0; c < p.fronts.size(); ++c) {
    const bool tight = good[c] < 0;
    const int i = tight ? loose[c] : good[c];
    if (i < 0) {continue;}
    Candidate cd;
    cd.cluster = static_cast<int>(c);
    cd.gx = p.ox + (i % w + 0.5) * p.res;
    cd.gy = p.oy + (i / w + 0.5) * p.res;
    cd.dist = steps[i] * p.res;
    cd.size = p.fronts[c].cells * p.res;
    cd.tight = tight;
    cd.cost = cd.dist - P.gain_weight * cd.size + (tight ? P.tight_penalty : 0.0);
    cd.fcx = p.fronts[c].cx;
    cd.fcy = p.fronts[c].cy;
    p.cands.push_back(cd);
  }
  return p;
}
// ==== CORE END ====

// ------------------------------------------------------------------ goal
struct GoalState
{
  std::mutex m;
  bool responded{false}, accepted{false}, done{false};
  GoalHandle::SharedPtr handle;
  rclcpp_action::ResultCode code{rclcpp_action::ResultCode::UNKNOWN};
  bool is_done() {std::lock_guard<std::mutex> lk(m); return done;}
};

class SetupError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

struct Spot {double x, y, r;};

// ------------------------------------------------------------------ explorer
class Explorer
{
public:
  explicit Explorer(std::shared_ptr<ExploreNode> n)
  : n_(std::move(n))
  {
    P_.min_frontier_size = n_->get_parameter("min_frontier_size").as_double();
    P_.max_frontier_len = n_->get_parameter("max_frontier_len").as_double();
    P_.approach_dist = n_->get_parameter("approach_dist").as_double();
    P_.clearance = n_->get_parameter("clearance").as_double();
    P_.goal_clearance = n_->get_parameter("goal_clearance").as_double();
    P_.goal_clearance_min = n_->get_parameter("goal_clearance_min").as_double();
    P_.tight_penalty = n_->get_parameter("tight_penalty").as_double();
    P_.min_goal_dist = n_->get_parameter("min_goal_dist").as_double();
    P_.gain_weight = n_->get_parameter("gain_weight").as_double();
    P_.dense_min_neighbors = static_cast<int>(n_->get_parameter("dense_min_neighbors").as_int());
    P_.free_thresh = static_cast<int>(n_->get_parameter("free_thresh").as_int());
    P_.occ_thresh = static_cast<int>(n_->get_parameter("occ_thresh").as_int());
  }

  void prepare()
  {
    std::cout << "explorer v1.5" << std::endl;
    std::cout << "Chờ Nav2 (action navigate_to_pose) ..." << std::endl;
    if (!n_->client->wait_for_action_server(std::chrono::seconds(60))) {
      throw SetupError("LỖI: không thấy Nav2 - đã chạy  ros2 launch agv_navigation explore.launch.py  chưa?");
    }
    const std::string st = wait_lifecycle_active("bt_navigator", 30.0);
    if (st != "active") {
      throw SetupError("LỖI: Nav2 chưa khởi động xong (bt_navigator: " + st + "). Xem terminal explore.launch.py: "
                       "có 'Failed to bring up all requested nodes' -> Ctrl+C, chạy lại.");
    }
    std::cout << "Chờ bản đồ /map và vị trí xe (slam_toolbox) ..." << std::endl;
    const double t_end = now_s() + 30.0;
    while ((!n_->map() || !n_->robot_pose()) && now_s() < t_end && !g_stop) {sleep_s(0.2);}
    if (!n_->map()) {throw SetupError("LỖI: chưa nhận /map - slam_toolbox có chạy không? (explore.launch.py)");}
    if (!n_->robot_pose()) {throw SetupError("LỖI: chưa có TF map -> base_link (slam_toolbox chưa phát map->odom?)");}
    if (find_node("nav_mode_gate").empty()) {throw SetupError("LỖI: nav_mode_gate không chạy");}
    const double t2 = now_s() + 8.0;
    std::string ls;
    while (!g_stop && now_s() < t2) {
      ls = n_->loc_status();
      if (n_->loc_seen && ls == "OK") {break;}
      sleep_s(0.2);
    }
    if (n_->loc_seen && ls != "OK") {throw SetupError("LỖI ĐỊNH VỊ (nav_mode_gate): " + ls);}
    setup_external_watch();
    std::cout << "Theo dõi /external_pause_request: "
              << (n_->watch_ext ? "CÓ" : "KHÔNG (nav_use_external_pause = false)") << std::endl;
    if (!n_->get_parameter("yes").as_bool()) {
      std::cout << "\nAN TOÀN: xe sẽ TỰ ĐI tới các vùng chưa quét. Khu vực không có người nằm/ngồi sát xe, có người "
                   "cầm nút dừng đi theo, App lái đã Disconnect. Gõ OK để bắt đầu: " << std::flush;
      std::string ans;
      if (!std::getline(std::cin, ans) || (ans != "OK" && ans != "ok")) {throw SetupError("Không gõ OK - huỷ.");}
    }
    out_ = (fs::path(expand(n_->get_parameter("out_dir").as_string())) / ("kham_pha_" + stamp_str())).string();
    fs::create_directories(out_);
    map_name_ = n_->get_parameter("map_name").as_string();
    if (map_name_.empty()) {map_name_ = "kham_pha_" + stamp_str();}
  }

  void run()
  {
    auto sp = n_->robot_pose();
    start_ = *sp;
    last_pose_ = start_;
    t0_ = now_s();
    std::cout << "\nBẮT ĐẦU khám phá từ (" << fmt("%.2f", start_.x) << ", " << fmt("%.2f", start_.y)
              << "). Ctrl+C để dừng (bản đồ đã quét vẫn được lưu)." << std::endl;
    const double replan = n_->get_parameter("replan_period").as_double();
    const double settle = n_->get_parameter("settle_time").as_double();
    const double goal_timeout = n_->get_parameter("goal_timeout").as_double();
    const double np_timeout = n_->get_parameter("no_progress_timeout").as_double();
    const double prog_dist = n_->get_parameter("progress_dist").as_double();
    const double bl_r = n_->get_parameter("blacklist_radius").as_double();
    const double max_time = n_->get_parameter("max_time").as_double();
    const double min_area = n_->get_parameter("min_known_area").as_double();
    const int max_goals = static_cast<int>(n_->get_parameter("max_goals").as_int());
    const int done_confirm = static_cast<int>(n_->get_parameter("done_confirm").as_int());
    double last_plan = -1e9, plan_after = 0.0, last_status = 0.0;
    int empty = 0;
    bool force = true;
    std::optional<Candidate> reached;     // mục tiêu vừa tới: kiểm tra frontier còn không sau khi bản đồ cập nhật
    while (!g_stop) {
      const double now = now_s();
      track_distance();
      if (now - t0_ > max_time) {result_ = "HẾT GIỜ (max_time)"; break;}
      // tạm dừng (nav_pause / camera): huỷ goal, chờ nhả, không tính là thất bại
      if (n_->paused) {
        if (gs_ && !gs_->is_done()) {cancel_and_stop(gs_);}
        have_goal_ = false;
        std::cout << "  TẠM DỪNG (" << n_->pause_reason() << ") ..." << std::endl;
        ++pauses_;
        while (n_->paused && !g_stop) {sleep_s(0.2);}
        if (g_stop) {break;}
        std::cout << "  hết tạm dừng: tiếp tục" << std::endl;
        force = true;
        continue;
      }
      if (have_goal_) {
        // nav_mode_gate không / ngừng cho lái -> dừng hẳn, báo lý do
        if ((!n_->gate_seen_true && now - goal_t0_ > 3.0) ||
          (n_->gate_seen_true && !n_->gate_active && n_->gate_false_for() > 1.0 && !gs_->is_done()))
        {
          const std::string why = n_->gate_reason();    // đọc trước khi huỷ goal (sau đó gate báo "idle")
          std::cout << "  nav_mode_gate KHÔNG cho Nav2 lái: " << why << " -> dừng khám phá" << std::endl;
          cancel_and_stop(gs_);
          result_ = "GATE CHẶN: " + why;
          break;
        }
        if (gs_->is_done()) {
          rclcpp_action::ResultCode code;
          {
            std::lock_guard<std::mutex> lk(gs_->m);
            code = gs_->code;
          }
          have_goal_ = false;
          if (code == rclcpp_action::ResultCode::SUCCEEDED) {
            ++reached_n_;
            std::cout << "  tới mục tiêu " << goals_ << " sau " << fmt("%.0f", now - goal_t0_) << " s" << std::endl;
            black_.push_back({cur_.gx, cur_.gy, 0.30});
            reached = cur_;
            plan_after = now + settle;
          } else {
            ++failed_n_;
            std::cout << "  mục tiêu " << goals_ << " THẤT BẠI (Nav2 mã " << static_cast<int>(code)
                      << ") -> bỏ qua chỗ này" << std::endl;
            black_.push_back({cur_.gx, cur_.gy, bl_r});
            plan_after = now + 1.0;
          }
          force = true;
        } else {
          auto p = n_->robot_pose(0.05);
          if (p && std::hypot(p->x - prog_pose_.x, p->y - prog_pose_.y) > prog_dist) {
            prog_pose_ = *p;
            prog_t_ = now;
          } else if (now - prog_t_ > np_timeout || now - goal_t0_ > goal_timeout) {
            std::cout << "  mục tiêu " << goals_ << ": không tiến / quá giờ -> huỷ, bỏ qua chỗ này" << std::endl;
            cancel_and_stop(gs_);
            have_goal_ = false;
            ++failed_n_;
            black_.push_back({cur_.gx, cur_.gy, bl_r});
            force = true;
            plan_after = now + 1.0;
          }
        }
      }
      if ((force || now - last_plan >= replan) && now >= plan_after) {
        last_plan = now;
        force = false;
        auto map = n_->map();
        auto pose = n_->robot_pose();
        if (!map || !pose) {sleep_s(0.2); continue;}
        Plan pl = compute_plan(*map, *pose, P_);
        if (!pl.ok) {
          std::cout << "  (chưa lập được kế hoạch: " << pl.err << ")" << std::endl;
          sleep_s(0.5);
          continue;
        }
        area_m2_ = pl.known_m2;
        if (reached) {   // frontier vẫn còn sát chỗ vừa tới -> quét không được từ đó (kính, vật thấp...) -> bỏ cụm đó
          const int gi = pl.cell(reached->gx, reached->gy);
          if (gi >= 0 && pl.near[gi] >= 0) {
            const auto & f = pl.fronts[pl.near[gi]];
            dead_.push_back({f.cx, f.cy, 0.6});
          }
          reached.reset();
        }
        if (have_goal_) {
          const int gi = pl.cell(cur_.gx, cur_.gy);
          if (gi < 0 || pl.near[gi] < 0) {
            std::cout << "  vùng mục tiêu đã quét xong giữa đường -> chọn mục tiêu khác" << std::endl;
            ++switched_n_;
            have_goal_ = false;   // goal cũ còn chạy: goal mới sẽ thay nó (hoặc huỷ nếu hết vùng)
          }
        }
        auto best = have_goal_ ? std::optional<Candidate>{} : select(pl, *pose);
        // không còn mục tiêu: nới dần (chỉ khi cần, v1.5). Bậc 1: chỗ đứng chỉ cần thoáng >= clearance.
        // Bậc 2: thêm mục tiêu gần xe hơn (0.35 m) - thoát góc / vùng quét kín còn hẹp. Nav2 vẫn kiểm tra va chạm.
        for (int level = 1; !have_goal_ && !best && level <= 2; ++level) {
          Params R = P_;
          R.goal_clearance_min = std::min(P_.goal_clearance_min, P_.clearance);
          if (level >= 2) {R.min_goal_dist = std::min(P_.min_goal_dist, 0.35);}
          Plan pr = compute_plan(*map, *pose, R);
          if (!pr.ok) {break;}
          best = select(pr, *pose);
          if (best) {
            best->tight = true;
            pl = std::move(pr);
            std::cout << "  (nới điều kiện chọn mục tiêu, bậc " << level << ")" << std::endl;
          }
        }
        publish_markers(pl, best ? &*best : (have_goal_ ? &cur_ : nullptr));
        if (now - last_status > 10.0) {
          last_status = now;
          std::cout << "  [" << fmt("%.0f", now - t0_) << " s] đã quét " << fmt("%.1f", pl.known_m2) << " m² (kín "
                    << fmt("%.1f", pl.dense_m2) << " m²), " << pl.fronts.size() << " cụm frontier, với được "
                    << pl.cands.size() << ", đã đi " << fmt("%.1f", travelled_) << " m" << std::endl;
        }
        if (!have_goal_) {
          if (!best) {
            if (gs_ && !gs_->is_done()) {cancel_and_stop(gs_);}
            ++empty;
            std::cout << "  không còn vùng chưa quét với tới được (" << empty << "/" << done_confirm << "): "
                      << pl.fronts.size() << " cụm, với được " << pl.cands.size() << std::endl;
            if (empty >= done_confirm) {
              if (reached_n_ == 0 && min_area > 0.0 && pl.known_m2 < min_area) {
                // chưa đi được bước nào mà bản đồ còn bé: không phải "quét xong" -> không báo XONG giả
                result_ = "CHƯA XONG: không tìm được chỗ đi từ vị trí xuất phát (mới quét " +
                  fmt("%.1f", pl.known_m2) + " m² < min_known_area " + fmt("%.0f", min_area) +
                  " m²). Dẫn xe ra chỗ thoáng bằng 2D Goal Pose rồi chạy lại";
              } else {
                result_ = "XONG";
                done_ = true;
              }
              if (!pl.fronts.empty()) {
                left_ = std::to_string(pl.fronts.size()) + " đoạn mép chưa quét, xe không tới được (lối hẹp hơn thân "
                  "xe / sau vật / tia LiDAR không về). Xem RViz: chấm xanh dương";
              } else {
                left_ = "không còn";
              }
              break;
            }
            plan_after = now + replan;
          } else {
            if (goals_ >= max_goals) {result_ = "ĐỦ SỐ MỤC TIÊU (max_goals)"; break;}
            empty = 0;
            cur_ = *best;
            send(cur_.gx, cur_.gy, std::atan2(cur_.gy - pose->y, cur_.gx - pose->x));
            ++goals_;
            std::cout << "  mục tiêu " << goals_ << ": (" << fmt("%.2f", cur_.gx) << ", " << fmt("%.2f", cur_.gy)
                      << "), đường đi ~" << fmt("%.1f", cur_.dist) << " m, cụm dài " << fmt("%.1f", cur_.size)
                      << " m" << (cur_.tight ? " (chỗ đứng hơi chật)" : "") << std::endl;
          }
        }
      }
      sleep_s(0.1);
    }
    if (g_stop && result_.empty()) {result_ = "NGỪNG (Ctrl+C)";}
    if (gs_ && !gs_->is_done()) {cancel_and_stop(gs_);} else {n_->drop_to_stop_mode();}
    if (done_ && n_->get_parameter("return_home").as_bool() && !g_stop) {go_home();}
  }

  void finish()
  {
    std::string saved = "không lưu";
    if (result_ != "XONG") {map_name_ += "_chua_xong";}   // dừng giữa chừng: tên file nói rõ bản đồ chưa đủ
    if (n_->get_parameter("save_map").as_bool() && n_->map()) {saved = save_map();}
    const double dur = now_s() - t0_;
    std::ostringstream o;
    o << "## Kết quả khám phá (explorer v1.5)\n\n"
      << "| Mục | Giá trị |\n|---|---|\n"
      << "| Kết thúc | " << result_ << " |\n"
      << "| Thời gian | " << fmt("%.0f", dur) << " s |\n"
      << "| Diện tích đã quét | " << fmt("%.1f", area_m2_) << " m² |\n"
      << "| Quãng đường xe đi | " << fmt("%.1f", travelled_) << " m |\n"
      << "| Mục tiêu: gửi / tới nơi / đổi giữa đường (vùng đã quét xong) / thất bại | " << goals_ << " / "
      << reached_n_ << " / " << switched_n_ << " / " << failed_n_ << " |\n"
      << "| Vùng chưa quét còn lại | " << left_ << " |\n"
      << "| Tạm dừng | " << pauses_ << " |\n"
      << "| Về chỗ xuất phát | " << home_ << " |\n"
      << "| Bản đồ | " << saved << " |\n";
    std::ofstream(fs::path(out_) / "ket_qua.md") << o.str();
    std::cout << "\n" << o.str() << "\nĐã lưu: " << out_ << "/ket_qua.md" << std::endl;
  }

  void cancel_all()
  {
    if (gs_) {
      GoalHandle::SharedPtr h;
      {
        std::lock_guard<std::mutex> lk(gs_->m);
        h = gs_->handle;
      }
      if (h) {try {n_->client->async_cancel_goal(h);} catch (...) {}}
    }
    n_->drop_to_stop_mode();
  }

private:
  std::optional<Candidate> select(Plan & pl, const Pose2 & pose)
  {
    const double max_r = n_->get_parameter("max_radius").as_double();
    std::optional<Candidate> best;
    for (const auto & c : pl.cands) {
      bool skip = false;
      for (const auto & b : black_) {if (std::hypot(c.gx - b.x, c.gy - b.y) < b.r) {skip = true; break;}}
      for (const auto & b : dead_) {if (!skip && std::hypot(c.fcx - b.x, c.fcy - b.y) < b.r) {skip = true; break;}}
      if (skip) {continue;}
      if (std::hypot(c.gx - start_.x, c.gy - start_.y) > max_r) {continue;}
      // compute_plan đã loại ô cách xe < min_goal_dist; đây chỉ là chốt an toàn, không bỏ cả cụm (v1.5)
      if (std::hypot(c.gx - pose.x, c.gy - pose.y) < 0.30) {continue;}
      if (!best || c.cost < best->cost) {best = c;}
    }
    return best;
  }

  void send(double x, double y, double yaw)
  {
    auto gs = std::make_shared<GoalState>();
    NavigateToPose::Goal g;
    g.pose.header.frame_id = "map";
    g.pose.header.stamp = n_->now();
    g.pose.pose.position.x = x;
    g.pose.pose.position.y = y;
    g.pose.pose.orientation.z = std::sin(yaw / 2.0);
    g.pose.pose.orientation.w = std::cos(yaw / 2.0);
    rclcpp_action::Client<NavigateToPose>::SendGoalOptions opt;
    opt.goal_response_callback = [gs](GoalHandle::SharedPtr h) {
        std::lock_guard<std::mutex> lk(gs->m);
        gs->responded = true;
        gs->accepted = static_cast<bool>(h);
        gs->handle = h;
        if (!h) {gs->done = true; gs->code = rclcpp_action::ResultCode::ABORTED;}
      };
    opt.result_callback = [gs](const GoalHandle::WrappedResult & r) {
        std::lock_guard<std::mutex> lk(gs->m);
        gs->code = r.code;
        gs->done = true;
      };
    n_->gate_seen_true = false;
    n_->client->async_send_goal(g, opt);
    gs_ = gs;
    have_goal_ = true;
    goal_t0_ = now_s();
    prog_t_ = goal_t0_;
    auto p = n_->robot_pose(0.05);
    prog_pose_ = p ? *p : Pose2{x, y, yaw};
  }

  void cancel_and_stop(const std::shared_ptr<GoalState> & gs)
  {
    GoalHandle::SharedPtr h;
    {
      std::lock_guard<std::mutex> lk(gs->m);
      h = gs->handle;
    }
    if (h) {try {n_->client->async_cancel_goal(h);} catch (...) {}}
    const double t_end = now_s() + 5.0;
    while (!gs->is_done() && now_s() < t_end) {sleep_s(0.02);}
    n_->drop_to_stop_mode();
  }

  void go_home()
  {
    std::cout << "\nQuay về chỗ xuất phát ..." << std::endl;
    send(start_.x, start_.y, start_.yaw);
    const double t_end = now_s() + 180.0;
    while (!g_stop && !gs_->is_done() && now_s() < t_end) {
      track_distance();
      if (n_->paused) {
        cancel_and_stop(gs_);
        while (n_->paused && !g_stop) {sleep_s(0.2);}
        if (g_stop) {break;}
        send(start_.x, start_.y, start_.yaw);
      }
      if (n_->gate_seen_true && !n_->gate_active && n_->gate_false_for() > 1.0 && !gs_->is_done()) {break;}
      sleep_s(0.1);
    }
    bool ok = false;
    if (gs_->is_done()) {
      std::lock_guard<std::mutex> lk(gs_->m);
      ok = gs_->code == rclcpp_action::ResultCode::SUCCEEDED;
    } else {
      cancel_and_stop(gs_);
    }
    have_goal_ = false;
    auto p = n_->robot_pose();
    const double d = p ? std::hypot(p->x - start_.x, p->y - start_.y) : NAN;
    home_ = (ok ? "đã về, " : "CHƯA về được, ") + std::string("cách chỗ xuất phát ") + fmt("%.2f", d) + " m";
    std::cout << "  " << home_ << std::endl;
    n_->drop_to_stop_mode();
  }

  std::string save_map()
  {
    const std::string dir = expand(n_->get_parameter("map_dir").as_string());
    std::cout << "\nLưu bản đồ -> " << dir << "/" << map_name_ << " ..." << std::endl;
    std::vector<std::string> args = {"ros2", "run", "agv_navigation", "save_map", "--ros-args",
      "-p", "name:=" + map_name_, "-p", "dir:=" + dir};
    pid_t pid = ::fork();
    if (pid == 0) {
      ::setsid();     // Ctrl+C lần nữa không làm hỏng việc lưu
      std::vector<char *> av;
      for (auto & a : args) {av.push_back(const_cast<char *>(a.c_str()));}
      av.push_back(nullptr);
      ::execvp("ros2", av.data());
      ::_exit(127);
    }
    if (pid < 0) {return "LỖI: không chạy được save_map";}
    int status = 0;
    const double t_end = now_s() + 120.0;
    while (now_s() < t_end) {
      if (::waitpid(pid, &status, WNOHANG) == pid) {
        const bool ok = WIFEXITED(status) && WEXITSTATUS(status) == 0;
        return (ok ? "" : "LỖI một phần - ") + dir + "/" + map_name_ + ".yaml / .pgm / .posegraph";
      }
      sleep_s(0.2);
    }
    ::kill(-pid, SIGKILL);
    ::waitpid(pid, &status, 0);
    return "LỖI: save_map quá 120 s";
  }

  void track_distance()
  {
    auto p = n_->robot_pose(0.0);
    if (!p) {return;}
    const double d = std::hypot(p->x - last_pose_.x, p->y - last_pose_.y);
    if (d > 0.05) {travelled_ += d; last_pose_ = *p;}
  }

  void publish_markers(const Plan & pl, const Candidate * goal)
  {
    MarkerArray arr;
    Marker clear;
    clear.action = Marker::DELETEALL;
    arr.markers.push_back(clear);
    const auto stamp = n_->now();
    auto base = [&](const std::string & ns, int id, int type) {
        Marker m;
        m.header.frame_id = "map";
        m.header.stamp = stamp;
        m.ns = ns;
        m.id = id;
        m.type = type;
        m.action = Marker::ADD;
        m.pose.orientation.w = 1.0;
        return m;
      };
    Marker pts = base("frontier", 0, Marker::POINTS);
    pts.scale.x = pts.scale.y = pl.res;
    pts.color.r = 0.0f; pts.color.g = 0.8f; pts.color.b = 1.0f; pts.color.a = 1.0f;
    for (const auto & f : pl.fronts) {
      for (int i : f.idx) {
        geometry_msgs::msg::Point q;
        q.x = pl.ox + (i % pl.w + 0.5) * pl.res;
        q.y = pl.oy + (i / pl.w + 0.5) * pl.res;
        q.z = 0.02;
        pts.points.push_back(q);
      }
    }
    arr.markers.push_back(pts);
    int id = 0;
    for (const auto & c : pl.cands) {
      Marker s = base("muc_tieu_co_the", id++, Marker::SPHERE);
      s.pose.position.x = c.gx; s.pose.position.y = c.gy; s.pose.position.z = 0.05;
      s.scale.x = s.scale.y = s.scale.z = 0.15;
      if (c.tight) {s.color.r = 1.0f; s.color.g = 0.55f;} else {s.color.g = 0.9f;}   // cam = chỗ đứng chật
      s.color.a = 0.9f;
      arr.markers.push_back(s);
    }
    id = 0;
    for (const auto & b : black_) {
      Marker s = base("bo_qua", id++, Marker::CYLINDER);
      s.pose.position.x = b.x; s.pose.position.y = b.y;
      s.scale.x = s.scale.y = 2.0 * b.r; s.scale.z = 0.02;
      s.color.r = 1.0f; s.color.a = 0.25f;
      arr.markers.push_back(s);
    }
    if (goal) {
      Marker a = base("muc_tieu", 0, Marker::ARROW);
      a.pose.position.x = goal->gx; a.pose.position.y = goal->gy; a.pose.position.z = 0.05;
      const double yaw = std::atan2(goal->fcy - goal->gy, goal->fcx - goal->gx);
      a.pose.orientation.z = std::sin(yaw / 2.0); a.pose.orientation.w = std::cos(yaw / 2.0);
      a.scale.x = 0.4; a.scale.y = 0.08; a.scale.z = 0.08;
      a.color.r = 1.0f; a.color.g = 0.85f; a.color.a = 1.0f;
      arr.markers.push_back(a);
    }
    n_->marker_pub->publish(arr);
  }

  std::string find_node(const std::string & wanted)
  {
    const double t_end = now_s() + 8.0;
    while (now_s() < t_end && !g_stop) {
      for (const auto & full : n_->get_node_names()) {
        const auto p = full.rfind('/');
        if (full.substr(p + 1) == wanted) {return full;}
      }
      sleep_s(0.3);
    }
    return "";
  }

  std::string wait_lifecycle_active(const std::string & name, double timeout)
  {
    const auto full = find_node(name);
    if (full.empty()) {return "không thấy node";}
    auto cli = n_->create_client<lifecycle_msgs::srv::GetState>(full + "/get_state");
    const double t_end = now_s() + timeout;
    std::string label = "không trả lời";
    while (!g_stop && now_s() < t_end) {
      if (cli->wait_for_service(std::chrono::seconds(1))) {
        auto fut = cli->async_send_request(std::make_shared<lifecycle_msgs::srv::GetState::Request>());
        if (fut.wait_for(std::chrono::seconds(2)) == std::future_status::ready) {
          const auto s = fut.get()->current_state;
          label = s.label;
          if (s.id == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {return "active";}
        }
      }
      sleep_s(1.0);
    }
    return label;
  }

  void setup_external_watch()
  {
    std::string mode = n_->get_parameter("watch_external_pause").as_string();
    std::transform(mode.begin(), mode.end(), mode.begin(), ::tolower);
    if (mode != "auto") {
      n_->watch_ext = (mode == "1" || mode == "true" || mode == "yes" || mode == "on");
      return;
    }
    const auto ctrl = find_node("robot_main_controller");
    if (ctrl.empty()) {throw SetupError("LỖI: không thấy robot_main_controller (agv.service có chạy không?)");}
    auto pc = std::make_shared<rclcpp::AsyncParametersClient>(n_, ctrl);
    if (!pc->wait_for_service(std::chrono::seconds(3))) {throw SetupError("LỖI: không đọc được tham số controller");}
    auto fut = pc->get_parameters({"nav_cmd_topic", "nav_use_external_pause"});
    if (fut.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
      throw SetupError("LỖI: không đọc được tham số controller");
    }
    auto ps = fut.get();
    if (ps.size() < 2 || ps[0].get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
      throw SetupError("LỖI: robot_main_controller chưa có mode 0x07 (cài stage2 + restart agv.service)");
    }
    n_->watch_ext = ps[1].get_type() == rclcpp::ParameterType::PARAMETER_BOOL ? ps[1].as_bool() : true;
  }

  std::shared_ptr<ExploreNode> n_;
  Params P_{};
  Pose2 start_{0, 0, 0}, last_pose_{0, 0, 0}, prog_pose_{0, 0, 0};
  double t0_{0}, goal_t0_{0}, prog_t_{0}, travelled_{0}, area_m2_{0};
  std::shared_ptr<GoalState> gs_;
  bool have_goal_{false}, done_{false};
  Candidate cur_;
  std::vector<Spot> black_, dead_;
  int goals_{0}, reached_n_{0}, failed_n_{0}, switched_n_{0}, pauses_{0};
  std::string result_, home_{"không (chưa xong / tắt return_home)"}, out_, map_name_;
  std::string left_{"không rõ (dừng giữa chừng)"};
};

static void on_sigint(int) {g_stop = true;}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  struct sigaction sa {};
  sa.sa_handler = on_sigint;
  sigemptyset(&sa.sa_mask);
  sa.sa_flags = 0;
  sigaction(SIGINT, &sa, nullptr);
  sigaction(SIGTERM, &sa, nullptr);

  auto node = std::make_shared<ExploreNode>();
  rclcpp::executors::SingleThreadedExecutor ex;
  ex.add_node(node);
  std::thread spin_th([&ex]() {ex.spin();});
  int code = 0;
  {
    Explorer e(node);
    std::atomic<bool> done{false};
    std::thread watcher([&]() {
        bool told = false;
        while (!done) {
          if (g_stop && !told) {
            std::cout << "\nCtrl+C: huỷ goal, dừng xe (bản đồ đã quét vẫn được lưu) ..." << std::endl;
            e.cancel_all();
            told = true;
          }
          sleep_s(0.05);
        }
      });
    bool started = false;
    try {
      e.prepare();
      started = true;
      e.run();
    } catch (const SetupError & err) {
      std::cout << err.what() << std::endl;
      code = 1;
    } catch (const std::exception & err) {
      std::cout << "LỖI: " << err.what() << std::endl;
      code = 1;
    }
    e.cancel_all();
    if (started) {e.finish();}
    done = true;
    watcher.join();
  }
  ex.cancel();
  spin_th.join();
  rclcpp::shutdown();
  return code;
}
