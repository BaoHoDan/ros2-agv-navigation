// agv: MỘT LỆNH chạy cả hệ thống cho AGV (C++, ROS 2 Humble).  v3.0
//
//   agv ghi   [ban_do]        ghi điểm (A, B, C, ...) tại chỗ xe đứng, kèm mã QR + bức tường xe nhìn thấy ở đó
//   agv chay  [A B C ...]     chạy lộ trình qua các điểm (mặc định: mọi điểm trong file, theo thứ tự),
//                             tới mỗi điểm thì CHỐT ĐIỂM bằng QR + LiDAR (đo lệch, chỉnh AMCL, nhích lại cho đúng)
//   agv ab                    như cũ = agv chay A B
//   agv diem  C --tag 1 --xa 0.60 [--lech 0]   đặt điểm C bằng số: đứng trước QR ID1, camera cách QR 0,60 m
//   agv diem  C --x 1.2 --y -0.5 --huong 90    đặt điểm C bằng toạ độ bản đồ
//   agv auto                  tự khám phá môi trường mới, lưu bản đồ (dùng explorer v1.5)
//   agv hethong               chỉ xem CPU / nhiệt độ / RAM của Pi
//
// Mỗi chế độ tự bật: định vị + Nav2 (hoặc SLAM), camera + ảnh xem trước cho RViz, dò mã AprilTag (QR) trên tường,
// và theo dõi CPU từng lõi, nhiệt độ, RAM, xung nhịp, tiến trình nặng nhất. Hiện trên terminal, trên RViz (chữ phía
// trên xe: Marker /agv/he_thong/marker), và ghi file trong ~/agv_runs/<che_do>_<thoi_gian>/.
//
// An toàn: xe chỉ chạy sau khi người vận hành gõ OK. Mọi chuyển động (kể cả nhích lại khi chốt điểm) đều là goal
// Nav2, nên nav_mode_gate vẫn quyết định có cho lái không. Ctrl+C: huỷ goal, đưa xe về 0x01, ghi báo cáo, tắt các
// tiến trình đã bật. Chương trình chết bất ngờ -> tiến trình con tự tắt (PR_SET_PDEATHSIG), gate ngừng phát 0x07.
// CPU quá tải (>= 90% trong 10 s) khi đang dò tag -> tự TẮT dò tag để ưu tiên dẫn đường.

#include <signal.h>
#include <sys/stat.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <deque>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "agv_mission/common.hpp"
#include "agv_mission/diem.hpp"
#include "agv_mission/he_thong.hpp"
#include "agv_mission/qr.hpp"
#include "agv_mission/tien_trinh.hpp"

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/srv/load_map.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int8.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "vision_msgs/msg/detection3_d_array.hpp"
#include "visualization_msgs/msg/marker.hpp"

using namespace agv;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

static std::atomic<bool> g_stop{false};
static void on_sigint(int) {g_stop = true;}

// Thân xe so với base_link (tâm trục bánh sau), dùng tính khe hở thân xe - vật cản từ /scan.
static constexpr double BODY_X0 = -0.06, BODY_X1 = 0.54, BODY_Y = 0.30;

// ------------------------------------------------------------------ cấu hình một lần chạy
struct Config
{
  std::string mode, map_name{"phong_moi"}, map_yaml, points_path, run_dir, explore_name;
  double speed{0.20}, padding{0.08};          // v3: 0,20 m/s = gấp đôi bản cũ (0,10)
  double goal_xy{0.06}, goal_yaw_deg{4.6};   // dung sai dừng ở đích (m, độ); mặc định đọc từ nav2_params_pi4.yaml
  bool tol_override{false};                  // true: người dùng gõ --sai-so / --sai-so-goc -> ghi đè cho lần chạy này
  bool camera{true}, tags{true}, cpu_guard{true}, back{false}, yes{false};
  bool chot{true};                 // tới điểm thì chốt bằng QR + LiDAR
  int chot_max{2};                 // số lần nhích lại tối đa ở mỗi điểm
  double chot_ok_cm{3.0};          // lệch theo QR <= 3 cm và <= 2° là đạt
  bool scan_stop_only{false};      // chỉ dò QR khi dừng ở điểm (bớt tải CPU khi xe chạy)
  int rounds{0};
  std::vector<std::string> route;  // lộ trình cho chế độ chay
  // agv diem
  std::string diem_name;
  int diem_tag{-1};
  double diem_xa{NAN}, diem_lech{0.0}, diem_x{NAN}, diem_y{NAN}, diem_huong{NAN}, cam_x{NAN};
  std::vector<std::string> nav_cmd, loc_cmd, cam_cmd, explore_cmd, explorer_cmd, explorer_extra;
};

static std::vector<std::string> split_ws(const std::string & s)
{
  std::istringstream is(s);
  std::vector<std::string> v;
  std::string t;
  while (is >> t) {v.push_back(t);}
  return v;
}

static void usage()
{
  say(
    "Cách dùng (agv_mission v3.0):\n"
    "  agv ghi   [ban_do]          ghi điểm A, B, C... tại chỗ xe đứng, kèm QR + tường (mặc định bản đồ phong_moi)\n"
    "  agv chay  [A B C ...]       chạy lộ trình qua các điểm, tới mỗi điểm chốt bằng QR (mặc định: mọi điểm trong file)\n"
    "            --ve: về lại điểm đầu | --luot N: chạy N vòng | --khong-chot: không chốt QR | --nhich 2\n"
    "  agv ab                      = agv chay A B (như bản cũ)\n"
    "  agv diem  C --tag 1 --xa 0.60 [--lech 0.00]   đặt điểm C: đứng nhìn thẳng QR ID1, camera cách QR 0,60 m\n"
    "  agv diem  C --x 1.20 --y -0.50 --huong 90     đặt điểm C bằng toạ độ bản đồ\n"
    "  agv diem                    liệt kê các điểm\n"
    "  agv auto                    tự khám phá môi trường mới và lưu bản đồ (--ten <ten_ban_do>)\n"
    "  agv hethong                 chỉ xem CPU / nhiệt độ / RAM của Pi\n"
    "Tuỳ chọn: --toc-do 0.20 (m/s, mặc định 0.20 = gấp đôi bản cũ) | --dem 0.08 (m, vùng đệm quanh thân xe)\n"
    "          --ban-do phong_moi | --quet-khi-dung (chỉ dò QR khi dừng) | --sai-so 0.06 --sai-so-goc 4.6\n"
    "          --khong-camera | --khong-tag | --khong-bao-ve-cpu\n"
    "Ví dụ: agv ghi | agv chay | agv chay A B C --ve | agv chay --luot 3 | agv chay --toc-do 0.10 | agv diem C --tag 1 --xa 0.6");
}

static bool parse(int argc, char ** argv, Config & c, std::string & err)
{
  std::vector<std::string> a;
  for (int i = 1; i < argc; ++i) {a.push_back(argv[i]);}
  if (a.empty()) {err = ""; return false;}
  c.mode = a[0];
  bool ab_alias = false;
  if (c.mode == "ab") {c.mode = "chay"; c.route = {"A", "B"}; ab_alias = true;}
  for (size_t i = 1; i < a.size(); ++i) {
    const std::string & s = a[i];
    auto next = [&](const char * what) -> std::string {
        if (i + 1 >= a.size()) {err = std::string("thiếu giá trị sau ") + what; return "";}
        return a[++i];
      };
    if (s == "--toc-do") {c.speed = std::atof(next("--toc-do").c_str());}
    else if (s == "--dem") {c.padding = std::atof(next("--dem").c_str());}
    else if (s == "--sai-so") {c.goal_xy = std::atof(next("--sai-so").c_str()); c.tol_override = true;}
    else if (s == "--sai-so-goc") {c.goal_yaw_deg = std::atof(next("--sai-so-goc").c_str()); c.tol_override = true;}
    else if (s == "--giu-dung-sai-nav2") {}                         // v2.1: nay là mặc định
    else if (s == "--ve") {c.back = true;}
    else if (s == "--khong-chot") {c.chot = false;}
    else if (s == "--nhich") {c.chot_max = std::atoi(next("--nhich").c_str());}
    else if (s == "--quet-khi-dung") {c.scan_stop_only = true;}
    else if (s == "--tag") {c.diem_tag = std::atoi(next("--tag").c_str());}
    else if (s == "--xa") {c.diem_xa = std::atof(next("--xa").c_str());}
    else if (s == "--lech") {c.diem_lech = std::atof(next("--lech").c_str());}
    else if (s == "--x") {c.diem_x = std::atof(next("--x").c_str());}
    else if (s == "--y") {c.diem_y = std::atof(next("--y").c_str());}
    else if (s == "--huong") {c.diem_huong = std::atof(next("--huong").c_str());}
    else if (s == "--cam-x") {c.cam_x = std::atof(next("--cam-x").c_str());}
    else if (s == "--luot") {c.rounds = std::atoi(next("--luot").c_str());}
    else if (s == "--ban-do") {c.map_name = next("--ban-do");}
    else if (s == "--ten") {c.explore_name = next("--ten");}
    else if (s == "--khong-camera") {c.camera = false; c.tags = false;}
    else if (s == "--khong-tag") {c.tags = false;}
    else if (s == "--khong-bao-ve-cpu") {c.cpu_guard = false;}
    else if (s == "--yes") {c.yes = true;}                        // chỉ dùng khi thử mô phỏng
    else if (s == "--lenh-nav") {c.nav_cmd = split_ws(next("--lenh-nav"));}           // chỉ dùng khi thử
    else if (s == "--lenh-loc") {c.loc_cmd = split_ws(next("--lenh-loc"));}
    else if (s == "--lenh-camera") {c.cam_cmd = split_ws(next("--lenh-camera"));}
    else if (s == "--lenh-explore") {c.explore_cmd = split_ws(next("--lenh-explore"));}
    else if (s == "--lenh-explorer") {c.explorer_cmd = split_ws(next("--lenh-explorer"));}
    else if (s == "--") {for (++i; i < a.size(); ++i) {c.explorer_extra.push_back(a[i]);}}
    else if (!s.empty() && s[0] != '-' && c.mode == "chay" && !ab_alias) {c.route.push_back(s);}
    else if (!s.empty() && s[0] != '-' && c.mode == "diem" && c.diem_name.empty()) {c.diem_name = s;}
    else if (!s.empty() && s[0] != '-') {c.map_name = s;}
    else {err = "không hiểu tuỳ chọn: " + s; return false;}
    if (!err.empty()) {return false;}
  }
  if (c.mode != "ghi" && c.mode != "chay" && c.mode != "auto" && c.mode != "hethong" && c.mode != "diem") {
    err = "không có chế độ '" + c.mode + "'";
    return false;
  }
  if (c.speed <= 0.0 || c.speed > 0.30) {err = "--toc-do phải trong (0, 0.30] m/s"; return false;}
  if (c.chot_max < 0 || c.chot_max > 5) {err = "--nhich phải trong [0, 5]"; return false;}
  if (c.mode == "chay" && c.route.size() == 1) {err = "lộ trình cần ít nhất 2 điểm (vd. agv chay A B C)"; return false;}
  if (std::isfinite(c.diem_xa) && (c.diem_xa < 0.15 || c.diem_xa > 2.4)) {err = "--xa phải trong [0.15, 2.4] m"; return false;}
  if (c.padding < 0.0 || c.padding > 0.20) {err = "--dem phải trong [0, 0.20] m"; return false;}
  if (c.rounds < 0 || c.rounds > 20) {err = "--luot phải trong [0, 20]"; return false;}
  if (c.goal_xy < 0.03 || c.goal_xy > 0.30) {err = "--sai-so phải trong [0.03, 0.30] m"; return false;}
  if (c.goal_yaw_deg < 2.0 || c.goal_yaw_deg > 30.0) {err = "--sai-so-goc phải trong [2, 30] độ"; return false;}
  return true;
}

// ------------------------------------------------------------------ thống kê
struct TagSeen {int n{0}; double dmin{1e9};};

struct LegStats
{
  std::string name, result;
  double t0{0}, t1{0}, err_cm{-1}, err_deg{-1}, path_m{0}, clear_min{1e9}, tag_err_cm{-1};
  int recoveries{0}, pauses{0};
  // chốt điểm bằng QR
  bool qr_tried{false};
  double qr_cm{-1}, qr_deg{-1}, qr_dxa{NAN}, qr_dlech{NAN}, qr_unc{NAN};
  int qr_moves{0};
  std::string qr_method, qr_note;
  std::map<int, TagSeen> tags;
  double cpu_sum{0}, cpu_max{0}, temp_max{-1};
  int cpu_n{0};
};

// ------------------------------------------------------------------ node ROS
struct GoalState
{
  std::mutex m;
  bool done{false};
  GoalHandle::SharedPtr handle;
  rclcpp_action::ResultCode code{rclcpp_action::ResultCode::UNKNOWN};
  bool is_done() {std::lock_guard<std::mutex> lk(m); return done;}
};

class AgvNode : public rclcpp::Node
{
public:
  AgvNode()
  : Node("agv_mission")
  {
    client = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    tf_buffer = std::make_shared<tf2_ros::Buffer>(get_clock(), tf2::durationFromSec(10.0));
    tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);
    auto latched = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    init_pub = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose", 10);
    tag_pub = create_publisher<std_msgs::msg::Bool>("/tag/enable", latched);
    mode_pub = create_publisher<std_msgs::msg::Int8>("/robot_mode", 10);
    marker_pub = create_publisher<visualization_msgs::msg::Marker>("/agv/he_thong/marker", 10);
    cpu_pub = create_publisher<std_msgs::msg::Float32>("/agv/he_thong/cpu", 10);
    temp_pub = create_publisher<std_msgs::msg::Float32>("/agv/he_thong/nhiet_do", 10);
    ram_pub = create_publisher<std_msgs::msg::Float32>("/agv/he_thong/ram", 10);
    status_pub = create_publisher<std_msgs::msg::String>("/agv/he_thong/trang_thai", 10);

    subs_.push_back(create_subscription<std_msgs::msg::String>(
        "/agv/loc_status", latched, [this](std_msgs::msg::String::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(mu);
          loc_status = m->data;
          loc_seen = true;
        }));
    subs_.push_back(create_subscription<std_msgs::msg::String>(
        "/agv/nav_gate_reason", latched, [this](std_msgs::msg::String::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(mu);
          gate_reason = m->data;
        }));
    subs_.push_back(create_subscription<std_msgs::msg::Bool>(
        "/agv/nav_gate_active", 10, [this](std_msgs::msg::Bool::ConstSharedPtr m) {
          gate_active = m->data;
          if (m->data) {gate_seen_true = true; gate_false_t = -1.0;} else if (gate_false_t < 0.0) {gate_false_t = now_s();}
        }));
    subs_.push_back(create_subscription<std_msgs::msg::Bool>(
        "/agv/nav_pause", 10, [this](std_msgs::msg::Bool::ConstSharedPtr m) {nav_pause = m->data;}));
    subs_.push_back(create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", 10, [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(mu);
          init_count += 1;
          init_last = Pose2{m->pose.pose.position.x, m->pose.pose.position.y, yaw_of(m->pose.pose.orientation)};
        }));
    subs_.push_back(create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/amcl_pose", latched, [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(mu);
          amcl = *m;
          amcl_t = now_s();
        }));
    subs_.push_back(create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", latched, [this](nav_msgs::msg::OccupancyGrid::SharedPtr m) {
          std::lock_guard<std::mutex> lk(mu);
          map = m;
          map_t = now_s();
        }));
    subs_.push_back(create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {on_scan(*m);}));
    subs_.push_back(create_subscription<vision_msgs::msg::Detection3DArray>(
        "/tag/detections", rclcpp::SensorDataQoS(),
        [this](vision_msgs::msg::Detection3DArray::ConstSharedPtr m) {on_tags(*m);}));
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

  void set_tags(bool on)
  {
    std_msgs::msg::Bool b;
    b.data = on;
    tag_pub->publish(b);
    tags_on = on;
  }

  void publish_initial(const NamedPose & p, double sxy = 0.10, double syaw_deg = 5.0)
  {
    geometry_msgs::msg::PoseWithCovarianceStamped m;
    m.header.frame_id = "map";
    m.pose.pose.position.x = p.x;
    m.pose.pose.position.y = p.y;
    m.pose.pose.orientation.z = std::sin(p.yaw / 2.0);
    m.pose.pose.orientation.w = std::cos(p.yaw / 2.0);
    m.pose.covariance[0] = sxy * sxy;
    m.pose.covariance[7] = sxy * sxy;
    m.pose.covariance[35] = std::pow(syaw_deg * M_PI / 180.0, 2);
    for (int i = 0; i < 3; ++i) {
      m.header.stamp = now();
      init_pub->publish(m);
      sleep_s(0.3);
    }
  }

  std::string get_loc_status()
  {
    std::lock_guard<std::mutex> lk(mu);
    return loc_status;
  }
  bool get_loc_seen()
  {
    std::lock_guard<std::mutex> lk(mu);
    return loc_seen;
  }
  std::pair<int, Pose2> get_init()
  {
    std::lock_guard<std::mutex> lk(mu);
    return {init_count, init_last};
  }
  std::string get_gate_reason()
  {
    std::lock_guard<std::mutex> lk(mu);
    return gate_reason;
  }
  double gate_false_for() const
  {
    const double t = gate_false_t;
    return t < 0.0 ? 0.0 : now_s() - t;
  }
  // σxy (m), σyaw (độ) của AMCL; nullopt = chưa có /amcl_pose
  std::optional<std::pair<double, double>> amcl_sigma()
  {
    std::lock_guard<std::mutex> lk(mu);
    if (amcl_t <= 0.0) {return std::nullopt;}
    const auto & c = amcl.pose.covariance;
    return std::make_pair(std::sqrt(std::max({c[0], c[7], 0.0})), deg(std::sqrt(std::max(c[35], 0.0))));
  }
  nav_msgs::msg::OccupancyGrid::SharedPtr get_map()
  {
    std::lock_guard<std::mutex> lk(mu);
    return map;
  }

  // khoảng cách từ (x, y) tới ô có vật gần nhất trên /map (m), tìm trong bán kính rmax
  double map_clearance(double x, double y, double rmax = 1.5)
  {
    auto m = get_map();
    if (!m) {return -1.0;}
    const double res = m->info.resolution;
    const int w = static_cast<int>(m->info.width), h = static_cast<int>(m->info.height);
    const int cx = static_cast<int>(std::floor((x - m->info.origin.position.x) / res));
    const int cy = static_cast<int>(std::floor((y - m->info.origin.position.y) / res));
    const int R = static_cast<int>(std::ceil(rmax / res));
    double best = rmax;
    for (int dy = -R; dy <= R; ++dy) {
      for (int dx = -R; dx <= R; ++dx) {
        const int ix = cx + dx, iy = cy + dy;
        if (ix < 0 || iy < 0 || ix >= w || iy >= h) {continue;}
        if (m->data[iy * w + ix] >= 65) {best = std::min(best, std::hypot(dx, dy) * res);}
      }
    }
    return best;
  }

  // ---- thống kê theo chặng (luồng điều khiển đọc/ghi qua leg_mu)
  void leg_begin(const std::string & name)
  {
    std::lock_guard<std::mutex> lk(leg_mu);
    leg = LegStats();
    leg.name = name;
    leg.t0 = now_s();
    leg_active = true;
  }
  LegStats leg_end()
  {
    std::lock_guard<std::mutex> lk(leg_mu);
    leg_active = false;
    leg.t1 = now_s();
    return leg;
  }
  void leg_cpu(double cpu, double temp)
  {
    std::lock_guard<std::mutex> lk(leg_mu);
    if (!leg_active) {return;}
    leg.cpu_sum += cpu;
    leg.cpu_n += 1;
    leg.cpu_max = std::max(leg.cpu_max, cpu);
    leg.temp_max = std::max(leg.temp_max, temp);
  }
  void leg_add_path(double d)
  {
    std::lock_guard<std::mutex> lk(leg_mu);
    if (leg_active) {leg.path_m += d;}
  }
  void leg_set(int recoveries, int pauses)
  {
    std::lock_guard<std::mutex> lk(leg_mu);
    leg.recoveries = std::max(leg.recoveries, recoveries);
    leg.pauses = pauses;
  }

  // ---- tag: ghi CSV + trung bình vị trí trên bản đồ theo ID
  void open_tag_log(const std::string & path)
  {
    std::lock_guard<std::mutex> lk(tag_mu);
    tag_csv.open(path);
    tag_csv << "thoi_gian,chang,xe_x,xe_y,xe_yaw_do,tag_id,khoang_cach_m,tag_map_x,tag_map_y\n";
  }
  std::string recent_tags(double window = 3.0)
  {
    std::lock_guard<std::mutex> lk(tag_mu);
    const double t = now_s();
    std::map<int, double> seen;
    for (const auto & r : tag_recent) {
      if (t - r.t <= window) {
        auto it = seen.find(r.id);
        if (it == seen.end() || r.d < it->second) {seen[r.id] = r.d;}
      }
    }
    if (seen.empty()) {return "chưa thấy";}
    std::string s;
    for (const auto & [id, d] : seen) {s += (s.empty() ? "" : ", ") + fmt("ID%d %.2fm", id, d);}
    return s;
  }
  std::map<int, std::array<double, 3>> tag_means()     // id -> (x, y, n)
  {
    std::lock_guard<std::mutex> lk(tag_mu);
    std::map<int, std::array<double, 3>> out;
    for (const auto & [id, s] : tag_sum) {out[id] = {s[0] / s[2], s[1] / s[2], s[2]};}
    return out;
  }

  rclcpp_action::Client<NavigateToPose>::SharedPtr client;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_pub;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr tag_pub;
  rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr mode_pub;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr cpu_pub, temp_pub, ram_pub;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub;
  std::mutex mu;
  std::string loc_status{"(chưa có)"}, gate_reason;
  bool loc_seen{false};
  int init_count{0};                 // số lần nhận /initialpose (RViz 2D Pose Estimate hoặc agv tự phát)
  Pose2 init_last;
  geometry_msgs::msg::PoseWithCovarianceStamped amcl;
  double amcl_t{0.0}, map_t{0.0};
  nav_msgs::msg::OccupancyGrid::SharedPtr map;
  std::atomic<bool> gate_active{false}, gate_seen_true{false}, nav_pause{false}, tags_on{false};
  std::atomic<double> gate_false_t{-1.0};
  // trạng thái chặng cho dashboard
  std::atomic<double> fb_remaining{-1.0};
  std::atomic<int> fb_recoveries{0};
  std::mutex leg_mu;
  LegStats leg;
  bool leg_active{false};
  std::string leg_label;

private:
  void on_scan(const sensor_msgs::msg::LaserScan & s)
  {
    if (!laser_tf_ok_ || laser_frame_ != s.header.frame_id) {
      try {
        auto t = tf_buffer->lookupTransform("base_link", s.header.frame_id, tf2::TimePointZero);
        lx_ = t.transform.translation.x;
        ly_ = t.transform.translation.y;
        lyaw_ = yaw_of(t.transform.rotation);
        laser_frame_ = s.header.frame_id;
        laser_tf_ok_ = true;
      } catch (const tf2::TransformException &) {
        return;
      }
    }
    const double c = std::cos(lyaw_), sn = std::sin(lyaw_);
    double best = 1e9;
    std::vector<Pt2> pts;
    pts.reserve(s.ranges.size());
    for (size_t i = 0; i < s.ranges.size(); ++i) {
      const double r = s.ranges[i];
      if (!std::isfinite(r) || r <= s.range_min || r >= s.range_max) {continue;}
      const double a = s.angle_min + i * s.angle_increment;
      const double px = r * std::cos(a), py = r * std::sin(a);
      const double bx = lx_ + c * px - sn * py, by = ly_ + sn * px + c * py;
      const double dx = std::max({BODY_X0 - bx, 0.0, bx - BODY_X1});
      const double dy = std::max({-BODY_Y - by, 0.0, by - BODY_Y});
      if (dx == 0.0 && dy == 0.0) {continue;}      // điểm nằm trong thân xe = chính xe, bỏ
      pts.push_back({bx, by});
      best = std::min(best, std::hypot(dx, dy));
    }
    {
      std::lock_guard<std::mutex> lk(scan_mu_);
      scans_.push_back({now_s(), std::move(pts)});
      while (scans_.size() > 40) {scans_.pop_front();}
    }
    std::lock_guard<std::mutex> lk(leg_mu);
    if (leg_active) {leg.clear_min = std::min(leg.clear_min, best);}
  }

  void on_tags(const vision_msgs::msg::Detection3DArray & m)
  {
    if (m.detections.empty()) {return;}
    const auto rp = robot_pose(0.0);
    for (const auto & d : m.detections) {
      if (d.results.empty()) {continue;}
      const auto & h = d.results[0];
      int id = -1;
      try {id = std::stoi(h.hypothesis.class_id.empty() ? d.id : h.hypothesis.class_id);} catch (...) {continue;}
      const auto & p = h.pose.pose.position;
      double dist = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
      for (const auto & r : d.results) {if (r.hypothesis.class_id == "distance_m") {dist = r.hypothesis.score;}}
      double mx = NAN, my = NAN;
      if (rp) {
        mx = rp->x + std::cos(rp->yaw) * p.x - std::sin(rp->yaw) * p.y;
        my = rp->y + std::sin(rp->yaw) * p.x + std::cos(rp->yaw) * p.y;
      }
      std::string leg_name;
      {
        std::lock_guard<std::mutex> lk(leg_mu);
        if (leg_active) {
          auto & ts = leg.tags[id];
          ts.n += 1;
          ts.dmin = std::min(ts.dmin, dist);
          leg_name = leg.name;
        }
      }
      std::lock_guard<std::mutex> lk(tag_mu);
      tag_recent.push_back({now_s(), id, dist, p.x, p.y});
      while (tag_recent.size() > 400) {tag_recent.pop_front();}
      if (rp && learn_ok && dist <= 2.0) {
        auto & l = learn_sum[id];
        l[0] += mx;
        l[1] += my;
        l[2] += 1.0;
      }
      if (rp && dist <= 2.5) {
        auto & s = tag_sum[id];
        s[0] += mx;
        s[1] += my;
        s[2] += 1.0;
      }
      if (tag_csv.is_open()) {
        tag_csv << stamp_str("%H:%M:%S") << "," << leg_name << ","
                << (rp ? fmt("%.3f,%.3f,%.1f", rp->x, rp->y, deg(rp->yaw)) : std::string(",,")) << "," << id
                << "," << fmt("%.3f", dist) << "," << (rp ? fmt("%.3f,%.3f", mx, my) : std::string(",")) << "\n";
        tag_csv.flush();
      }
    }
  }

  struct TagHit {double t; int id; double d; double bx; double by;};
  struct ScanPts {double t; std::vector<Pt2> pts;};
  std::mutex scan_mu_;
  std::deque<ScanPts> scans_;
  double cam_x_{0.57};       // tag_detector.launch.py: base_link -> camera_link x = 0.570
  bool cam_x_ok_{false};
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  bool laser_tf_ok_{false};
  std::string laser_frame_;
  double lx_{0}, ly_{0}, lyaw_{0};
  std::mutex tag_mu;
  std::ofstream tag_csv;
  std::deque<TagHit> tag_recent;
  std::map<int, std::array<double, 3>> tag_sum, learn_sum;

public:
  // các lần quét laser (điểm trong khung xe) từ thời điểm t0
  std::vector<std::vector<Pt2>> scans_since(double t0)
  {
    std::lock_guard<std::mutex> lk(scan_mu_);
    std::vector<std::vector<Pt2>> out;
    for (const auto & sc : scans_) {if (sc.t >= t0) {out.push_back(sc.pts);}}
    return out;
  }
  // camera đặt trước tâm trục bánh sau bao nhiêu mét (đọc TF base_link -> camera_link, không có thì 0,57)
  double cam_x()
  {
    if (!cam_x_ok_) {
      try {
        auto t = tf_buffer->lookupTransform("base_link", "camera_link", tf2::TimePointZero, tf2::durationFromSec(0.3));
        cam_x_ = t.transform.translation.x;
        cam_x_ok_ = true;
      } catch (const tf2::TransformException &) {}
    }
    return cam_x_;
  }
  std::atomic<bool> learn_ok{false};    // true: định vị đang tốt -> được học vị trí tag trên bản đồ
  // Trung bình vị trí từng tag trong khung base_link, từ thời điểm t0 (xe đứng yên)
  std::map<int, std::array<double, 3>> tag_obs(double t0)
  {
    std::lock_guard<std::mutex> lk(tag_mu);
    std::map<int, std::array<double, 3>> out;
    for (const auto & r : tag_recent) {
      if (r.t < t0) {continue;}
      auto & o = out[r.id];
      o[0] += r.bx;
      o[1] += r.by;
      o[2] += 1.0;
    }
    for (auto & [id, o] : out) {o[0] /= o[2]; o[1] /= o[2];}
    return out;
  }
  std::map<int, std::array<double, 3>> learned()
  {
    std::lock_guard<std::mutex> lk(tag_mu);
    std::map<int, std::array<double, 3>> out;
    for (const auto & [id, l] : learn_sum) {out[id] = {l[0] / l[2], l[1] / l[2], l[2]};}
    return out;
  }
};

// ------------------------------------------------------------------ chương trình
class Agv
{
public:
  Agv(std::shared_ptr<AgvNode> n, Config c)
  : n_(std::move(n)), c_(std::move(c)) {}

  int run()
  {
    if (c_.mode == "diem") {return mode_diem();}     // chỉ sửa file điểm, không bật gì
    if (!prepare()) {return 1;}
    std::thread mon([this]() {monitor_loop();});
    int code = 0;
    try {
      if (c_.mode == "hethong") {code = mode_hethong();}
      else if (c_.mode == "ghi") {code = mode_ghi();}
      else if (c_.mode == "chay") {code = mode_chay();}
      else if (c_.mode == "auto") {code = mode_auto();}
    } catch (const std::exception & e) {
      say(std::string("LỖI: ") + e.what());
      code = 1;
    }
    shutdown();
    mon_stop_ = true;
    mon.join();
    write_sys_summary();
    say("\nĐã lưu trong: " + c_.run_dir);
    return code;
  }

private:
  // ---------------------------------------------------------------- chuẩn bị chung
  bool prepare()
  {
    if (c_.mode == "hethong") {c_.camera = false; c_.tags = false;}
    c_.map_yaml = expand("~/agv_maps/" + c_.map_name + ".yaml");
    c_.points_path = expand("~/agv_maps/" + c_.map_name + "_diem.yaml");
    c_.run_dir = expand("~/agv_runs/" + c_.mode + "_" + stamp_str());
    ::mkdir(expand("~/agv_runs").c_str(), 0755);
    ::mkdir(c_.run_dir.c_str(), 0755);
    ::mkdir((c_.run_dir + "/logs").c_str(), 0755);
    sys_csv_.open(c_.run_dir + "/he_thong.csv");
    sys_csv_ << "thoi_gian,cpu,cpu0,cpu1,cpu2,cpu3,nhiet_do,ram_mb,ram_tong_mb,xung_mhz,tai_1p,throttled,tag_bat,chang\n";
    if (c_.tags) {n_->open_tag_log(c_.run_dir + "/tag_log.csv");}
    say("agv_mission v3.0 | chế độ: " + c_.mode + " | lưu kết quả: " + c_.run_dir);
    if (c_.mode == "ghi" || c_.mode == "chay") {
      mi_ = read_map_info(c_.map_yaml);
      if (!mi_.ok) {say("LỖI bản đồ: " + mi_.err + "  (bản đồ có trong ~/agv_maps: ls ~/agv_maps/*.yaml)"); return false;}
      say(fmt("Bản đồ: %s (%dx%d ô, %.3f m/ô)", c_.map_yaml.c_str(), mi_.w, mi_.h, mi_.res));
    }
    if (c_.mode == "chay") {
      std::string err;
      if (!reload_points(err)) {
        say("LỖI: " + err + ". Ghi điểm trước:  agv ghi " + c_.map_name + "   (hoặc agv diem C --tag 1 --xa 0.60)");
        return false;
      }
      if (c_.route.empty()) {for (const auto & p : pts_) {c_.route.push_back(p.name);}}
      if (c_.route.size() < 2) {say("LỖI: cần ít nhất 2 điểm trong " + c_.points_path + " (đang có " + join(point_names()) + ")."); return false;}
      for (const auto & r : c_.route) {
        if (!pt(r)) {say("LỖI: không có điểm " + r + " trong " + c_.points_path + " (đang có: " + join(point_names()) + ")."); return false;}
      }
      say("Lộ trình: " + route_str(build_plan_full()) + fmt(" | tốc độ %.2f m/s", c_.speed) +
        (c_.chot ? " | tới điểm: chốt bằng QR" : " | không chốt QR (--khong-chot)"));
      std::set<std::string> shown;
      for (const auto & r : c_.route) {
        if (!shown.insert(r).second) {continue;}
        const NamedPose & p = *pt(r);
        say(fmt("  %s: x=%.3f y=%.3f hướng %.1f°", p.name.c_str(), p.x, p.y, deg(p.yaw)) + qr_desc(p));
      }
    }
    return true;
  }

  // Có Nav2 / SLAM / camera chạy sẵn không (chạy chồng 2 bộ là nguy hiểm).
  std::set<std::string> node_names(double wait = 3.0)
  {
    std::set<std::string> out;
    const double t_end = now_s() + wait;
    while (now_s() < t_end && !g_stop) {
      for (const auto & full : n_->get_node_names()) {
        const auto p = full.rfind('/');
        out.insert(full.substr(p + 1));
      }
      sleep_s(0.3);
    }
    return out;
  }

  bool check_graph(bool need_controller)
  {
    say("Kiểm tra các node đang chạy ...");
    const auto names = node_names(3.0);
    std::vector<std::string> busy;
    for (const char * k : {"bt_navigator", "controller_server", "amcl", "slam_toolbox", "map_server", "explorer"}) {
      if (names.count(k)) {busy.push_back(k);}
    }
    if (!busy.empty()) {
      say("LỖI: đang có sẵn " + join(busy) + " chạy (Nav2 / SLAM / explorer cũ). Ctrl+C các terminal cũ rồi chạy lại "
          "(không được chạy chồng 2 bộ dẫn đường).");
      return false;
    }
    if (names.count("tag_detector_node")) {
      say("Camera (tag_detector_node) đang chạy sẵn: dùng luôn, không bật thêm.");
      camera_running_already_ = true;
    }
    if (need_controller && !names.count("robot_main_controller")) {
      say("LỖI: không thấy robot_main_controller. agv.service có chạy không?  systemctl status agv.service --no-pager");
      return false;
    }
    return true;
  }

  bool start_child(const std::string & name, std::vector<std::string> args)
  {
    Child ch;
    ch.name = name;
    ch.args = std::move(args);
    ch.log = c_.run_dir + "/logs/" + name + ".log";
    say("  bật " + name + ":  " + join(ch.args) + "   (log: logs/" + name + ".log)");
    if (!spawn(ch)) {say("LỖI: không chạy được " + name); return false;}
    kids_.push_back(ch);
    return true;
  }

  Child * kid(const std::string & name)
  {
    for (auto & k : kids_) {if (k.name == name) {return &k;}}
    return nullptr;
  }

  bool kid_alive(const std::string & name)
  {
    Child * k = kid(name);
    return k && alive(*k);
  }

  void report_dead(const std::string & name)
  {
    Child * k = kid(name);
    if (!k || !dead_reported_.insert(name).second) {return;}
    say("LỖI: tiến trình " + name + " đã tắt. 20 dòng cuối của " + k->log + ":\n" + tail_file(k->log, 20));
  }

  void start_camera()
  {
    if (!c_.camera || camera_running_already_) {return;}
    std::vector<std::string> cmd = c_.cam_cmd;
    if (cmd.empty()) {
      cmd = {"ros2", "launch", "my_robot_vision", "tag_detector.launch.py", "preview_enable:=true",
        "publish_tag_tf:=true"};
    }
    start_child("camera", cmd);
  }

  // Chỉ ghi đè vùng đệm thân xe. Bản đồ do localization.launch.py nạp (tham số map:=).
  void write_overrides(const std::string & path)
  {
    std::ofstream f(path);
    f << "# agv_mission: ghi đè tham số Nav2 cho lần chạy này\n"
      << "local_costmap:\n  local_costmap:\n    ros__parameters:\n      footprint_padding: "
      << fmt("%.3f", c_.padding) << "\n"
      << "global_costmap:\n  global_costmap:\n    ros__parameters:\n      footprint_padding: "
      << fmt("%.3f", c_.padding) << "\n";
    if (c_.tol_override) {
      // Chỉ khi người dùng gõ --sai-so / --sai-so-goc. Tên plugin theo log Nav2 trên xe (general_goal_checker).
      f << "controller_server:\n  ros__parameters:\n"
        << "    general_goal_checker:\n"
        << "      xy_goal_tolerance: " << fmt("%.3f", c_.goal_xy) << "\n"
        << "      yaw_goal_tolerance: " << fmt("%.3f", c_.goal_yaw_deg * M_PI / 180.0) << "\n";
    }
  }

  // Đọc dung sai đích đang dùng trong nav2_params_pi4.yaml (chỉ để in và cảnh báo, không sửa file).
  void read_nav2_goal_tol()
  {
    if (c_.tol_override) {return;}
    const char * env = std::getenv("AMENT_PREFIX_PATH");
    std::istringstream is(env ? env : "");
    std::string pre;
    while (std::getline(is, pre, ':')) {
      std::ifstream f(pre + "/share/agv_navigation/config/nav2_params_pi4.yaml");
      if (!f) {continue;}
      std::string line;
      bool got_xy = false, got_yaw = false;
      while (std::getline(f, line)) {
        double v = 0;
        if (!got_xy && std::sscanf(line.c_str(), " xy_goal_tolerance: %lf", &v) == 1) {c_.goal_xy = v; got_xy = true;}
        if (!got_yaw && std::sscanf(line.c_str(), " yaw_goal_tolerance: %lf", &v) == 1) {
          c_.goal_yaw_deg = v * 180.0 / M_PI;
          got_yaw = true;
        }
      }
      return;
    }
  }

  bool stack_alive()
  {
    for (const char * k : {"localization", "navigation"}) {
      if (kid(k) && !kid_alive(k)) {report_dead(k); return false;}
    }
    return true;
  }

  // Bước 1: map_server + AMCL với bản đồ đã chọn (localization.launch.py), camera.
  bool start_localization()
  {
    if (!check_graph(true)) {return false;}
    std::vector<std::string> cmd = c_.loc_cmd;
    if (cmd.empty()) {
      cmd = {"ros2", "launch", "agv_navigation", "localization.launch.py", "map:=" + c_.map_yaml};
    }
    if (!start_child("localization", cmd)) {return false;}
    start_camera();
    say("Chờ bản đồ + AMCL (thường 5-20 s) ...");
    if (!wait_map()) {print_states(); return false;}
    const std::string st = wait_active("localization", "amcl", 60.0);
    if (st != "active") {
      if (!g_stop) {say("LỖI: AMCL chưa bật (" + st + "). Xem logs/localization.log"); print_states();}
      return false;
    }
    say("AMCL sẵn sàng.");
    return true;
  }

  // /map đúng kích thước file bản đồ. Nếu map_server đang giữ bản đồ khác thì nạp lại bằng load_map.
  bool wait_map()
  {
    const double t0 = now_s();
    double last = t0;
    while (!g_stop) {
      if (!stack_alive()) {return false;}
      auto m = n_->get_map();
      if (m && static_cast<int>(m->info.width) == mi_.w && static_cast<int>(m->info.height) == mi_.h) {
        say(fmt("Đã có bản đồ %s: %dx%d ô.", c_.map_name.c_str(), mi_.w, mi_.h));
        return true;
      }
      if (m && now_s() - t0 > 10.0) {
        say(fmt("/map đang là bản đồ khác (%ux%u ô) - nạp lại %s.", m->info.width, m->info.height, c_.map_yaml.c_str()));
        return load_map();
      }
      if (now_s() - t0 > 60.0) {say("LỖI: quá 60 s chưa có /map. Xem logs/localization.log"); return false;}
      if (now_s() - last > 10.0) {last = now_s(); say(fmt("  ... %.0f s", now_s() - t0));}
      sleep_s(0.3);
    }
    return false;
  }

  std::string wait_active(const std::string & child, const std::string & node, double timeout)
  {
    const double t_end = now_s() + timeout;
    std::string st = "không thấy node";
    while (!g_stop && now_s() < t_end) {
      if (!stack_alive()) {return "tiến trình " + child + " đã tắt";}
      st = lifecycle_state(node, 2.0, 1.0);
      if (st == "active") {return st;}
      sleep_s(1.0);
    }
    return g_stop ? "ngừng" : st;
  }

  // Bước 2: đặt vị trí ban đầu. at != nullptr: agv tự phát tại điểm đó. Ngược lại: chờ RViz 2D Pose Estimate.
  bool set_initial_pose(const NamedPose * at)
  {
    // chờ AMCL đăng ký /initialpose để tin nhắn không bị mất (1 = chính agv đang nghe)
    const double t_sub = now_s() + 10.0;
    while (!g_stop && n_->init_pub->get_subscription_count() < 2 && now_s() < t_sub) {sleep_s(0.2);}
    if (at) {
      n_->publish_initial(*at);
      say(fmt("Đã đặt vị trí ban đầu tại %s (x=%.3f y=%.3f yaw=%.1f°).", at->name.c_str(), at->x, at->y, deg(at->yaw)));
    } else {
      // localization.launch.py có thể tự đặt vị trí từ poses (tọa độ phong_lab): KHÔNG tin, phải do người đặt + xác nhận.
      sleep_s(3.0);
      const int base = n_->get_init().first;
      say("\n>>> TRÊN RVIZ (laptop): bấm '2D Pose Estimate' (nút + nếu chưa có), click đúng chỗ xe đang đứng trên bản đồ,\n"
          "    giữ chuột kéo theo hướng đầu xe rồi thả. Vệt laser ĐỎ phải nằm trùng lên tường ĐEN của bản đồ.\n"
          "    Chưa trùng thì bấm lại 2D Pose Estimate (bao nhiêu lần cũng được). Trùng rồi mới gõ OK.");
      while (!g_stop) {
        if (!stack_alive()) {return false;}
        const std::string ans = ask_line("\nLaser đỏ đã trùng tường đen? Gõ OK (q = thoát): ");
        if (ans == "q" || ans == "Q" || g_stop) {return false;}
        if (ans != "OK" && ans != "ok" && ans != "Ok") {continue;}
        const auto [cnt, p] = n_->get_init();
        if (cnt == base) {
          say("  Chưa nhận 2D Pose Estimate nào từ RViz kể từ lúc hiện hướng dẫn. Bấm 2D Pose Estimate trên RViz trước.");
          continue;
        }
        if (!n_->robot_pose(1.0)) {say("  Chưa có TF map->base_link (AMCL chưa nhận vị trí). Bấm lại 2D Pose Estimate."); continue;}
        say(fmt("Vị trí từ RViz (lần bấm cuối): x=%.3f y=%.3f yaw=%.1f°.", p.x, p.y, deg(p.yaw)));
        break;
      }
      if (g_stop) {return false;}
    }
    // AMCL nhận vị trí thì phát TF map->odom
    const double t_end = now_s() + 20.0;
    while (!g_stop && now_s() < t_end) {
      if (!stack_alive()) {return false;}
      if (n_->robot_pose(0.2)) {return true;}
    }
    if (!g_stop) {say("LỖI: 20 s vẫn chưa có TF map->base_link sau khi đặt vị trí. Xem logs/localization.log"); print_states();}
    return false;
  }

  // Bước 3: Nav2 (controller, planner, bt_navigator, gate). Phải có TF map trước, nếu không costmap chờ mãi.
  bool start_navigation()
  {
    const std::string ov = c_.run_dir + "/nav2_overrides.yaml";
    write_overrides(ov);
    read_nav2_goal_tol();
    say(fmt("Dung sai đích%s: dừng cách điểm <= %.0f cm, xoay đúng hướng điểm ±%.1f°.",
      c_.tol_override ? " (ghi đè cho lần này)" : " (theo nav2_params_pi4.yaml)", c_.goal_xy * 100.0, c_.goal_yaw_deg));
    std::vector<std::string> cmd = c_.nav_cmd;
    if (cmd.empty()) {
      cmd = {"ros2", "launch", "agv_navigation", "navigation.launch.py", "speed:=" + fmt("%.2f", c_.speed),
        "nav2_overrides:=" + ov};
    }
    if (!start_child("navigation", cmd)) {return false;}
    return wait_nav2("navigation");
  }

  // Trạng thái lifecycle từng node, in ra khi có lỗi khởi động.
  void print_states()
  {
    std::string s = "Trạng thái các node:";
    for (const char * k : {"map_server", "amcl", "controller_server", "planner_server", "behavior_server",
        "bt_navigator", "velocity_smoother"})
    {
      s += std::string("\n    ") + k + ": " + lifecycle_state(k, 2.0, 0.5);
    }
    s += "\n    TF map->base_link: " + std::string(n_->robot_pose(0.5) ? "có" : "CHƯA CÓ");
    s += "\n    /map: " + std::string(n_->get_map() ? "có" : "CHƯA CÓ");
    s += "\n    định vị (gate): " + n_->get_loc_status();
    say(s);
  }

  bool wait_nav2(const std::string & child)
  {
    say("Chờ Nav2 khởi động (thường 30-60 s trên Pi) ...");
    const double t0 = now_s();
    double last = t0;
    while (!g_stop) {
      if (!kid_alive(child)) {report_dead(child); return false;}
      if (!stack_alive()) {return false;}
      if (n_->client->wait_for_action_server(std::chrono::milliseconds(500))) {break;}
      if (now_s() - t0 > 150.0) {
        say("LỖI: quá 150 s chưa thấy Nav2 (navigate_to_pose). Xem logs/" + child + ".log");
        print_states();
        return false;
      }
      if (now_s() - last > 10.0) {last = now_s(); say(fmt("  ... %.0f s", now_s() - t0));}
    }
    if (g_stop) {return false;}
    const std::string st = wait_active(child, "bt_navigator", 120.0);
    if (st != "active") {
      if (!g_stop) {say("LỖI: Nav2 chưa khởi động xong (bt_navigator: " + st + "). Xem logs/" + child + ".log"); print_states();}
      return false;
    }
    say(fmt("Nav2 sẵn sàng sau %.0f s.", now_s() - t0));
    return true;
  }

  std::string find_node(const std::string & wanted, double wait)
  {
    const double t_end = now_s() + wait;
    while (now_s() < t_end && !g_stop) {
      for (const auto & full : n_->get_node_names()) {
        const auto p = full.rfind('/');
        if (full.substr(p + 1) == wanted) {return full;}
      }
      sleep_s(0.3);
    }
    return "";
  }

  std::string lifecycle_state(const std::string & name, double timeout, double find_wait = 10.0)
  {
    const auto full = find_node(name, find_wait);
    if (full.empty()) {return "không thấy node";}
    auto cli = n_->create_client<lifecycle_msgs::srv::GetState>(full + "/get_state");
    const double t_end = now_s() + timeout;
    std::string label = "không trả lời";
    while (!g_stop && now_s() < t_end) {
      if (cli->wait_for_service(std::chrono::milliseconds(500))) {
        auto fut = cli->async_send_request(std::make_shared<lifecycle_msgs::srv::GetState::Request>());
        if (fut.wait_for(std::chrono::seconds(2)) == std::future_status::ready) {
          const auto s = fut.get()->current_state;
          label = s.label;
          if (s.id == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {return "active";}
        }
      }
      if (now_s() + 0.5 >= t_end) {break;}
      sleep_s(0.5);
    }
    return label;
  }

  bool load_map()
  {
    std::string srv;
    const double t_end = now_s() + 20.0;
    while (srv.empty() && now_s() < t_end && !g_stop) {
      for (const auto & [name, types] : n_->get_service_names_and_types()) {
        if (name.size() >= 9 && name.compare(name.size() - 9, 9, "/load_map") == 0 &&
          std::find(types.begin(), types.end(), "nav2_msgs/srv/LoadMap") != types.end())
        {
          srv = name;
          break;
        }
      }
      if (srv.empty()) {sleep_s(0.5);}
    }
    if (srv.empty()) {say("LỖI: không thấy dịch vụ load_map của map_server"); return false;}
    auto cli = n_->create_client<nav2_msgs::srv::LoadMap>(srv);
    if (!cli->wait_for_service(std::chrono::seconds(10))) {say("LỖI: " + srv + " không trả lời"); return false;}
    auto req = std::make_shared<nav2_msgs::srv::LoadMap::Request>();
    req->map_url = c_.map_yaml;
    say("Nạp bản đồ " + c_.map_yaml + " ...");
    auto fut = cli->async_send_request(req);
    if (fut.wait_for(std::chrono::seconds(30)) != std::future_status::ready) {say("LỖI: nạp bản đồ quá 30 s"); return false;}
    const auto res = fut.get()->result;
    if (res != nav2_msgs::srv::LoadMap::Response::RESULT_SUCCESS) {
      say(fmt("LỖI: map_server không nạp được bản đồ (mã %d)", static_cast<int>(res)));
      return false;
    }
    // xác nhận /map đúng kích thước file vừa nạp
    const double t2 = now_s() + 15.0;
    while (now_s() < t2 && !g_stop) {
      auto m = n_->get_map();
      if (m && static_cast<int>(m->info.width) == mi_.w && static_cast<int>(m->info.height) == mi_.h) {
        say(fmt("Đã nạp bản đồ: %dx%d ô.", mi_.w, mi_.h));
        return true;
      }
      sleep_s(0.2);
    }
    say("LỖI: /map chưa đổi sang bản đồ vừa nạp (kích thước khác). Xem logs/localization.log");
    return false;
  }

  // ---------------------------------------------------------------- hỏi người vận hành
  // Hỏi người vận hành. Trong lúc chờ gõ, dòng thông số vẫn hiện (thưa hơn) rồi in lại câu hỏi.
  std::string read_input(const std::string & q)
  {
    {
      std::lock_guard<std::mutex> lk(prompt_mu_);
      prompt_ = q;
    }
    {
      std::lock_guard<std::mutex> lk(out_mutex());
      std::cout << q << std::flush;
    }
    prompting_ = true;
    std::string ans;
    const bool got = static_cast<bool>(std::getline(std::cin, ans));
    prompting_ = false;
    if (!got || g_stop) {return "\x04";}
    while (!ans.empty() && (ans.back() == ' ' || ans.back() == '\r')) {ans.pop_back();}
    while (!ans.empty() && ans.front() == ' ') {ans.erase(ans.begin());}
    return ans;
  }

  bool ask_ok(const std::string & q)
  {
    if (c_.yes) {say(q + " OK (--yes)"); return true;}
    const std::string ans = read_input("\n" + q + " ");
    return ans == "OK" || ans == "ok" || ans == "Ok";
  }

  std::string ask_line(const std::string & q)
  {
    const std::string ans = read_input(q);
    return ans == "\x04" ? "q" : ans;
  }

  void print_pose()
  {
    const auto p = n_->robot_pose();
    const auto sg = n_->amcl_sigma();
    std::string s = "  vị trí: ";
    s += p ? fmt("x=%.3f y=%.3f yaw=%.1f°", p->x, p->y, deg(p->yaw)) : std::string("chưa có TF map->base_link");
    s += " | định vị (gate): " + n_->get_loc_status();
    s += sg ? fmt(" | AMCL σxy=%.1f cm σyaw=%.1f°", sg->first * 100.0, sg->second) : std::string(" | chưa có /amcl_pose");
    if (p) {s += fmt(" | cách vật gần nhất trên bản đồ %.2f m", n_->map_clearance(p->x, p->y));}
    say(s);
  }

  // ---------------------------------------------------------------- chế độ hethong
  int mode_hethong()
  {
    say("Chỉ xem thông số máy. Ctrl+C để thoát.");
    dash_period_ = 2.0;
    while (!g_stop) {sleep_s(0.2);}
    return 0;
  }

  // ---------------------------------------------------------------- vị trí tag trên bản đồ
  struct TagPos {double x, y; int n; std::string when;};
  std::string tags_path() const {return expand("~/agv_maps/" + c_.map_name + "_tags.yaml");}

  std::map<int, TagPos> load_tags()
  {
    std::map<int, TagPos> out;
    std::ifstream f(tags_path());
    std::string line;
    while (std::getline(f, line)) {
      int id = 0, n = 0;
      double x = 0, y = 0;
      char when[64] = "";
      if (line.empty() || line[0] == '#') {continue;}
      const int k = std::sscanf(line.c_str(), "%d: {x: %lf, y: %lf, n: %d, ghi_luc: \"%63[^\"]", &id, &x, &y, &n, when);
      if (k >= 3) {out[id] = {x, y, k >= 4 ? n : 1, when};}
    }
    return out;
  }

  void save_tags(const std::map<int, TagPos> & t)
  {
    const std::string path = tags_path(), tmp = path + ".tmp";
    {
      std::ifstream old(path);
      if (old) {std::ofstream(path + ".bak") << old.rdbuf();}
    }
    std::ofstream f(tmp);
    f << "# Vi tri tag tren ban do " << c_.map_yaml << " (agv_mission). id: x, y (m) khung map; n = so lan doc.\n";
    for (const auto & [id, p] : t) {
      f << fmt("%d: {x: %.4f, y: %.4f, n: %d, ghi_luc: \"%s\"}\n", id, p.x, p.y, p.n, p.when.c_str());
    }
    f.close();
    std::rename(tmp.c_str(), path.c_str());
  }

  // Tự định vị bằng tag. Đứng yên, đọc tag 3 s.
  //  - thấy >= 2 tag đã biết vị trí: tính đủ x, y, hướng.
  //  - thấy 1 tag + xe đứng trên một điểm mốc (A/B): vị trí ~ điểm mốc, hướng tính từ góc nhìn thấy tag.
  std::optional<NamedPose> tag_localize(const std::vector<NamedPose> & priors, std::string & why)
  {
    if (!c_.camera) {why = "không bật camera"; return std::nullopt;}
    const auto known = load_tags();
    if (known.empty()) {why = "chưa có file vị trí tag " + tags_path(); return std::nullopt;}
    n_->set_tags(true);
    say("Tự định vị bằng tag: xe đứng yên 4 s ...");
    sleep_s(1.0);
    const double t0 = now_s();
    sleep_s(3.0);
    if (g_stop) {why = "ngừng"; return std::nullopt;}
    const auto obs = n_->tag_obs(t0);
    std::vector<std::pair<std::array<double, 2>, std::array<double, 2>>> pairs;    // (map, base_link)
    std::string seen;
    for (const auto & [id, o] : obs) {
      seen += fmt("%sID%d×%.0f", seen.empty() ? "" : " ", id, o[2]);
      auto it = known.find(id);
      if (it == known.end() || o[2] < 5) {continue;}
      pairs.push_back({{it->second.x, it->second.y}, {o[0], o[1]}});
    }
    if (pairs.empty()) {
      why = obs.empty() ? "camera không thấy tag nào (đầu xe phải nhìn về tường có tag, cách <= 2,5 m)"
                        : "thấy " + seen + " nhưng chưa có vị trí trên bản đồ trong " + tags_path();
      return std::nullopt;
    }
    if (pairs.size() >= 2) {
      // 2D: hướng từ véc-tơ giữa 2 tag, vị trí trung bình
      const auto & a = pairs[0], & b = pairs[1];
      const double vmx = b.first[0] - a.first[0], vmy = b.first[1] - a.first[1];
      const double vbx = b.second[0] - a.second[0], vby = b.second[1] - a.second[1];
      if (std::fabs(std::hypot(vmx, vmy) - std::hypot(vbx, vby)) > 0.25) {
        why = "khoảng cách giữa 2 tag đo được khác bản đồ > 25 cm (file tag sai?)";
        return std::nullopt;
      }
      const double yaw = std::atan2(vmy, vmx) - std::atan2(vby, vbx);
      double x = 0, y = 0;
      for (const auto & [m, bb] : pairs) {
        x += m[0] - (std::cos(yaw) * bb[0] - std::sin(yaw) * bb[1]);
        y += m[1] - (std::sin(yaw) * bb[0] + std::cos(yaw) * bb[1]);
      }
      x /= pairs.size();
      y /= pairs.size();
      say(fmt("  định vị theo %zu tag (%s): x=%.3f y=%.3f hướng %.1f°", pairs.size(), seen.c_str(), x, y, deg(wrap(yaw))));
      return NamedPose{"tag", x, y, wrap(yaw), ""};
    }
    // 1 tag: thử từng điểm mốc
    const auto & [m, bb] = pairs[0];
    const double rb = std::hypot(bb[0], bb[1]);
    std::string tried;
    for (const auto & pr : priors) {
      const double rm = std::hypot(m[0] - pr.x, m[1] - pr.y);
      tried += fmt(" %s lệch %.2f m;", pr.name.c_str(), std::fabs(rm - rb));
      if (std::fabs(rm - rb) > 0.30) {continue;}
      const double yaw = wrap(std::atan2(m[1] - pr.y, m[0] - pr.x) - std::atan2(bb[1], bb[0]));
      const double x = m[0] - (std::cos(yaw) * bb[0] - std::sin(yaw) * bb[1]);
      const double y = m[1] - (std::sin(yaw) * bb[0] + std::cos(yaw) * bb[1]);
      const std::string lbl = pr.name == "AMCL" ? std::string("vị trí AMCL") : "băng keo " + pr.name;
      say(fmt("  định vị theo 1 tag (%s) + %s: x=%.3f y=%.3f hướng %.1f° (cách %s %.1f cm)", seen.c_str(),
        lbl.c_str(), x, y, deg(yaw), lbl.c_str(), 100.0 * std::hypot(x - pr.x, y - pr.y)));
      return NamedPose{pr.name + "(tag)", x, y, yaw, ""};
    }
    why = "chỉ thấy 1 tag (" + seen + ") và xe không đứng trên điểm mốc nào (" + tried + " cần <= 0,30 m)";
    return std::nullopt;
  }

  // Kiểm tra độc lập khi tới nơi: vị trí suy ra từ tag (dùng hướng AMCL) so với đích. -1 = không thấy tag.
  double tag_check_cm(const NamedPose & to)
  {
    if (!c_.camera || !n_->tags_on) {return -1.0;}
    const auto known = load_tags();
    const auto rp = n_->robot_pose();
    if (known.empty() || !rp) {return -1.0;}
    const double t0 = now_s();
    sleep_s(2.0);
    double x = 0, y = 0;
    int k = 0;
    for (const auto & [id, o] : n_->tag_obs(t0)) {
      auto it = known.find(id);
      if (it == known.end() || o[2] < 3) {continue;}
      x += it->second.x - (std::cos(rp->yaw) * o[0] - std::sin(rp->yaw) * o[1]);
      y += it->second.y - (std::sin(rp->yaw) * o[0] + std::cos(rp->yaw) * o[1]);
      ++k;
    }
    if (!k) {return -1.0;}
    return 100.0 * std::hypot(x / k - to.x, y / k - to.y);
  }

  // ---------------------------------------------------------------- điểm + lộ trình
  bool reload_points(std::string & err)
  {
    PointsFile pf(c_.points_path);
    if (!pf.load(err)) {return false;}
    pts_ = pf.all();
    if (pts_.empty()) {err = "file " + c_.points_path + " chưa có điểm nào"; return false;}
    return true;
  }
  const NamedPose * pt(const std::string & name) const
  {
    for (const auto & p : pts_) {if (p.name == name) {return &p;}}
    return nullptr;
  }
  std::vector<std::string> point_names() const
  {
    std::vector<std::string> v;
    for (const auto & p : pts_) {v.push_back(p.name);}
    return v;
  }
  static std::string route_str(const std::vector<std::string> & r)
  {
    std::string s;
    for (const auto & x : r) {s += (s.empty() ? "" : "->") + x;}
    return s;
  }
  // Lộ trình đầy đủ kể cả điểm xuất phát: A B C (+A khi --ve); --luot N: A B C A B C A ...
  std::vector<std::string> build_plan_full() const
  {
    const auto & R = c_.route;
    std::vector<std::string> plan;
    if (R.empty()) {return plan;}
    if (c_.rounds > 0) {
      plan.push_back(R[0]);
      for (int i = 0; i < c_.rounds; ++i) {
        for (size_t j = 1; j < R.size(); ++j) {plan.push_back(R[j]);}
        if (R.back() != R[0]) {plan.push_back(R[0]);}
      }
    } else {
      plan = R;
      if (c_.back && R.back() != R[0]) {plan.push_back(R[0]);}
    }
    return plan;
  }
  std::string qr_desc(const NamedPose & p)
  {
    if (!p.has_qr()) {return " | chưa có QR (chỉ đi theo bản đồ)";}
    std::string s = fmt(" | QR ID%d: camera cách QR %.2f m, QR lệch %+.2f m", p.tag, p.qx - n_->cam_x(), p.qy);
    s += std::isfinite(p.psi) ? fmt(", góc tường %.1f°", deg(p.psi)) : std::string(", góc tường ?");
    return s;
  }

  // ---------------------------------------------------------------- QR + LiDAR: đo, tính vị trí, chốt điểm
  struct QrObs
  {
    int tag{-1};
    double bx{NAN}, by{NAN};       // tag trong khung xe (m), trung bình
    int n{0};                      // số lần camera đọc được
    double psi{NAN}, psi_sd{NAN};  // góc bức tường trong khung xe (rad), độ lệch chuẩn
    int nfit{0};                   // số lần quét laser khớp được đường tường
    std::string wall_why;
  };

  // Xe đứng yên, đọc QR trong `dwell` giây + đo bức tường mang QR bằng LiDAR. want = ID cần (-1 = ID nào thấy nhiều nhất).
  // pred_psi, win: góc tường dự đoán (rad) và khoảng chấp nhận; NAN = không dự đoán.
  std::optional<QrObs> observe(int want, double dwell, std::string & why, double pred_psi = NAN, double win = NAN)
  {
    if (!c_.camera) {why = "không bật camera"; return std::nullopt;}
    const bool was_on = n_->tags_on;
    n_->set_tags(true);
    sleep_s(was_on ? 0.3 : 1.2);
    const double t0 = now_s();
    sleep_s(dwell);
    if (g_stop) {why = "ngừng"; return std::nullopt;}
    const auto obs = n_->tag_obs(t0);
    int id = -1;
    double nbest = 0;
    std::string seen;
    for (const auto & [k, o] : obs) {
      seen += fmt("%sID%d×%.0f", seen.empty() ? "" : " ", k, o[2]);
      if (want >= 0 && k != want) {continue;}
      if (o[2] > nbest) {nbest = o[2]; id = k;}
    }
    if (id < 0 || nbest < 4) {
      if (obs.empty()) {why = "camera không thấy QR nào (đầu xe phải nhìn về tường có QR, cách <= 2,5 m)";}
      else if (want >= 0 && id < 0) {why = fmt("không thấy QR ID%d (camera thấy %s)", want, seen.c_str());}
      else {why = "QR đọc chập chờn (" + seen + ")";}
      return std::nullopt;
    }
    QrObs q;
    q.tag = id;
    q.bx = obs.at(id)[0];
    q.by = obs.at(id)[1];
    q.n = static_cast<int>(nbest);
    std::vector<double> angs;
    std::string wwhy;
    // tường mang QR: đường thẳng đi qua chỗ QR (sai số camera ~ vài cm), dài >= 0,35 m, trong khoảng góc dự đoán (nếu có)
    for (const auto & pts : n_->scans_since(t0)) {
      const LineFit f = fit_line_near(pts, q.bx, q.by, 0.8, 0.025, 0.02, 0.30, true, 0.10, pred_psi, win);
      if (!f.ok) {wwhy = f.why; continue;}
      angs.push_back(f.ang);
    }
    if (angs.size() >= 3) {
      const auto [m, sd] = mean_line(angs);
      if (deg(sd) <= 2.0) {
        q.psi = m;
        q.psi_sd = sd;
        q.nfit = static_cast<int>(angs.size());
      } else {
        q.wall_why = fmt("góc tường đo dao động %.1f°", deg(sd));
      }
    } else {
      q.wall_why = wwhy.empty() ? "không có dữ liệu laser" : wwhy;
    }
    return q;
  }

  // Vị trí thật của xe, tính từ điểm P đã ghi (vị trí + QR + tường lúc ghi) và lần đo mới o.
  //  - hướng xe: góc tường mới so với lúc ghi (LiDAR, chính xác nhất); không có thì hướng AMCL; không có nữa thì góc nhìn QR
  //  - vị trí: QR lúc ghi nằm ở T = P + R(P.yaw)*(qr_x, qr_y) trên bản đồ; xe = T - R(hướng)*(QR đo được)
  NamedPose pose_from_obs(const NamedPose & P, const QrObs & o, std::optional<double> amcl_yaw, std::string & method)
  {
    const double c0 = std::cos(P.yaw), s0 = std::sin(P.yaw);
    const double Tx = P.x + c0 * P.qx - s0 * P.qy, Ty = P.y + s0 * P.qx + c0 * P.qy;
    double th;
    if (std::isfinite(o.psi) && std::isfinite(P.psi)) {
      th = P.yaw + diff_line(P.psi, o.psi);
      method = "QR + tường (LiDAR)";
    } else if (amcl_yaw) {
      th = *amcl_yaw;
      method = "QR + hướng AMCL";
    } else {
      th = P.yaw + (std::atan2(P.qy, P.qx) - std::atan2(o.by, o.bx));
      method = "QR (góc nhìn)";
    }
    NamedPose e;
    e.name = P.name + "(QR)";
    e.yaw = wrap(th);
    pose_from_tag(Tx, Ty, o.bx, o.by, e.yaw, e.x, e.y);
    return e;
  }

  struct DockRes
  {
    bool tried{false}, measured{false}, ok{false};
    double e_cm{-1}, e_deg{-1}, dxa{NAN}, dlech{NAN};
    double unc_cm{NAN};          // khi hướng lấy theo AMCL: sai số có thể thêm = khoảng cách tới QR x độ lệch chuẩn hướng AMCL
    int moves{0};
    std::string method, note;
  };

  // Chốt điểm: đo QR + tường, so với lúc ghi -> biết xe lệch bao nhiêu. Lệch thì chỉnh AMCL theo QR rồi gửi lại goal
  // tới điểm (Nav2 nhích xe, vẫn qua gate). Lặp tối đa chot_max lần.
  DockRes dock(const NamedPose & P)
  {
    DockRes r;
    if (!c_.chot) {r.note = "tắt chốt QR"; return r;}
    if (!c_.camera) {r.note = "không bật camera"; return r;}
    if (!P.has_qr()) {r.note = "điểm chưa có QR"; return r;}
    r.tried = true;
    for (int k = 0; !g_stop; ++k) {
      std::string why;
      const auto am0 = n_->robot_pose();
      const double pred = (am0 && std::isfinite(P.psi)) ? norm_line(P.psi + wrap(P.yaw - am0->yaw)) : NAN;
      const auto o = observe(P.tag, 1.5, why, pred, 15.0 * M_PI / 180.0);
      if (!o) {r.note = why; say("    chốt QR: " + why); break;}
      const auto am = n_->robot_pose();
      std::string method;
      const NamedPose est = pose_from_obs(P, *o, am ? std::optional<double>(am->yaw) : std::nullopt, method);
      r.measured = true;
      r.method = method;
      r.e_cm = 100.0 * std::hypot(est.x - P.x, est.y - P.y);
      r.e_deg = deg(std::fabs(wrap(est.yaw - P.yaw)));
      r.dxa = 100.0 * (o->bx - P.qx);
      r.dlech = 100.0 * (o->by - P.qy);
      r.unc_cm = NAN;
      if (method == "QR + hướng AMCL") {
        const auto sg = n_->amcl_sigma();
        const double syaw = sg ? std::max(sg->second, 1.0) : 3.0;       // độ
        r.unc_cm = 100.0 * std::hypot(o->bx, o->by) * syaw * M_PI / 180.0;
      }
      const std::string goc = (std::isfinite(o->psi) && std::isfinite(P.psi)) ?
        fmt(", tường xoay %+.1f°", deg(diff_line(o->psi, P.psi))) :
        (std::isfinite(o->psi) ? std::string() : ", không đo được tường (" + o->wall_why + ")");
      say(fmt("    chốt QR ID%d: camera cách QR %.2f m (lúc ghi %.2f), QR lệch %+.2f m (lúc ghi %+.2f)%s", o->tag,
        o->bx - n_->cam_x(), P.qx - n_->cam_x(), o->by, P.qy, goc.c_str()));
      say(fmt("      => xe cách điểm %s %.1f cm, lệch hướng %.1f°  [%s%s]", P.name.c_str(), r.e_cm, r.e_deg, method.c_str(),
        std::isfinite(r.unc_cm) ? fmt(", có thể sai thêm ±%.0f cm vì hướng lấy theo AMCL", r.unc_cm).c_str() : ""));
      if (am) {
        const double da = 100.0 * std::hypot(am->x - est.x, am->y - est.y), dy = deg(std::fabs(wrap(am->yaw - est.yaw)));
        if (da > 40.0 || dy > 20.0) {
          // QR và AMCL khác nhau quá nhiều: nhiều khả năng đọc nhầm (QR khác, điểm ghi sai) -> không chỉnh, không nhích
          say(fmt("      KHÔNG chỉnh: QR khác AMCL %.0f cm, %.0f° (quá 40 cm / 20°). Kiểm tra QR ở điểm %s, hoặc ghi lại điểm.",
            da, dy, P.name.c_str()));
          r.note = "QR khác AMCL quá nhiều";
          break;
        }
        if (da > 2.0 || dy > 1.0) {
          n_->publish_initial(est, 0.03, 2.0);
          say(fmt("      chỉnh AMCL theo QR (AMCL đang lệch %.1f cm, %.1f°)", da, dy));
          sleep_s(0.6);
        }
      }
      if (r.e_cm <= c_.chot_ok_cm && r.e_deg <= 2.0) {r.ok = true; r.note = "đạt"; break;}
      if (r.e_cm <= c_.goal_xy * 100.0 * 0.9 && r.e_deg <= c_.goal_yaw_deg * 0.9) {
        r.ok = true;
        r.note = "trong dung sai Nav2";      // Nav2 không nhích được nhỏ hơn dung sai đích
        break;
      }
      if (k >= c_.chot_max) {r.note = fmt("đã nhích %d lần", r.moves); break;}
      say(fmt("      nhích lại tới điểm %s ...", P.name.c_str()));
      if (!nudge(P)) {r.note = "nhích không được"; break;}
      ++r.moves;
    }
    return r;
  }

  // Goal ngắn tới P (dùng khi chốt điểm). Không gửi 0x01 khi thôi (để gate không tưởng App giữ quyền).
  bool nudge(const NamedPose & P)
  {
    auto gs = send(P);
    const double t0 = now_s();
    while (true) {
      if (g_stop) {cancel(gs); return false;}
      if (gs->is_done()) {
        std::lock_guard<std::mutex> lk(gs->m);
        if (gs->code != rclcpp_action::ResultCode::SUCCEEDED) {say(fmt("      Nav2 không nhích được (mã %d)", static_cast<int>(gs->code)));}
        return gs->code == rclcpp_action::ResultCode::SUCCEEDED;
      }
      if ((!n_->gate_seen_true && now_s() - t0 > 4.0) || (n_->gate_seen_true && !n_->gate_active && n_->gate_false_for() > 1.0)) {
        cancel(gs, false);
        say("      gate chặn: " + n_->get_gate_reason());
        return false;
      }
      if (now_s() - t0 > 40.0) {cancel(gs, false); say("      quá 40 s"); return false;}
      sleep_s(0.1);
    }
  }

  // Lệnh "qr": đo QR ở chỗ xe đang đứng, so với điểm gần nhất (không chạy, không sửa gì)
  void check_qr_here()
  {
    const auto am = n_->robot_pose();
    const NamedPose * best = nullptr;
    double bd = 1e9;
    for (const auto & p : pts_) {
      if (!p.has_qr()) {continue;}
      const double d = am ? std::hypot(am->x - p.x, am->y - p.y) : 0.0;
      if (d < bd) {bd = d; best = &p;}
    }
    if (!best) {say("  chưa có điểm nào kèm QR (ghi điểm bằng agv ghi khi camera thấy QR)"); return;}
    std::string why;
    const double pred = (am && std::isfinite(best->psi)) ? norm_line(best->psi + wrap(best->yaw - am->yaw)) : NAN;
    const auto o = observe(best->tag, 1.5, why, pred, 15.0 * M_PI / 180.0);
    if (!o) {say("  " + why); return;}
    std::string method;
    const NamedPose est = pose_from_obs(*best, *o, am ? std::optional<double>(am->yaw) : std::nullopt, method);
    say(fmt("  QR ID%d: camera cách QR %.2f m, QR lệch %+.2f m%s", o->tag, o->bx - n_->cam_x(), o->by,
      std::isfinite(o->psi) ? fmt(", góc tường %.1f°", deg(o->psi)).c_str() : ""));
    say(fmt("  theo QR, xe cách điểm %s %.1f cm, lệch hướng %.1f° [%s]", best->name.c_str(),
      100.0 * std::hypot(est.x - best->x, est.y - best->y), deg(std::fabs(wrap(est.yaw - best->yaw))), method.c_str()));
    if (am) {
      say(fmt("  AMCL lệch QR %.1f cm, %.1f°", 100.0 * std::hypot(am->x - est.x, am->y - est.y),
        deg(std::fabs(wrap(am->yaw - est.yaw)))));
    }
  }

  // ---------------------------------------------------------------- chế độ ghi điểm
  int mode_ghi()
  {
    if (!start_localization()) {return 1;}
    sleep_s(3.0);                                   // bỏ qua vị trí launch tự đặt (poses phong_lab)
    {
      std::string e0;
      reload_points(e0);
      bool done = false;
      std::string why;
      // 1) đứng ở một điểm đã ghi kèm QR: tính vị trí từ QR + tường của điểm đó
      if (const auto o = observe(-1, 2.0, why)) {
        const NamedPose * bestp = nullptr;
        NamedPose best;
        double bd = 1e9;
        std::string bm;
        for (const auto & P : pts_) {
          if (!P.has_qr() || P.tag != o->tag) {continue;}
          std::string m;
          const NamedPose e = pose_from_obs(P, *o, std::nullopt, m);
          const double d = std::hypot(e.x - P.x, e.y - P.y);
          if (d < bd) {bd = d; best = e; bestp = &P; bm = m;}
        }
        if (bestp && bd <= 1.0) {
          say(fmt("  định vị theo QR ID%d của điểm %s (%s): x=%.3f y=%.3f hướng %.1f° (cách điểm %s %.1f cm)", o->tag,
            bestp->name.c_str(), bm.c_str(), best.x, best.y, deg(best.yaw), bestp->name.c_str(), 100.0 * bd));
          done = set_initial_pose(&best);
        }
      }
      // 2) file vị trí tag (v2)
      if (!done) {
        auto tp = tag_localize(pts_, why);
        if (tp) {done = set_initial_pose(&*tp);} else {say("Không tự định vị được bằng QR: " + why);}
      }
      if (done) {say("Đã tự đặt vị trí theo QR. Xem RViz: laser đỏ phải trùng tường đen (lệch thì bấm 2D Pose Estimate).");}
      if (!done && !set_initial_pose(nullptr)) {return 1;}
    }
    ghi_ready_ = true;
    if (!start_navigation()) {
      if (g_stop || !stack_alive()) {return 1;}
      say("CHÚ Ý: Nav2 chưa chạy được - vẫn ghi điểm được, nhưng lái xe bằng App (không dùng 2D Goal Pose).");
    }
    if (c_.tags) {n_->set_tags(true);}
    PointsFile pf(c_.points_path);
    std::string err;
    pf.load(err);
    say("\n===== GHI ĐIỂM trên bản đồ " + c_.map_name + " (file " + c_.points_path + ") =====\n"
        "1. Xem RViz: laser (chấm đỏ) phải trùng tường trên bản đồ. Lệch thì bấm lại '2D Pose Estimate' bất cứ lúc nào.\n"
        "2. Lái xe 1-2 m có rẽ (RViz '2D Goal Pose' hoặc App) cho AMCL chắc vị trí, rồi đưa xe về ĐÚNG băng keo A,\n"
        "   đầu xe đúng hướng sẽ dùng khi chạy. Xe đứng yên rồi gõ A. Làm tương tự với B.\n"
        "Lệnh: A | B | C | <tên khác> = ghi điểm tại chỗ xe đứng, kèm QR + tường camera/LiDAR thấy (xe đứng YÊN, camera\n"
        "      nhìn thấy QR của điểm đó) | qr = đo QR, so với điểm gần nhất | xem = vị trí hiện tại | q = thoát");
    for (const auto & p : pf.all()) {
      say(fmt("  (đang có) %s: x=%.3f y=%.3f yaw=%.1f°  ghi lúc %s", p.name.c_str(), p.x, p.y, deg(p.yaw), p.when.c_str()));
    }
    dash_period_ = 10.0;
    while (!g_stop) {
      if (!stack_alive()) {return 1;}
      const std::string cmd = ask_line("\n[ghi] lệnh (A / B / C / qr / xem / q): ");
      if (cmd == "q" || cmd == "Q" || g_stop) {break;}
      if (cmd.empty()) {continue;}
      if (cmd == "xem") {print_pose(); continue;}
      if (cmd == "qr") {check_qr_here(); continue;}
      const std::string nm = cmd.rfind("dat ", 0) == 0 ? cmd.substr(4) : cmd;      // "dat A" (v2.3) = "A"
      if (!valid_point_name(nm)) {say("  tên điểm chỉ gồm chữ, số, dấu _ (vd. A, B, C1)"); continue;}
      record_point(pf, nm);
    }
    ghi_ready_ = false;
    n_->learn_ok = false;
    save_learned_tags();
    std::string e3;
    reload_points(e3);
    say("\nCác điểm trong " + c_.points_path + ":");
    for (const auto & p : pts_) {say(fmt("  %s: x=%.3f y=%.3f hướng %.1f°", p.name.c_str(), p.x, p.y, deg(p.yaw)) + qr_desc(p));}
    if (pts_.size() >= 2) {say("Giờ chạy được:  agv chay   (hoặc chọn lộ trình: agv chay " + join(point_names()) + ")");}
    return 0;
  }

  static bool valid_point_name(const std::string & n)
  {
    return !n.empty() && n.size() <= 20 &&
           std::all_of(n.begin(), n.end(), [](char ch) {return std::isalnum(static_cast<unsigned char>(ch)) || ch == '_';});
  }

  // Lưu vị trí tag học được trong lúc ghi (định vị tốt). Tag mới hoặc có nhiều lần đọc hơn thì ghi đè.
  void save_learned_tags()
  {
    auto t = load_tags();
    bool changed = false;
    for (const auto & [id, l] : n_->learned()) {
      if (l[2] < 20) {continue;}
      auto it = t.find(id);
      if (it != t.end() && it->second.n > l[2] * 2) {continue;}
      if (it != t.end()) {
        say(fmt("  tag ID%d: (%.3f, %.3f) -> (%.3f, %.3f), lệch %.1f cm", id, it->second.x, it->second.y, l[0], l[1],
          100.0 * std::hypot(l[0] - it->second.x, l[1] - it->second.y)));
      } else {
        say(fmt("  tag ID%d mới: (%.3f, %.3f) từ %.0f lần đọc", id, l[0], l[1], l[2]));
      }
      t[id] = {l[0], l[1], static_cast<int>(l[2]), stamp_str("%Y-%m-%d %H:%M:%S")};
      changed = true;
    }
    if (changed) {save_tags(t); say("Đã lưu vị trí tag vào " + tags_path());}
  }

  void record_point(PointsFile & pf, const std::string & name)
  {
    const std::string ls = n_->get_loc_status();
    if (!n_->get_loc_seen()) {
      say("  CHÚ Ý: không có /agv/loc_status (gate chưa chạy) - chỉ kiểm tra bằng độ chắc của AMCL.");
    } else if (ls != "OK") {say("  KHÔNG GHI: định vị chưa OK (" + ls + "). Đặt lại vị trí bằng 2D Pose Estimate, lái thêm 1-2 m."); return;}
    const auto sg = n_->amcl_sigma();
    if (!sg) {say("  KHÔNG GHI: chưa có /amcl_pose (AMCL chưa có vị trí ban đầu)."); return;}
    if (sg->first > 0.15 || sg->second > 8.0) {
      say(fmt("  KHÔNG GHI: AMCL chưa chắc (σxy=%.1f cm, σyaw=%.1f°; cần <= 15 cm, 8°). Lái xe 1-2 m có rẽ rồi quay lại.",
        sg->first * 100.0, sg->second));
      return;
    }
    // trung bình TF trong 2 s, xe phải đứng yên
    std::vector<Pose2> v;
    const double t_end = now_s() + 2.0;
    while (now_s() < t_end && !g_stop) {
      if (auto p = n_->robot_pose(0.1)) {v.push_back(*p);}
      sleep_s(0.1);
    }
    if (v.size() < 10) {say("  KHÔNG GHI: không đọc được TF map->base_link"); return;}
    double mx = 0, my = 0, sc = 0, ss = 0;
    for (const auto & p : v) {mx += p.x; my += p.y; sc += std::cos(p.yaw); ss += std::sin(p.yaw);}
    mx /= v.size();
    my /= v.size();
    const double myaw = std::atan2(ss, sc);
    double spread = 0, yspread = 0;
    for (const auto & p : v) {
      spread = std::max(spread, std::hypot(p.x - mx, p.y - my));
      yspread = std::max(yspread, std::fabs(wrap(p.yaw - myaw)));
    }
    if (spread > 0.03 || deg(yspread) > 2.0) {say("  KHÔNG GHI: xe đang di chuyển. Cho xe đứng yên rồi gõ lại."); return;}
    if (sg->first > 0.10 || sg->second > 5.0) {
      say(fmt("  CHÚ Ý: AMCL σxy=%.1f cm σyaw=%.1f° (tốt nhất <= 10 cm, 5°).", sg->first * 100.0, sg->second));
    }
    const double clr = n_->map_clearance(mx, my);
    NamedPose np{name, mx, my, myaw, stamp_str("%Y-%m-%d %H:%M:%S")};
    // QR + tường nhìn thấy ở đúng chỗ này: dùng để chốt điểm mỗi lần tới
    std::string why;
    const auto o = observe(-1, 1.5, why);
    if (o) {
      np.tag = o->tag;
      np.qx = o->bx;
      np.qy = o->by;
      np.psi = o->psi;
    }
    pf.set(np);
    std::string err;
    if (!pf.save(c_.map_yaml, err)) {say("  LỖI ghi file: " + err); return;}
    say(fmt("  ĐÃ GHI %s: x=%.3f y=%.3f hướng %.1f° (từ %zu mẫu) vào %s", name.c_str(), mx, my, deg(myaw), v.size(),
      c_.points_path.c_str()));
    if (o) {
      say(fmt("  + QR ID%d: camera cách QR %.2f m, QR lệch %+.2f m (dương = bên trái xe)", o->tag, o->bx - n_->cam_x(), o->by) +
        (std::isfinite(o->psi) ? fmt(", góc tường %.1f° (LiDAR, %d lần quét)", deg(o->psi), o->nfit) :
                                 ", góc tường: không đo được (" + o->wall_why + ") - chốt điểm sẽ dùng hướng AMCL"));
    } else {
      say("  CHÚ Ý: không có QR (" + why + "). Điểm " + name + " sẽ chỉ đi theo bản đồ, không chốt bằng QR được.");
    }
    std::string e2;
    reload_points(e2);
    if (clr >= 0 && clr < 0.70) {
      say(fmt("  CHÚ Ý: chỗ này cách vật trên bản đồ %.2f m (< 0.70 m) - xe khó xoay tại chỗ ở đây.", clr));
    }
  }

  // ---------------------------------------------------------------- chế độ chạy lộ trình (A -> B -> C ...)
  int mode_chay()
  {
    if (!start_localization()) {return 1;}
    sleep_s(3.0);                                   // bỏ qua vị trí launch tự đặt (poses phong_lab)
    const int init_base = n_->get_init().first;
    NamedPose P0 = *pt(c_.route[0]);
    say(fmt("Điểm xuất phát %s: x=%.3f y=%.3f hướng %.0f°", P0.name.c_str(), P0.x, P0.y, deg(P0.yaw)) + qr_desc(P0) +
      ".\nĐặt xe trên băng keo " + P0.name + (P0.has_qr() ? ", camera nhìn thấy QR của điểm này." : "."));
    if (!ask_ok("Xe đã đứng trên băng keo " + P0.name + "? Gõ OK để tự định vị (camera đọc QR):")) {say("Không gõ OK - dừng."); return 1;}
    std::optional<NamedPose> start;
    std::string why;
    if (P0.has_qr()) {
      if (const auto o = observe(P0.tag, 2.0, why, P0.psi, 25.0 * M_PI / 180.0)) {
        std::string method;
        NamedPose est = pose_from_obs(P0, *o, std::nullopt, method);
        const double dd = std::hypot(est.x - P0.x, est.y - P0.y), da = deg(std::fabs(wrap(est.yaw - P0.yaw)));
        say(fmt("  định vị theo QR ID%d (%s): x=%.3f y=%.3f hướng %.1f° - cách điểm %s %.1f cm, lệch hướng %.1f°", o->tag,
          method.c_str(), est.x, est.y, deg(est.yaw), P0.name.c_str(), 100.0 * dd, da));
        if (dd > 0.30 || da > 20.0) {say("  CHÚ Ý: xe chưa đứng đúng điểm " + P0.name + " - chặng đầu sẽ đưa xe về " + P0.name + ".");}
        start = est;
      } else {
        say("  Không đọc được QR của điểm " + P0.name + ": " + why);
      }
    }
    if (!start) {
      // bản cũ (v2): file vị trí tag, rồi điểm trong file
      start = tag_localize({P0}, why);
      if (start) {
        const double da = deg(std::fabs(wrap(start->yaw - P0.yaw)));
        if (da > 20.0) {
          say(fmt("  CHÚ Ý: hướng xe đang đứng (%.0f°) khác hướng điểm %s trong file (%.0f°) %.0f°.", deg(start->yaw),
            P0.name.c_str(), deg(P0.yaw), da));
          const std::string ans = ask_line(fmt("  Lưu hướng %.0f° (như xe đang đứng) làm hướng của điểm %s? Gõ C = có, K = không: ",
            deg(start->yaw), P0.name.c_str()));
          if (ans == "C" || ans == "c") {
            PointsFile pf(c_.points_path);
            std::string e;
            if (pf.load(e)) {
              NamedPose na = P0;
              na.yaw = start->yaw;
              na.when = stamp_str("%Y-%m-%d %H:%M:%S") + " (huong theo tag)";
              pf.set(na);
              if (pf.save(c_.map_yaml, e)) {reload_points(e); P0 = na; say("  Đã lưu hướng mới cho điểm " + P0.name + ".");}
              else {say("  LỖI lưu: " + e);}
            }
          }
        }
      } else {
        say("Không tự định vị được bằng QR: " + why + "\n  -> dùng điểm " + P0.name + " trong file (đầu xe phải đúng hướng lúc ghi).");
        while (true) {
          const auto [cnt, rp] = n_->get_init();
          if (cnt == init_base || c_.yes) {break;}
          const double dd = std::hypot(rp.x - P0.x, rp.y - P0.y), da = deg(std::fabs(wrap(rp.yaw - P0.yaw)));
          if (dd <= 0.30 && da <= 30.0) {break;}
          say(fmt("  CHÚ Ý: vị trí bạn vừa bấm trên RViz (x=%.2f y=%.2f hướng %.0f°) lệch điểm %s %.2f m, %.0f°.\n"
            "  Xe thật đang KHÔNG đứng như điểm %s. Đặt lại xe cho đúng rồi gõ OK, hoặc gõ q để thoát.",
            rp.x, rp.y, deg(rp.yaw), P0.name.c_str(), dd, da, P0.name.c_str()));
          const std::string again = ask_line("  Đã đặt lại xe đúng " + P0.name + "? Gõ OK (q = thoát): ");
          if (again == "OK" || again == "ok" || again == "Ok") {break;}
          return 1;
        }
        start = P0;
      }
    }
    if (!set_initial_pose(&*start)) {return 1;}
    if (!start_navigation()) {return 1;}
    say("Chờ định vị xác nhận (laser khớp bản đồ) ...");
    if (!wait_localized(*start, 25.0)) {
      // Không thoát ngay: cho người vận hành sửa bằng RViz.
      while (!g_stop) {
        const std::string a = ask_line("\nSửa: trên RViz bấm 2D Pose Estimate đúng chỗ xe đứng cho laser đỏ trùng tường đen, "
          "rồi gõ OK (q = thoát): ");
        if (a == "q" || a == "Q" || g_stop) {return 1;}
        if (a != "OK" && a != "ok" && a != "Ok") {continue;}
        const double t_end = now_s() + 8.0;
        while (!g_stop && now_s() < t_end && n_->get_loc_status() != "OK") {sleep_s(0.3);}
        if (n_->get_loc_status() == "OK") {say("Định vị OK."); break;}
        say("  Gate vẫn báo: " + n_->get_loc_status());
      }
      if (g_stop) {return 1;}
    }
    if (c_.tags && !c_.scan_stop_only) {n_->set_tags(true); say("Đã bật dò QR.");}
    const std::vector<std::string> plan = build_plan_full();
    if (!ask_ok("AN TOÀN: xe sẽ TỰ CHẠY " + route_str(plan) + fmt(" ở %.2f m/s", c_.speed) +
      (c_.speed > 0.15 ? " (gấp đôi bản cũ)" : "") + ". Không có người đứng trên đường đi, người cầm nút dừng đi theo, "
      "App lái đã Disconnect. Gõ OK để chạy:"))
    {
      say("Không gõ OK - dừng.");
      return 1;
    }
    int code = run_plan(plan);
    // sau khi chạy: giữ hệ thống, cho chạy tiếp bằng lệnh
    dash_period_ = 10.0;
    std::vector<std::string> loop(c_.route.begin() + 1, c_.route.end());
    if (c_.route.back() != c_.route[0]) {loop.push_back(c_.route[0]);}
    while (!g_stop) {
      if (!stack_alive()) {return 1;}
      const std::string cmd = ask_line("\n[chay] lệnh: di <điểm> (vd. di C) | vong (" + route_str(loop) + ") | dat <điểm> (ghi lại điểm "
        "tại chỗ xe đứng, kèm QR) | qr (đo QR, không chạy) | xem | tag bat | tag tat | q: ");
      if (cmd == "q" || cmd == "Q" || g_stop) {break;}
      if (cmd.rfind("di ", 0) == 0) {
        const std::string nm = cmd.substr(3);
        if (pt(nm)) {code = run_plan({nm});} else {say("  không có điểm '" + nm + "' (đang có: " + join(point_names()) + ")");}
      }
      else if (cmd == "vong") {code = run_plan(loop);}
      else if (cmd == "ab" && pt("B")) {code = run_plan({"B"});}       // lệnh cũ
      else if (cmd == "ba" && pt("A")) {code = run_plan({"A"});}
      else if (cmd.rfind("dat ", 0) == 0) {
        const std::string nm = cmd.substr(4);
        if (!valid_point_name(nm)) {say("  vd. dat C"); continue;}
        PointsFile pf(c_.points_path);
        std::string e;
        pf.load(e);
        record_point(pf, nm);
      }
      else if (cmd == "qr") {check_qr_here();}
      else if (cmd == "xem") {print_pose();}
      else if (cmd == "tag bat") {n_->set_tags(true); say("  đã bật dò QR");}
      else if (cmd == "tag tat") {n_->set_tags(false); say("  đã tắt dò QR");}
      else if (!cmd.empty()) {say("  không hiểu lệnh '" + cmd + "'");}
    }
    return code;
  }

  bool wait_localized(const NamedPose & at, double timeout)
  {
    const double t0 = now_s(), t_end = t0 + timeout;
    std::string ls;
    bool repub = false;
    while (!g_stop && now_s() < t_end) {
      if (!repub && now_s() - t0 > 10.0) {
        const auto q = n_->robot_pose();
        if (!q || std::hypot(q->x - at.x, q->y - at.y) > 0.30) {
          say("  vị trí AMCL còn xa điểm " + at.name + " - đặt lại vị trí ban đầu một lần nữa.");
          n_->publish_initial(at);
        }
        repub = true;
      }
      ls = n_->get_loc_status();
      const auto p = n_->robot_pose();
      if (ls == "OK" && p && std::hypot(p->x - at.x, p->y - at.y) <= 0.30) {
        say(fmt("Định vị OK: xe cách điểm %s %.1f cm.", at.name.c_str(), 100.0 * std::hypot(p->x - at.x, p->y - at.y)));
        return true;
      }
      sleep_s(0.3);
    }
    say("LỖI: định vị chưa OK sau " + fmt("%.0f", timeout) + " s (gate: " + ls + "). Xe có đứng đúng băng keo " + at.name +
        ", đúng hướng không? Đặt lại xe rồi chạy lại.");
    return false;
  }

  int run_plan(const std::vector<std::string> & plan)
  {
    int code = 0;
    for (const auto & target : plan) {
      if (g_stop) {break;}
      if (!pt(target)) {say("  không có điểm " + target); code = 1; break;}
      const NamedPose to = *pt(target);           // bản sao: lệnh "dat" có thể ghi lại điểm giữa chừng
      const auto p = n_->robot_pose();
      if (p && std::hypot(p->x - to.x, p->y - to.y) < 0.15 && std::fabs(wrap(p->yaw - to.yaw)) < 0.2) {
        say("  Xe đang ở " + target + " rồi - bỏ qua chặng này.");
        continue;
      }
      std::string from = "?";
      double bd = 1e9;
      for (const auto & q : pts_) {
        if (!p) {break;}
        const double d = std::hypot(p->x - q.x, p->y - q.y);
        if (d < bd) {bd = d; from = q.name;}
      }
      if (bd > 0.5) {from = "(giữa)";}
      LegStats st = run_leg(from + "->" + target, to);
      legs_.push_back(st);
      write_report();
      if (st.result != "ĐẾN NƠI") {code = 1; break;}
      sleep_s(2.0);
    }
    // Chỉ đưa về 0x01 khi có lỗi. Sau chặng thành công không gửi: nav_mode_gate coi 0x01 từ node khác là "App giữ
    // quyền" và chặn luôn các chặng sau.
    if (code != 0) {n_->drop_to_stop_mode();}
    return code;
  }

  LegStats run_leg(const std::string & name, const NamedPose & to)
  {
    say("\n>>> Chặng " + name + fmt(": tới (%.3f, %.3f, %.1f°) ở %.2f m/s", to.x, to.y, deg(to.yaw), c_.speed));
    if (c_.scan_stop_only && n_->tags_on) {n_->set_tags(false);}
    n_->leg_begin(name);
    leg_label_ = name;
    dash_period_ = 3.0;
    auto gs = send(to);
    double goal_t0 = now_s(), prog_t = goal_t0;
    auto prog = n_->robot_pose();
    auto last = prog;
    std::string result;
    int pauses = 0;
    while (true) {
      if (g_stop) {cancel(gs); result = "NGỪNG (Ctrl+C)"; break;}
      if (!kid_alive("navigation") || !kid_alive("localization")) {
        cancel(gs);
        report_dead(kid_alive("navigation") ? "localization" : "navigation");
        result = kid_alive("navigation") ? "LỖI: định vị (AMCL) đã tắt" : "LỖI: Nav2 đã tắt";
        break;
      }
      if (n_->nav_pause) {
        cancel(gs);
        ++pauses;
        say("  TẠM DỪNG (/agv/nav_pause = true) ...");
        while (n_->nav_pause && !g_stop) {sleep_s(0.2);}
        if (g_stop) {result = "NGỪNG (Ctrl+C)"; break;}
        say("  chạy tiếp");
        gs = send(to);
        goal_t0 = prog_t = now_s();
        continue;
      }
      const auto p = n_->robot_pose(0.05);
      if (p && last) {
        const double d = std::hypot(p->x - last->x, p->y - last->y);
        if (d > 0.02) {n_->leg_add_path(d); last = p;}
      }
      if (gs->is_done()) {
        rclcpp_action::ResultCode code;
        {
          std::lock_guard<std::mutex> lk(gs->m);
          code = gs->code;
        }
        result = code == rclcpp_action::ResultCode::SUCCEEDED ? "ĐẾN NƠI" : fmt("THẤT BẠI (Nav2 mã %d)", static_cast<int>(code));
        break;
      }
      if ((!n_->gate_seen_true && now_s() - goal_t0 > 4.0) ||
        (n_->gate_seen_true && !n_->gate_active && n_->gate_false_for() > 1.0))
      {
        const std::string why = n_->get_gate_reason();
        cancel(gs);
        result = "GATE CHẶN: " + why;
        if (why.find("0x01") != std::string::npos) {
          say("  -> App lái đang kết nối (gửi 0x01). Trên App bấm Disconnect (hoặc nút NAV2), rồi gõ lại lệnh chặng.\n"
              "     Nếu App đã ngắt mà vẫn bị: gõ q rồi chạy lại agv chay.");
        }
        break;
      }
      if (p && prog && std::hypot(p->x - prog->x, p->y - prog->y) > 0.10) {prog = p; prog_t = now_s();}
      else if (now_s() - prog_t > 40.0) {cancel(gs); result = "KHÔNG TIẾN 40 s"; break;}
      if (now_s() - goal_t0 > 300.0) {cancel(gs); result = "QUÁ 300 s"; break;}
      n_->leg_set(n_->fb_recoveries, pauses);
      sleep_s(0.1);
    }
    if (result != "ĐẾN NƠI") {n_->drop_to_stop_mode();}
    double err_cm = -1, err_deg = -1;
    DockRes dr;
    double tag_cm = -1.0;
    if (result == "ĐẾN NƠI") {
      sleep_s(1.0);                        // xe đứng hẳn
      dr = dock(to);                       // chốt điểm bằng QR (có thể nhích lại)
      if (!dr.tried) {
        if (!dr.note.empty() && c_.chot && c_.camera) {say("    chốt QR: bỏ qua - " + dr.note);}
        tag_cm = tag_check_cm(to);          // điểm chưa có QR: kiểm tra bằng file vị trí tag (nếu có)
      }
      if (auto p = n_->robot_pose()) {
        err_cm = 100.0 * std::hypot(p->x - to.x, p->y - to.y);
        err_deg = deg(std::fabs(wrap(p->yaw - to.yaw)));
      }
    }
    LegStats st = n_->leg_end();
    st.tag_err_cm = tag_cm;
    st.qr_tried = dr.tried;
    st.qr_cm = dr.measured ? dr.e_cm : -1.0;
    st.qr_deg = dr.measured ? dr.e_deg : -1.0;
    st.qr_dxa = dr.dxa;
    st.qr_dlech = dr.dlech;
    st.qr_unc = dr.unc_cm;
    st.qr_moves = dr.moves;
    st.qr_method = dr.method;
    st.qr_note = dr.note;
    st.result = result;
    st.err_cm = err_cm;
    st.err_deg = err_deg;
    leg_label_.clear();
    dash_period_ = 10.0;
    std::string tags;
    for (const auto & [id, t] : st.tags) {tags += fmt(" ID%d×%d(%.2fm)", id, t.n, t.dmin);}
    if (st.tag_err_cm >= 0) {say(fmt("    kiểm tra bằng file vị trí tag: vị trí theo camera lệch đích %.1f cm", st.tag_err_cm));}
    if (err_deg >= 0 && err_deg > c_.goal_yaw_deg + 6.0) {
      say(fmt("    CHÚ Ý: hướng xe lệch %.0f° so với điểm %s (dung sai %.1f°): Nav2 không xoay cuối. Gửi mình logs/navigation.log.",
        err_deg, to.name.c_str(), c_.goal_yaw_deg));
    }
    if (err_cm >= 0 && err_cm > c_.goal_xy * 100.0 + 6.0) {
      say(fmt("    CHÚ Ý: xe dừng cách điểm %s %.0f cm (dung sai %.0f cm).", to.name.c_str(), err_cm, c_.goal_xy * 100.0));
    }
    std::string qrs;
    if (st.qr_tried) {
      qrs = st.qr_cm >= 0 ? fmt(" | chốt QR: lệch %.1f cm%s, %.1f°, nhích %d lần (%s)", st.qr_cm,
        std::isfinite(st.qr_unc) ? fmt(" ±%.0f", st.qr_unc).c_str() : "", st.qr_deg, st.qr_moves, st.qr_note.c_str())
                          : " | chốt QR: " + st.qr_note;
    }
    say("<<< " + name + ": " + result + fmt(" | %.1f s", st.t1 - st.t0) + qrs +
      (err_cm >= 0 ? fmt(" | AMCL lệch %.1f cm, %.1f°", err_cm, err_deg) : std::string()) +
      fmt(" | đi %.2f m", st.path_m) + (st.clear_min < 1e8 ? fmt(" | khe hở min %.1f cm", st.clear_min * 100.0) : std::string()) +
      fmt(" | hồi phục %d", st.recoveries) + " | tag:" + (tags.empty() ? std::string(" không") : tags) +
      (st.cpu_n ? fmt(" | CPU tb %.0f%% max %.0f%%", st.cpu_sum / st.cpu_n, st.cpu_max) : std::string()));
    return st;
  }

  std::shared_ptr<GoalState> send(const NamedPose & to)
  {
    auto gs = std::make_shared<GoalState>();
    NavigateToPose::Goal g;
    g.pose.header.frame_id = "map";
    g.pose.header.stamp = n_->now();
    g.pose.pose.position.x = to.x;
    g.pose.pose.position.y = to.y;
    g.pose.pose.orientation.z = std::sin(to.yaw / 2.0);
    g.pose.pose.orientation.w = std::cos(to.yaw / 2.0);
    rclcpp_action::Client<NavigateToPose>::SendGoalOptions opt;
    opt.goal_response_callback = [gs](GoalHandle::SharedPtr h) {
        std::lock_guard<std::mutex> lk(gs->m);
        gs->handle = h;
        if (!h) {gs->done = true; gs->code = rclcpp_action::ResultCode::ABORTED;}
      };
    opt.feedback_callback = [this](GoalHandle::SharedPtr, const std::shared_ptr<const NavigateToPose::Feedback> f) {
        n_->fb_remaining = f->distance_remaining;
        n_->fb_recoveries = f->number_of_recoveries;
      };
    opt.result_callback = [gs](const GoalHandle::WrappedResult & r) {
        std::lock_guard<std::mutex> lk(gs->m);
        gs->code = r.code;
        gs->done = true;
      };
    n_->gate_seen_true = false;
    n_->fb_remaining = -1.0;
    n_->fb_recoveries = 0;
    n_->client->async_send_goal(g, opt);
    cur_goal_ = gs;
    return gs;
  }

  void cancel(const std::shared_ptr<GoalState> & gs, bool to_stop_mode = true)
  {
    if (!gs) {return;}
    GoalHandle::SharedPtr h;
    {
      std::lock_guard<std::mutex> lk(gs->m);
      h = gs->handle;
    }
    if (h && !gs->is_done()) {try {n_->client->async_cancel_goal(h);} catch (...) {}}
    const double t_end = now_s() + 5.0;
    while (!gs->is_done() && now_s() < t_end) {sleep_s(0.02);}
    if (to_stop_mode) {n_->drop_to_stop_mode();}
  }

  void write_report()
  {
    std::ostringstream md, csv;
    md << "## Kết quả chạy lộ trình (agv_mission v3.0)\n\n"
       << "Bản đồ: " << c_.map_yaml << "  \n"
       << "Lộ trình: " << route_str(build_plan_full()) << fmt(" | tốc độ %.2f m/s | vùng đệm %.2f m | dò QR: %s | chốt QR: %s",
      c_.speed, c_.padding, c_.tags ? (c_.scan_stop_only ? "khi dừng" : "bật") : "tắt", c_.chot ? "bật" : "tắt") << "\n\n";
    md << "| Điểm | x (m) | y (m) | Hướng (°) | QR lúc ghi |\n|---|---|---|---|---|\n";
    std::set<std::string> shown;
    for (const auto & r : c_.route) {
      if (!shown.insert(r).second || !pt(r)) {continue;}
      const NamedPose & p = *pt(r);
      md << "| " << p.name << " | " << fmt("%.3f", p.x) << " | " << fmt("%.3f", p.y) << " | " << fmt("%.1f", deg(p.yaw)) << " | "
         << (p.has_qr() ? fmt("ID%d, camera cách %.2f m, lệch %+.2f m", p.tag, p.qx - n_->cam_x(), p.qy) +
        (std::isfinite(p.psi) ? fmt(", tường %.1f°", deg(p.psi)) : std::string()) : std::string("chưa có")) << " |\n";
    }
    md << "\n| Chặng | Kết quả | Thời gian (s) | Lệch theo QR (cm) | Lệch hướng theo QR (°) | Nhích lại | QR xa / lệch so với lúc ghi (cm) "
          "| Cách đo | Lệch theo AMCL (cm) | Lệch hướng AMCL (°) | Quãng đường (m) | Khe hở min (cm) | Hồi phục | Tạm dừng "
          "| QR đọc được | CPU tb (%) | CPU max (%) | Nhiệt max (°C) |\n"
       << "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n";
    csv << "chang,ket_qua,thoi_gian_s,lech_qr_cm,lech_qr_do,nhich,qr_xa_cm,qr_lech_cm,cach_do,lech_amcl_cm,lech_amcl_do,"
           "quang_duong_m,khe_ho_min_cm,hoi_phuc,tam_dung,tag,cpu_tb,cpu_max,nhiet_max\n";
    int ok = 0;
    auto num = [](double v, const char * f) {return std::isfinite(v) && v >= 0 ? fmt(f, v) : std::string("-");};
    auto sgn = [](double v) {return std::isfinite(v) ? fmt("%+.1f", v) : std::string("-");};
    for (const auto & l : legs_) {
      std::string tags;
      for (const auto & [id, t] : l.tags) {tags += fmt("%sID%d×%d (%.2f m)", tags.empty() ? "" : ", ", id, t.n, t.dmin);}
      if (tags.empty()) {tags = "không";}
      if (l.result == "ĐẾN NƠI") {++ok;}
      std::string qcm = num(l.qr_cm, "%.1f"), qdeg = num(l.qr_deg, "%.1f"), meth = l.qr_method;
      if (qcm != "-" && std::isfinite(l.qr_unc)) {qcm += fmt(" (±%.0f)", l.qr_unc);}
      if (!l.qr_tried && l.tag_err_cm >= 0) {qcm = fmt("%.1f", l.tag_err_cm); meth = "file vị trí tag";}
      if (meth.empty()) {meth = l.qr_note.empty() ? "-" : l.qr_note;}
      const std::string nh = l.qr_tried ? fmt("%d", l.qr_moves) : "-";
      const std::string xl = sgn(l.qr_dxa) + " / " + sgn(l.qr_dlech);
      const std::string e1 = num(l.err_cm, "%.1f"), e2 = num(l.err_deg, "%.1f");
      const std::string cl = l.clear_min < 1e8 ? fmt("%.1f", l.clear_min * 100.0) : "-";
      const std::string ct = l.cpu_n ? fmt("%.0f", l.cpu_sum / l.cpu_n) : "-";
      const std::string cm = l.cpu_n ? fmt("%.0f", l.cpu_max) : "-";
      const std::string tm = l.temp_max >= 0 ? fmt("%.1f", l.temp_max) : "-";
      md << "| " << l.name << " | " << l.result << " | " << fmt("%.1f", l.t1 - l.t0) << " | " << qcm << " | " << qdeg << " | " << nh
         << " | " << xl << " | " << meth << " | " << e1 << " | " << e2 << " | " << fmt("%.2f", l.path_m) << " | " << cl << " | "
         << l.recoveries << " | " << l.pauses << " | " << tags << " | " << ct << " | " << cm << " | " << tm << " |\n";
      csv << l.name << "," << l.result << "," << fmt("%.1f", l.t1 - l.t0) << "," << qcm << "," << qdeg << "," << nh << ","
          << sgn(l.qr_dxa) << "," << sgn(l.qr_dlech) << ",\"" << meth << "\"," << e1 << "," << e2 << "," << fmt("%.2f", l.path_m)
          << "," << cl << "," << l.recoveries << "," << l.pauses << ",\"" << tags << "\"," << ct << "," << cm << "," << tm << "\n";
    }
    md << "\nĐến nơi " << ok << "/" << legs_.size() << " chặng.\n\n"
          "- Lệch theo QR: vị trí xe tính từ camera đọc QR + LiDAR đo bức tường, so với lúc ghi điểm (độc lập với AMCL). "
          "Đây là số nên tin; đo thêm bằng thước từ tâm trục bánh sau tới băng keo. Khi cách đo là \"QR + hướng AMCL\" "
          "(laser không thấy rõ bức tường mang QR), số trong ngoặc (±) là sai số có thể thêm do hướng của AMCL.\n"
          "- QR xa / lệch: camera xa QR hơn (+) hoặc gần hơn (-) so với lúc ghi; QR lệch sang trái (+) hoặc phải (-).\n"
          "- Lệch theo AMCL: xe tự ước lượng, sau khi đã chỉnh theo QR.\n"
          "- Khe hở tính từ /scan tới hình chữ nhật thân xe (x -0.06..0.54 m, y ±0.30 m).\n";
    std::ofstream(c_.run_dir + "/ket_qua.md") << md.str();
    std::ofstream(c_.run_dir + "/ket_qua.csv") << csv.str();
  }

  // ---------------------------------------------------------------- chế độ diem: đặt điểm bằng số (không bật gì)
  int mode_diem()
  {
    c_.map_yaml = expand("~/agv_maps/" + c_.map_name + ".yaml");
    c_.points_path = expand("~/agv_maps/" + c_.map_name + "_diem.yaml");
    PointsFile pf(c_.points_path);
    std::string err;
    pf.load(err);                                   // chưa có file cũng được
    const double cx = std::isfinite(c_.cam_x) ? c_.cam_x : n_->cam_x();
    auto list = [&]() {
        say("Các điểm trong " + c_.points_path + ":");
        if (pf.all().empty()) {say("  (chưa có)");}
        for (const auto & p : pf.all()) {
          std::string q = " | chưa có QR";
          if (p.has_qr()) {
            q = fmt(" | QR ID%d: camera cách QR %.2f m, QR lệch %+.2f m", p.tag, p.qx - cx, p.qy) +
              (std::isfinite(p.psi) ? fmt(", góc tường %.1f°", deg(p.psi)) : std::string());
          }
          say(fmt("  %s: x=%.3f y=%.3f hướng %.1f°", p.name.c_str(), p.x, p.y, deg(p.yaw)) + q + "  (" + p.when + ")");
        }
      };
    if (c_.diem_name.empty()) {list(); return 0;}
    if (!valid_point_name(c_.diem_name)) {say("LỖI: tên điểm chỉ gồm chữ, số, dấu _ (vd. C)"); return 2;}
    NamedPose np;
    np.name = c_.diem_name;
    GridMap g;
    const bool have_grid = load_grid(c_.map_yaml, g, err);
    if (std::isfinite(c_.diem_x) && std::isfinite(c_.diem_y)) {
      // 1) nhập toạ độ bản đồ
      np.x = c_.diem_x;
      np.y = c_.diem_y;
      np.yaw = std::isfinite(c_.diem_huong) ? wrap(c_.diem_huong * M_PI / 180.0) : 0.0;
      if (!std::isfinite(c_.diem_huong)) {say("CHÚ Ý: không có --huong, lấy hướng 0°.");}
      np.when = stamp_str("%Y-%m-%d %H:%M:%S") + " (nhap toa do)";
    } else if (c_.diem_tag >= 0) {
      // 2) nhập theo QR: xe đứng trước QR, camera cách QR --xa m, QR lệch --lech m
      if (!std::isfinite(c_.diem_xa)) {say("LỖI: thiếu --xa (camera cách QR bao nhiêu mét, vd. --xa 0.60)"); return 2;}
      const auto tags = load_tags();
      const auto it = tags.find(c_.diem_tag);
      if (it == tags.end()) {
        say(fmt("LỖI: chưa biết QR ID%d nằm ở đâu trên bản đồ (%s).\n"
          "  Cách lấy: agv ghi, lái xe tới chỗ camera thấy QR ID%d (định vị OK) đứng vài giây, rồi gõ q để lưu.",
          c_.diem_tag, tags_path().c_str(), c_.diem_tag));
        return 2;
      }
      const double tx = it->second.x, ty = it->second.y;
      double h = NAN, psi = NAN;
      LineFit wall;
      if (have_grid) {wall = fit_line_near(g.occupied_near(tx, ty, 0.8), tx, ty, 0.8, 0.06, 0.045, 0.40);}
      if (std::isfinite(c_.diem_huong)) {
        h = wrap(c_.diem_huong * M_PI / 180.0);
        if (wall.ok) {psi = norm_line(wall.ang - h);}
      } else {
        if (!wall.ok) {
          say(std::string("LỖI: không thấy bức tường quanh QR ID") + std::to_string(c_.diem_tag) + " trên bản đồ (" +
            (have_grid ? wall.why : err) + ").\n  Thêm --huong <độ> = hướng đầu xe khi đứng ở điểm (nhìn vào QR).");
          return 2;
        }
        double nx = -std::sin(wall.ang), ny = std::cos(wall.ang);
        int fp = 0, fm = 0;                           // pháp tuyến hướng vào phòng = phía có ô trống
        for (int k = 3; k <= 14; ++k) {
          if (g.free_at(tx + nx * 0.1 * k, ty + ny * 0.1 * k)) {++fp;}
          if (g.free_at(tx - nx * 0.1 * k, ty - ny * 0.1 * k)) {++fm;}
        }
        if (fm > fp) {nx = -nx; ny = -ny;}
        h = std::atan2(-ny, -nx);                     // đầu xe nhìn thẳng vào tường
        psi = M_PI / 2.0;                             // tường vuông góc hướng xe
      }
      np.qx = cx + c_.diem_xa;
      np.qy = c_.diem_lech;
      np.tag = c_.diem_tag;
      np.psi = psi;
      np.yaw = h;
      pose_from_tag(tx, ty, np.qx, np.qy, h, np.x, np.y);
      np.when = stamp_str("%Y-%m-%d %H:%M:%S") + fmt(" (theo QR ID%d)", c_.diem_tag);
      say(fmt("QR ID%d trên bản đồ: x=%.3f y=%.3f%s. Camera đặt trước tâm trục bánh sau %.2f m.", c_.diem_tag, tx, ty,
        wall.ok ? fmt(", tường %.1f°", deg(wall.ang)).c_str() : "", cx));
    } else {
      say("LỖI: cần --tag N --xa <m> [--lech <m>]  hoặc  --x <m> --y <m> --huong <độ>");
      usage();
      return 2;
    }
    if (const auto old = pf.get(np.name)) {
      say(fmt("Điểm %s cũ: x=%.3f y=%.3f hướng %.1f° -> thay bằng điểm mới (bản cũ giữ ở .bak).", np.name.c_str(), old->x, old->y,
        deg(old->yaw)));
    }
    pf.set(np);
    if (!pf.save(c_.map_yaml, err)) {say("LỖI ghi file: " + err); return 1;}
    say(fmt("ĐÃ GHI %s: x=%.3f y=%.3f hướng %.1f° vào %s", np.name.c_str(), np.x, np.y, deg(np.yaw), c_.points_path.c_str()));
    if (np.has_qr()) {
      say(fmt("  khi tới %s, xe sẽ chốt sao cho camera cách QR ID%d %.2f m, QR lệch %+.2f m%s.", np.name.c_str(), np.tag,
        np.qx - cx, np.qy, std::isfinite(np.psi) ? ", thân xe vuông góc tường" : ""));
    }
    if (have_grid) {
      const double clr = g.body_clearance(np.x, np.y, np.yaw, BODY_X0, BODY_X1, BODY_Y);
      if (clr < 0.10) {say(fmt("  CHÚ Ý: thân xe ở điểm này chỉ cách vật trên bản đồ %.0f cm - kiểm tra lại --xa / --lech.", clr * 100.0));}
      else {say(fmt("  thân xe cách vật gần nhất trên bản đồ %.0f cm.", clr * 100.0));}
      if (!g.free_at(np.x, np.y)) {say("  CHÚ Ý: tâm trục bánh sau rơi vào ô không trống trên bản đồ.");}
    }
    list();
    return 0;
  }

  // ---------------------------------------------------------------- chế độ auto (khám phá)
  int mode_auto()
  {
    if (!check_graph(true)) {return 1;}
    std::vector<std::string> cmd = c_.explore_cmd;
    if (cmd.empty()) {cmd = {"ros2", "launch", "agv_navigation", "explore.launch.py"};}
    if (!start_child("explore", cmd)) {return 1;}
    start_camera();
    if (c_.tags) {n_->set_tags(true);}
    if (!wait_nav2("explore")) {return 1;}
    std::vector<std::string> ex = c_.explorer_cmd;
    if (ex.empty()) {
      ex = {"ros2", "run", "agv_nav_cpp", "explorer", "--ros-args"};
      if (!c_.explore_name.empty()) {ex.push_back("-p"); ex.push_back("map_name:=" + c_.explore_name);}
      for (const auto & a : c_.explorer_extra) {ex.push_back(a);}
    }
    Child exp;
    exp.name = "explorer";
    exp.args = ex;          // log rỗng = tiền cảnh: explorer hỏi OK ngay trên terminal này
    say("  chạy explorer:  " + join(ex) + "\n");
    if (!spawn(exp)) {say("LỖI: không chạy được explorer"); return 1;}
    dash_period_ = 10.0;
    explorer_running_ = true;
    while (alive(exp)) {
      if (!kid_alive("explore") && !g_stop) {report_dead("explore"); stop(exp, 30.0); break;}
      sleep_s(0.2);   // Ctrl+C: explorer tự huỷ goal và lưu bản đồ; chờ nó xong rồi mới tắt phần còn lại
    }
    explorer_running_ = false;
    const int st = exp.status;
    say(fmt("explorer kết thúc (mã %d).", WIFEXITED(st) ? WEXITSTATUS(st) : -1));
    return WIFEXITED(st) ? WEXITSTATUS(st) : 1;
  }

  // ---------------------------------------------------------------- theo dõi máy (luồng riêng, 1 Hz)
  void monitor_loop()
  {
    SysMonitor mon;
    SysSample s;
    mon.read(s);
    mon.top_procs(5);
    double last_dash = 0.0, last_top = now_s(), last_hot = 0.0;
    std::deque<double> cpu_hist;
    while (!mon_stop_) {
      sleep_s(1.0);
      if (!mon.read(s)) {continue;}
      {
        std::lock_guard<std::mutex> lk(sys_mu_);
        last_ = s;
        cpu_sum_ += s.cpu;
        cpu_n_ += 1;
        cpu_max_ = std::max(cpu_max_, s.cpu);
        temp_max_ = std::max(temp_max_, s.temp_c);
        ram_max_ = std::max(ram_max_, s.ram_used_mb);
        if (!s.throttled.empty() && s.throttled != "0x0") {throttled_seen_ = s.throttled;}
      }
      n_->leg_cpu(s.cpu, s.temp_c);
      if (ghi_ready_) {
        const auto sg = n_->amcl_sigma();
        n_->learn_ok = n_->get_loc_status() == "OK" && sg && sg->first <= 0.12 && sg->second <= 6.0;
      }
      publish_sys(s);
      log_sys(s);
      cpu_hist.push_back(s.cpu);
      while (cpu_hist.size() > 10) {cpu_hist.pop_front();}
      double avg = 0;
      for (double v : cpu_hist) {avg += v;}
      avg /= cpu_hist.size();
      if (c_.cpu_guard && n_->tags_on && cpu_hist.size() >= 10 && avg >= 90.0) {
        n_->set_tags(false);
        ++guard_events_;
        say(fmt("[agv] CPU quá tải (tb %.0f%% trong 10 s): TẠM TẮT dò tag để ưu tiên dẫn đường. Bật lại: lệnh 'tag bat'.", avg));
      }
      if (s.temp_c >= 80.0 && now_s() - last_hot > 30.0) {
        last_hot = now_s();
        say(fmt("[agv] CẢNH BÁO: Pi nóng %.1f°C (>= 80°C sẽ tự hạ xung). Nên gắn quạt / cho nghỉ.", s.temp_c));
      }
      const bool asking = prompting_;
      const double period = asking ? std::max(20.0, dash_period_.load()) : dash_period_.load();
      if (now_s() - last_dash >= period) {
        last_dash = now_s();
        if (asking) {
          std::string pr;
          {
            std::lock_guard<std::mutex> lk(prompt_mu_);
            pr = prompt_;
          }
          while (!pr.empty() && pr.front() == '\n') {pr.erase(pr.begin());}
          std::lock_guard<std::mutex> lk(out_mutex());
          std::fputs(("\n" + dash(s) + "\n" + pr).c_str(), stdout);
          std::fflush(stdout);
        } else {
          say(dash(s));
        }
      }
      if (now_s() - last_top >= std::max(15.0, dash_period_ * 2.0)) {
        last_top = now_s();
        const auto top = mon.top_procs(5);
        if (!asking && !top.empty()) {
          std::string t = "[agv] tiến trình nặng nhất:";
          for (size_t i = 0; i < top.size(); ++i) {
            t += fmt("%s %s %.0f%%", i ? " |" : "", top[i].name.c_str(), top[i].cpu);
          }
          say(t);
        }
      }
    }
  }

  std::string dash(const SysSample & s)
  {
    std::string cores;
    for (double v : s.cores) {cores += fmt("%s%.0f", cores.empty() ? "" : " ", v);}
    std::string line = "[agv " + stamp_str("%H:%M:%S") + "] CPU " + fmt("%.0f%%", s.cpu) + " [" + cores + "]";
    line += s.temp_c >= 0 ? fmt(" | %.1f°C", s.temp_c) : std::string(" | nhiệt ?");
    line += fmt(" | RAM %.1f/%.1f GB", s.ram_used_mb / 1024.0, s.ram_total_mb / 1024.0);
    if (s.freq_mhz > 0) {line += fmt(" | %.0f MHz", s.freq_mhz);}
    if (!s.throttled.empty() && s.throttled != "0x0") {line += " | THROTTLED " + s.throttled;}
    if (c_.mode != "hethong") {
      line += " | định vị: " + n_->get_loc_status();
      if (!leg_label_.empty()) {
        const double rem = n_->fb_remaining;
        line += " | " + leg_label_ + (rem >= 0 ? fmt(" còn %.1f m", rem) : std::string()) + fmt(" hồi phục %d", n_->fb_recoveries.load());
      }
      if (c_.tags) {line += std::string(" | tag ") + (n_->tags_on ? "bật: " + n_->recent_tags() : "TẮT");}
    }
    return line;
  }

  void publish_sys(const SysSample & s)
  {
    std_msgs::msg::Float32 f;
    f.data = static_cast<float>(s.cpu);
    n_->cpu_pub->publish(f);
    f.data = static_cast<float>(s.temp_c);
    n_->temp_pub->publish(f);
    f.data = static_cast<float>(s.ram_total_mb > 0 ? 100.0 * s.ram_used_mb / s.ram_total_mb : 0.0);
    n_->ram_pub->publish(f);
    const std::string txt = fmt("CPU %.0f%% | %.0f°C | RAM %.1f GB", s.cpu, s.temp_c, s.ram_used_mb / 1024.0) +
      (c_.tags ? (n_->tags_on ? " | tag bật" : " | tag TẮT") : "");
    std_msgs::msg::String st;
    st.data = txt;
    n_->status_pub->publish(st);
    visualization_msgs::msg::Marker m;
    m.header.frame_id = "base_link";
    m.header.stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);
    m.ns = "he_thong";
    m.id = 0;
    m.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.position.z = 0.9;
    m.pose.orientation.w = 1.0;
    m.scale.z = 0.16;
    const bool red = s.cpu >= 95.0 || s.temp_c >= 80.0;
    const bool yellow = s.cpu >= 85.0 || s.temp_c >= 75.0;
    m.color.r = red ? 1.0f : (yellow ? 1.0f : 0.2f);
    m.color.g = red ? 0.2f : (yellow ? 0.8f : 1.0f);
    m.color.b = 0.2f;
    m.color.a = 1.0f;
    m.text = txt;
    m.lifetime = rclcpp::Duration::from_seconds(3.0);
    n_->marker_pub->publish(m);
  }

  void log_sys(const SysSample & s)
  {
    std::string cores;
    for (int i = 0; i < 4; ++i) {cores += i < static_cast<int>(s.cores.size()) ? fmt(",%.1f", s.cores[i]) : std::string(",");}
    sys_csv_ << stamp_str("%H:%M:%S") << fmt(",%.1f", s.cpu) << cores << fmt(",%.1f,%.0f,%.0f,%.0f,%.2f,", s.temp_c, s.ram_used_mb,
      s.ram_total_mb, s.freq_mhz, s.load1) << s.throttled << "," << (n_->tags_on ? 1 : 0) << "," << leg_label_ << "\n";
    sys_csv_.flush();
  }

  void write_sys_summary()
  {
    std::lock_guard<std::mutex> lk(sys_mu_);
    std::ostringstream o;
    o << "## Thông số Pi trong lần chạy (" << c_.mode << ")\n\n| Mục | Giá trị |\n|---|---|\n"
      << "| CPU trung bình | " << (cpu_n_ ? fmt("%.0f %%", cpu_sum_ / cpu_n_) : std::string("-")) << " |\n"
      << "| CPU cao nhất (1 s) | " << fmt("%.0f %%", cpu_max_) << " |\n"
      << "| Nhiệt độ cao nhất | " << (temp_max_ >= 0 ? fmt("%.1f °C", temp_max_) : std::string("không đọc được")) << " |\n"
      << "| RAM dùng cao nhất | " << fmt("%.2f / %.2f GB", ram_max_ / 1024.0, last_.ram_total_mb / 1024.0) << " |\n"
      << "| Throttling | " << (throttled_seen_.empty() ? std::string("không thấy") : "CÓ: " + throttled_seen_) << " |\n"
      << "| Tự tắt dò tag vì CPU quá tải | " << guard_events_ << " lần |\n";
    const auto tm = n_->tag_means();
    if (!tm.empty()) {
      o << "\n## Vị trí tag trên bản đồ (trung bình các lần đọc trong 2,5 m)\n\n| Tag | x (m) | y (m) | Số lần |\n|---|---|---|---|\n";
      for (const auto & [id, v] : tm) {o << fmt("| ID %d | %.3f | %.3f | %.0f |\n", id, v[0], v[1], v[2]);}
    }
    o << "\nFile: he_thong.csv (mỗi giây 1 dòng)" << (c_.tags ? ", tag_log.csv (mỗi lần đọc được tag)" : "")
      << (legs_.empty() ? "" : ", ket_qua.md / ket_qua.csv (từng chặng)") << ", logs/*.log (log các tiến trình).\n";
    std::ofstream(c_.run_dir + "/he_thong.md") << o.str();
    say("\n" + o.str());
  }

  // ---------------------------------------------------------------- tắt gọn
  void shutdown()
  {
    if (cur_goal_ && !cur_goal_->is_done()) {cancel(cur_goal_);}
    if (c_.mode != "hethong") {n_->drop_to_stop_mode();}
    if (n_->tags_on) {n_->set_tags(false); sleep_s(0.3);}
    // tắt camera trước, Nav2 / SLAM sau
    for (auto it = kids_.rbegin(); it != kids_.rend(); ++it) {
      if (alive(*it)) {say("Tắt " + it->name + " ..."); stop(*it, it->name == "camera" ? 8.0 : 20.0);}
    }
  }

  std::shared_ptr<AgvNode> n_;
  Config c_;
  MapInfo mi_;
  std::vector<NamedPose> pts_;          // các điểm trong file (theo thứ tự)
  std::vector<Child> kids_;
  std::vector<LegStats> legs_;
  std::shared_ptr<GoalState> cur_goal_;
  bool camera_running_already_{false};
  std::set<std::string> dead_reported_;
  std::atomic<bool> mon_stop_{false}, prompting_{false}, explorer_running_{false}, ghi_ready_{false};
  std::mutex prompt_mu_;
  std::string prompt_;
  std::atomic<double> dash_period_{5.0};
  std::string leg_label_;
  std::ofstream sys_csv_;
  std::mutex sys_mu_;
  SysSample last_;
  double cpu_sum_{0}, cpu_max_{0}, temp_max_{-1}, ram_max_{0};
  int cpu_n_{0}, guard_events_{0};
  std::string throttled_seen_;
};

int main(int argc, char ** argv)
{
  // tách tham số ROS (--ros-args ...) khỏi tham số của agv
  std::vector<std::string> mine;
  {
    bool ros = false;
    for (int i = 0; i < argc; ++i) {
      const std::string s = argv[i];
      if (s == "--ros-args") {ros = true;}
      if (!ros) {mine.push_back(s);}
      if (s == "--" && ros) {ros = false;}
    }
  }
  std::vector<char *> av;
  for (auto & s : mine) {av.push_back(const_cast<char *>(s.c_str()));}
  Config cfg;
  std::string err;
  if (!parse(static_cast<int>(av.size()), av.data(), cfg, err)) {
    if (!err.empty()) {say("LỖI: " + err);}
    usage();
    return err.empty() ? 0 : 2;
  }
  // log của các tiến trình con ghi ra file ngay (không đệm), không mã màu
  ::setenv("PYTHONUNBUFFERED", "1", 1);
  ::setenv("RCUTILS_COLORIZED_OUTPUT", "0", 1);
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  struct sigaction sa {};
  sa.sa_handler = on_sigint;
  sigemptyset(&sa.sa_mask);
  sa.sa_flags = 0;              // không SA_RESTART: getline() đang chờ gõ sẽ thoát khi bấm Ctrl+C
  sigaction(SIGINT, &sa, nullptr);
  sigaction(SIGTERM, &sa, nullptr);
  auto node = std::make_shared<AgvNode>();
  rclcpp::executors::SingleThreadedExecutor ex;
  ex.add_node(node);
  std::thread spin_th([&ex]() {ex.spin();});
  int code = 0;
  {
    Agv app(node, cfg);
    code = app.run();
  }
  ex.cancel();
  spin_th.join();
  rclcpp::shutdown();
  return code;
}
