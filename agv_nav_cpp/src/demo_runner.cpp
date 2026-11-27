// Bước 8 (C++): tự động chạy demo A -> B (lặp, có thể quay về B -> A), đo sai số, thời gian, khe hở, CPU/RAM/nhiệt,
// ghi rosbag. CHỈ chạy khi người vận hành gõ lệnh (không bao giờ tự chạy lúc bật máy).
// Viết lại từ agv_navigation/demo_runner.py (cùng tham số, cùng file kết quả) vì bản Python tự ăn ~60% một lõi CPU
// trên Pi 4 (đo bằng top 27/11), làm sai cột CPU của chính bài đo.
//
//   # 3 lượt không vật cản, mỗi lượt tự quay về A:
//   ros2 run agv_nav_cpp demo_runner --ros-args -p runs:=3 -p round_trip:=true -p label:=khong_vat_can
//   # 5 lượt có thùng, dừng chờ Enter giữa các lượt để đặt / đổi chỗ thùng (gõ ghi chú, vd "thung giua"):
//   ros2 run agv_nav_cpp demo_runner --ros-args -p runs:=5 -p round_trip:=true -p prompt_between:=true -p label:=co_thung
//
// Trước đó: bringup.launch.py đang chạy, agv_preflight step:=7 không có LỖI, App lái đã Disconnect.
// DỪNG AN TOÀN - huỷ goal + đưa về 0x01 khi: Ctrl+C; /agv/nav_pause = true; /external_pause_request = true hoặc mất
// tín hiệu > 1 s nếu robot_main_controller bật nav_use_external_pause (watch_external_pause:=auto). Nhả pause -> gửi
// lại goal (resume_after_pause).
// Mỗi chặng ghi: kết quả, thời gian, sai số vị trí / góc (theo AMCL), khe hở nhỏ nhất thân xe - vật (từ /scan), lệch
// ngang lớn nhất khỏi đường thẳng, quãng đường, recovery, pause, CPU tb / max (cả máy), CPU của chính công cụ đo
// (demo_runner + rosbag), RAM max, nhiệt max. Kết quả: ~/agv_runs/demo_<thời gian>_<label>/ket_qua.md, .csv, luot_k/

#include <fcntl.h>
#include <signal.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int8.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "yaml-cpp/yaml.h"

namespace fs = std::filesystem;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

static std::atomic<bool> g_stop{false};

// ------------------------------------------------------------------ tiện ích
static double now_s()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
static void sleep_s(double s) {std::this_thread::sleep_for(std::chrono::duration<double>(s));}
static double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}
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
  if (!std::isfinite(v)) {return "";}
  char buf[64];
  std::snprintf(buf, sizeof(buf), f, v);
  return buf;
}
static size_t u8len(const std::string & s)
{
  size_t n = 0;
  for (unsigned char c : s) {if ((c & 0xC0) != 0x80) {++n;}}
  return n;
}
static std::string pad(const std::string & s, size_t w)
{
  size_t l = u8len(s);
  return l >= w ? s : s + std::string(w - l, ' ');
}
static std::string md_table(const std::vector<std::vector<std::string>> & rows, const std::vector<std::string> & heads)
{
  std::vector<size_t> w;
  for (size_t i = 0; i < heads.size(); ++i) {
    size_t m = u8len(heads[i]);
    for (const auto & r : rows) {m = std::max(m, u8len(r[i]));}
    w.push_back(m);
  }
  std::ostringstream o;
  o << "|";
  for (size_t i = 0; i < heads.size(); ++i) {o << " " << pad(heads[i], w[i]) << " |";}
  o << "\n|";
  for (size_t i = 0; i < heads.size(); ++i) {o << std::string(w[i] + 2, '-') << "|";}
  for (const auto & r : rows) {
    o << "\n|";
    for (size_t i = 0; i < heads.size(); ++i) {o << " " << pad(r[i], w[i]) << " |";}
  }
  return o.str();
}

// ------------------------------------------------------------------ CPU / RAM / nhiệt (đọc /proc, /sys)
static bool read_cpu(long long & total, long long & idle)
{
  std::ifstream f("/proc/stat");
  std::string cpu;
  long long v[10] = {0};
  if (!(f >> cpu)) {return false;}
  total = 0;
  for (int i = 0; i < 10 && (f >> v[i]); ++i) {total += v[i];}
  idle = v[3] + v[4];
  return true;
}
static long long proc_ticks(pid_t pid)
{
  if (pid <= 0) {return 0;}
  std::ifstream f("/proc/" + std::to_string(pid) + "/stat");
  std::string line;
  if (!std::getline(f, line)) {return 0;}
  auto p = line.rfind(')');
  if (p == std::string::npos) {return 0;}
  std::istringstream is(line.substr(p + 2));
  std::string tok;
  long long ut = 0, st = 0;
  for (int i = 3; is >> tok; ++i) {     // trường 3 = state ... 14 = utime, 15 = stime
    if (i == 14) {ut = std::atoll(tok.c_str());}
    if (i == 15) {st = std::atoll(tok.c_str()); break;}
  }
  return ut + st;
}
static double mem_used_mb()
{
  std::ifstream f("/proc/meminfo");
  std::string k;
  long long v;
  std::string unit;
  long long total = 0, avail = -1, fr = 0;
  while (f >> k >> v >> unit) {
    if (k == "MemTotal:") {total = v;}
    if (k == "MemAvailable:") {avail = v;}
    if (k == "MemFree:") {fr = v;}
  }
  if (avail < 0) {avail = fr;}
  return (total - avail) / 1024.0;
}
static double temperature()
{
  std::ifstream f("/sys/class/thermal/thermal_zone0/temp");
  long long v;
  if (f >> v) {return v / 1000.0;}
  return std::nan("");
}

struct Usage
{
  double cpu_avg{NAN}, cpu_max{NAN}, tool_avg{NAN}, ram_max{NAN}, temp_max{NAN};
};

class Monitor
{
public:
  explicit Monitor(std::function<pid_t()> bag_pid)
  : bag_pid_(std::move(bag_pid)) {}
  ~Monitor() {stop();}
  void start()
  {
    stop();
    cpu_.clear(); tool_.clear(); ram_.clear(); temp_.clear();
    run_ = true;
    th_ = std::thread([this]() {loop();});
  }
  Usage stop()
  {
    if (th_.joinable()) {run_ = false; th_.join();}
    Usage u;
    std::lock_guard<std::mutex> lk(m_);
    if (cpu_.empty()) {return u;}
    double s = 0, mx = 0, ts = 0;
    for (double c : cpu_) {s += c; mx = std::max(mx, c);}
    for (double t : tool_) {ts += t;}
    u.cpu_avg = s / cpu_.size(); u.cpu_max = mx; u.tool_avg = tool_.empty() ? NAN : ts / tool_.size();
    u.ram_max = *std::max_element(ram_.begin(), ram_.end());
    if (!temp_.empty()) {u.temp_max = *std::max_element(temp_.begin(), temp_.end());}
    return u;
  }

private:
  long long tool_ticks() {return proc_ticks(getpid()) + proc_ticks(bag_pid_());}
  void loop()
  {
    long long t0, i0;
    if (!read_cpu(t0, i0)) {return;}
    long long k0 = tool_ticks();
    double next = now_s() + 1.0;
    while (run_) {
      if (now_s() < next) {sleep_s(0.05); continue;}
      next += 1.0;
      long long t1, i1;
      if (!read_cpu(t1, i1)) {continue;}
      long long k1 = tool_ticks();
      double dt = static_cast<double>(t1 - t0);
      double cpu = dt > 0 ? 100.0 * (1.0 - (i1 - i0) / dt) : 0.0;
      double tool = dt > 0 ? 100.0 * std::max(0LL, k1 - k0) / dt : 0.0;
      t0 = t1; i0 = i1; k0 = k1;
      double tc = temperature();
      std::lock_guard<std::mutex> lk(m_);
      cpu_.push_back(cpu); tool_.push_back(tool); ram_.push_back(mem_used_mb());
      if (std::isfinite(tc)) {temp_.push_back(tc);}
    }
  }
  std::function<pid_t()> bag_pid_;
  std::atomic<bool> run_{false};
  std::thread th_;
  std::mutex m_;
  std::vector<double> cpu_, tool_, ram_, temp_;
};

// ------------------------------------------------------------------ node
struct Pose2 {double x, y, yaw;};

class DemoNode : public rclcpp::Node
{
public:
  DemoNode()
  : Node("demo_runner")
  {
    declare_parameter<std::string>("poses_file", "~/agv_maps/demo_poses.yaml");
    declare_parameter<std::string>("start", "A");
    declare_parameter<std::string>("goal", "B");
    declare_parameter<int>("runs", 1);
    declare_parameter<bool>("round_trip", false);
    declare_parameter<bool>("prompt_between", false);
    declare_parameter<double>("pause_between", 3.0);
    declare_parameter<std::string>("pause_topic", "/agv/nav_pause");
    declare_parameter<std::string>("watch_external_pause", "auto");     // auto | true | false
    declare_parameter<bool>("resume_after_pause", true);
    declare_parameter<bool>("wait_imu", true);
    declare_parameter<bool>("record_bag", true);
    declare_parameter<std::vector<std::string>>(
      "bag_topics", {"/scan", "/tf", "/tf_static", "/odom/filtered", "/amcl_pose", "/plan", "/local_plan",
        "/nav2/cmd_vel", "/cmd_vel", "/robot_mode", "/agv/nav_pause", "/agv/nav_gate_active",
        "/external_pause_request"});
    declare_parameter<std::string>("out_dir", "~/agv_runs");
    declare_parameter<double>("goal_timeout", 180.0);
    declare_parameter<std::string>("label", "");
    declare_parameter<double>("max_start_dist", 0.30);     // xe phải đứng gần điểm start (theo AMCL)
    declare_parameter<bool>("allow_far_start", false);     // true: cho xuất phát chỗ khác (chỉ khi cố ý)
    declare_parameter<bool>("require_loc_ok", true);       // nav_mode_gate phải báo định vị OK mới chạy

    client = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    tf_buffer = std::make_shared<tf2_ros::Buffer>(get_clock(), tf2::durationFromSec(10.0));
    tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);
    auto qos = rclcpp::SensorDataQoS();
    mode_pub = create_publisher<std_msgs::msg::Int8>("/robot_mode", 10);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom/filtered", qos, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        speed = std::hypot(m->twist.twist.linear.x, m->twist.twist.angular.z * 0.3);
      });
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data", qos, [this](sensor_msgs::msg::Imu::ConstSharedPtr) {imu_seen = true;});
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", qos, [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {on_scan(*m);});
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
    auto latched = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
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
    match_sub_ = create_subscription<std_msgs::msg::Float32>(
      "/agv/loc_match", 10, [this](std_msgs::msg::Float32::ConstSharedPtr m) {loc_match = m->data;});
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

  void drop_imu_sub() {imu_sub_.reset();}

  std::optional<Pose2> robot_pose(double timeout = 0.5)
  {
    try {
      auto t = tf_buffer->lookupTransform("map", "base_link", tf2::TimePointZero,
          tf2::durationFromSec(timeout));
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
  std::mutex lock;
  std::atomic<bool> nav_pause{false}, watch_ext{false}, paused{false}, imu_seen{false};
  std::atomic<bool> gate_active{false}, gate_seen_true{false}, measuring{false};
  std::atomic<int> ext_pause{-1};
  std::atomic<double> ext_t{0.0}, speed{0.0}, gate_false_t{-1.0}, loc_match{-1.0};
  std::atomic<bool> loc_seen{false};
  double min_clear{std::numeric_limits<double>::infinity()};    // bảo vệ bằng lock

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

  void on_scan(const sensor_msgs::msg::LaserScan & m)
  {
    // Khe hở nhỏ nhất giữa hình chữ nhật thân xe và mọi điểm laser (khi đang đo một chặng).
    static const double FP[4] = {-0.06, 0.54, -0.30, 0.30};    // x_min, x_max, y_min, y_max (base_link)
    if (!measuring) {return;}
    if (!have_laser_tf_) {
      try {
        auto t = tf_buffer->lookupTransform("base_link", m.header.frame_id, tf2::TimePointZero,
            tf2::durationFromSec(0.2));
        ltx_ = t.transform.translation.x; lty_ = t.transform.translation.y; lyaw_ = yaw_of(t.transform.rotation);
        have_laser_tf_ = true;
      } catch (const tf2::TransformException &) {
        return;
      }
    }
    const double rmin = std::max(static_cast<double>(m.range_min), 0.05);
    double best = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < m.ranges.size(); ++i) {
      const double r = m.ranges[i];
      if (!std::isfinite(r) || r < rmin || r > 3.0) {continue;}
      const double a = m.angle_min + i * m.angle_increment + lyaw_;
      const double xb = ltx_ + r * std::cos(a), yb = lty_ + r * std::sin(a);
      const double dx = std::max({FP[0] - xb, 0.0, xb - FP[1]});
      const double dy = std::max({FP[2] - yb, 0.0, yb - FP[3]});
      best = std::min(best, std::hypot(dx, dy));
    }
    std::lock_guard<std::mutex> lk(lock);
    min_clear = std::min(min_clear, best);
  }

  std::string reason_;
  bool have_laser_tf_{false};
  double ltx_{0}, lty_{0}, lyaw_{0};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr gate_sub_, ext_sub_, pause_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr reason_sub_, loc_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr match_sub_;
  std::string gate_reason_, loc_status_;
  rclcpp::TimerBase::SharedPtr timer_;
};

// ------------------------------------------------------------------ trạng thái của một goal
struct GoalState
{
  std::mutex m;
  bool responded{false}, accepted{false}, done{false};
  GoalHandle::SharedPtr handle;
  rclcpp_action::ResultCode code{rclcpp_action::ResultCode::UNKNOWN};
  int recov{0};
  bool is_done() {std::lock_guard<std::mutex> lk(m); return done;}
};

class SetupError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

// ------------------------------------------------------------------ runner
class Runner
{
public:
  explicit Runner(std::shared_ptr<DemoNode> n)
  : n_(std::move(n)), mon_([this]() {return bag_pid_.load();}) {}

  void prepare()
  {
    const auto pf = expand(n_->get_parameter("poses_file").as_string());
    load_poses(pf);
    start_ = n_->get_parameter("start").as_string();
    goal_ = n_->get_parameter("goal").as_string();
    for (const auto & k : {start_, goal_}) {
      if (!poses_.count(k)) {
        throw SetupError("LỖI: không có điểm " + k + " trong " + pf + " (ros2 run agv_navigation save_pose " + k + ")");
      }
    }
    if (n_->get_parameter("wait_imu").as_bool()) {
      std::cout << "Chờ /imu/data (IMU calib xong) ..." << std::endl;
      double t_end = now_s() + 120;
      while (!n_->imu_seen && now_s() < t_end && !g_stop) {sleep_s(0.2);}
      if (!n_->imu_seen) {std::cout << "CẢNH BÁO: chưa thấy /imu/data sau 120 s, vẫn chạy tiếp" << std::endl;}
    }
    n_->drop_imu_sub();
    std::cout << "Chờ Nav2 (action navigate_to_pose) ..." << std::endl;
    if (!n_->client->wait_for_action_server(std::chrono::seconds(60))) {
      throw SetupError("LỖI: không thấy action server navigate_to_pose - Nav2 (bringup.launch.py) đã chạy chưa?");
    }
    // Action server có từ lúc configure; Nav2 chỉ nhận goal khi bt_navigator đã ACTIVE (bringup có thể hỏng giữa chừng:
    // "Failed to bring up all requested nodes" -> goal BỊ TỪ CHỐI, như trên xe 27/11).
    {
      const std::string label = wait_lifecycle_active("bt_navigator", 30.0);
      if (label != "active") {
        throw SetupError(
                "LỖI: Nav2 chưa khởi động xong (bt_navigator: " + label + ").\n"
                "   Xem terminal bringup: nếu có dòng 'Failed to bring up all requested nodes' -> Ctrl+C bringup, "
                "chờ vài giây rồi chạy lại bringup.launch.py, đợi dòng 'Managed nodes are active'.");
      }
    }
    std::cout << "Chờ định vị (TF map -> base_link) ..." << std::endl;
    double t_end = now_s() + 30;
    while (!n_->robot_pose() && now_s() < t_end && !g_stop) {sleep_s(0.2);}
    if (!n_->robot_pose()) {throw SetupError("LỖI: chưa có TF map -> base_link (AMCL chưa định vị?)");}
    if (find_node("nav_mode_gate").empty()) {
      throw SetupError("LỖI: nav_mode_gate không chạy (bringup.launch.py / navigation.launch.py tự chạy nó)");
    }
    std::string mode = n_->get_parameter("watch_external_pause").as_string();
    std::transform(mode.begin(), mode.end(), mode.begin(), ::tolower);
    if (mode == "auto") {
      const auto ctrl = find_node("robot_main_controller");
      if (ctrl.empty()) {throw SetupError("LỖI: không thấy robot_main_controller (agv.service có chạy không?)");}
      auto pc = std::make_shared<rclcpp::AsyncParametersClient>(n_, ctrl);
      if (!pc->wait_for_service(std::chrono::seconds(3))) {
        throw SetupError("LỖI: không đọc được tham số của robot_main_controller");
      }
      auto fut = pc->get_parameters({"nav_cmd_topic", "nav_use_external_pause"});
      if (fut.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
        throw SetupError("LỖI: không đọc được tham số của robot_main_controller");
      }
      auto ps = fut.get();
      if (ps.size() < 2 || ps[0].get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
        throw SetupError("LỖI: robot_main_controller chưa có mode 0x07 (cài stage2 + restart agv.service)");
      }
      n_->watch_ext = ps[1].get_type() == rclcpp::ParameterType::PARAMETER_BOOL ? ps[1].as_bool() : true;
    } else {
      n_->watch_ext = (mode == "1" || mode == "true" || mode == "yes" || mode == "on");
    }
    std::cout << "Theo dõi /external_pause_request: "
              << (n_->watch_ext ? "CÓ" : "KHÔNG (nav_use_external_pause = false)") << std::endl;
    sleep_s(1.2);
    if (n_->paused) {
      std::cout << "Đang PAUSE (" << n_->pause_reason() << ") - xe sẽ chờ tới khi được phép chạy." << std::endl;
    }
    const std::string fix = "-> Đưa xe về khít băng keo " + start_ + ", chạy: ros2 run agv_navigation set_pose " +
      start_ + " , lái chậm ~1 m rồi về lại, ros2 run agv_navigation check_localization " + start_ +
      " phải ĐẠT, rồi chạy lại demo_runner.";
    if (n_->get_parameter("require_loc_ok").as_bool()) {
      std::cout << "Kiểm tra định vị (nav_mode_gate: odom không reset, laser khớp bản đồ) ..." << std::endl;
      const std::string ls = wait_loc_ok(8.0);
      if (!n_->loc_seen) {
        std::cout << "CẢNH BÁO: không nhận /agv/loc_status (nav_mode_gate bản cũ?) - bỏ qua kiểm tra định vị"
                  << std::endl;
      } else if (ls != "OK") {
        throw SetupError("LỖI ĐỊNH VỊ: " + ls + "\n" + fix);
      } else {
        std::cout << "Định vị OK: laser khớp bản đồ " << fmt("%.0f", n_->loc_match * 100) << "%" << std::endl;
      }
    }
    auto here = n_->robot_pose();
    const auto & s = poses_[start_];
    if (here) {
      const double d0 = std::hypot(here->x - s.x, here->y - s.y);
      const double dmax = n_->get_parameter("max_start_dist").as_double();
      if (d0 > dmax) {
        if (!n_->get_parameter("allow_far_start").as_bool()) {
          throw SetupError(
                  "LỖI: theo AMCL xe đang cách điểm " + start_ + " " + fmt("%.2f", d0) + " m (> " + fmt("%.2f", dmax) +
                  " m): xe chưa đứng ở " + start_ + " hoặc AMCL đã lạc.\n" + fix +
                  "\n   (Cố ý xuất phát chỗ khác: thêm -p allow_far_start:=true)");
        }
        std::cout << "CẢNH BÁO: xe đang cách điểm " << start_ << " " << fmt("%.2f", d0)
                  << " m (theo AMCL), allow_far_start = true: lượt đầu đi từ chỗ hiện tại." << std::endl;
      }
    }
    const auto label = n_->get_parameter("label").as_string();
    out_ = (fs::path(expand(n_->get_parameter("out_dir").as_string())) /
      ("demo_" + stamp_str() + (label.empty() ? "" : "_" + label))).string();
    fs::create_directories(out_);
  }

  void run()
  {
    const int runs = static_cast<int>(n_->get_parameter("runs").as_int());
    const bool rt = n_->get_parameter("round_trip").as_bool();
    const double pb = n_->get_parameter("pause_between").as_double();
    for (int k = 1; k <= runs && !g_stop && !abort_all_; ++k) {
      note_.clear();
      if (n_->get_parameter("prompt_between").as_bool()) {
        std::cout << "\nLượt " << k << ": đặt / đổi thùng (xe đang ở " << start_
                  << "). Gõ ghi chú (vd: thung giua, thung lech trai) rồi Enter để chạy: " << std::flush;
        if (!std::getline(std::cin, note_)) {note_.clear(); std::cin.clear();}
      } else if (k > 1) {
        sleep_s(pb);
      }
      if (g_stop) {break;}
      bag_start("luot_" + std::to_string(k));
      const auto st = leg(k, start_, goal_);
      if (rt && !g_stop && !abort_all_ && st == "ĐẾN NƠI") {
        sleep_s(pb);
        leg(k, goal_, start_);
      }
      bag_stop();
    }
    report();
  }

  void cancel_all()
  {
    std::shared_ptr<GoalState> gs;
    {
      std::lock_guard<std::mutex> lk(gm_);
      gs = cur_;
    }
    if (gs) {
      GoalHandle::SharedPtr h;
      {
        std::lock_guard<std::mutex> lk(gs->m);
        h = gs->handle;
      }
      if (h) {
        try {n_->client->async_cancel_goal(h);} catch (...) {}
      }
    }
    n_->drop_to_stop_mode();
  }

  void bag_stop()
  {
    pid_t pid = bag_pid_.exchange(0);
    if (pid <= 0) {return;}
    ::kill(-pid, SIGINT);
    double t_end = now_s() + 10.0;
    int status = 0;
    while (now_s() < t_end) {
      if (::waitpid(pid, &status, WNOHANG) == pid) {return;}
      sleep_s(0.1);
    }
    ::kill(-pid, SIGKILL);
    ::waitpid(pid, &status, 0);
  }

private:
  struct P {double x, y, yaw;};

  void load_poses(const std::string & path)
  {
    if (!fs::exists(path)) {return;}
    YAML::Node root = YAML::LoadFile(path);
    for (auto it = root.begin(); it != root.end(); ++it) {
      const auto & v = it->second;
      if (v.IsMap() && v["x"] && v["y"] && v["yaw"]) {
        poses_[it->first.as<std::string>()] = P{v["x"].as<double>(), v["y"].as<double>(), v["yaw"].as<double>()};
      }
    }
  }

  // Trạng thái lifecycle của một node Nav2 ("active", "inactive", ...), chờ tới khi active (tối đa timeout giây).
  std::string wait_lifecycle_active(const std::string & name, double timeout)
  {
    const auto full = find_node(name);
    if (full.empty()) {return "không thấy node";}
    auto cli = n_->create_client<lifecycle_msgs::srv::GetState>(full + "/get_state");
    const double t_end = now_s() + timeout;
    std::string label = "không trả lời";
    bool told = false;
    while (!g_stop && now_s() < t_end) {
      if (cli->wait_for_service(std::chrono::seconds(1))) {
        auto fut = cli->async_send_request(std::make_shared<lifecycle_msgs::srv::GetState::Request>());
        if (fut.wait_for(std::chrono::seconds(2)) == std::future_status::ready) {
          const auto st = fut.get()->current_state;
          label = st.label;
          if (st.id == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {return "active";}
          if (!told) {
            std::cout << "  " << name << " đang '" << label << "', chờ Nav2 kích hoạt xong ..." << std::endl;
            told = true;
          }
        }
      }
      sleep_s(1.0);
    }
    return label;
  }

  // Chờ nav_mode_gate báo định vị "OK" (tối đa timeout giây). Trả về trạng thái cuối cùng.
  std::string wait_loc_ok(double timeout)
  {
    const double t_end = now_s() + timeout;
    std::string ls;
    while (!g_stop) {
      ls = n_->loc_status();
      if (n_->loc_seen && ls == "OK") {break;}
      if (now_s() > t_end) {break;}
      sleep_s(0.2);
    }
    return ls.empty() ? "chưa nhận trạng thái định vị" : ls;
  }

  std::string find_node(const std::string & wanted)
  {
    double t_end = now_s() + 8.0;      // DDS discovery có thể mất vài giây
    while (now_s() < t_end && !g_stop) {
      for (const auto & full : n_->get_node_names()) {
        auto p = full.rfind('/');
        if (full.substr(p + 1) == wanted) {return full;}
      }
      sleep_s(0.3);
    }
    return "";
  }

  void bag_start(const std::string & name)
  {
    if (!n_->get_parameter("record_bag").as_bool()) {return;}
    std::vector<std::string> args = {"ros2", "bag", "record", "-o", (fs::path(out_) / name).string()};
    const auto topics = n_->get_parameter("bag_topics").as_string_array();
    for (const auto & t : topics) {args.push_back(t);}
    pid_t pid = ::fork();
    if (pid == 0) {
      ::setsid();
      int fd = ::open("/dev/null", O_RDWR);
      if (fd >= 0) {::dup2(fd, 0); ::dup2(fd, 1); ::dup2(fd, 2);}
      std::vector<char *> av;
      for (auto & a : args) {av.push_back(const_cast<char *>(a.c_str()));}
      av.push_back(nullptr);
      ::execvp("ros2", av.data());
      ::_exit(127);
    }
    if (pid > 0) {bag_pid_ = pid;}
  }

  std::shared_ptr<GoalState> send_goal(const std::string & key)
  {
    auto gs = std::make_shared<GoalState>();
    const auto & p = poses_[key];
    NavigateToPose::Goal g;
    g.pose.header.frame_id = "map";
    g.pose.header.stamp = n_->now();
    g.pose.pose.position.x = p.x;
    g.pose.pose.position.y = p.y;
    g.pose.pose.orientation.z = std::sin(p.yaw / 2.0);
    g.pose.pose.orientation.w = std::cos(p.yaw / 2.0);
    rclcpp_action::Client<NavigateToPose>::SendGoalOptions opt;
    opt.goal_response_callback = [gs](GoalHandle::SharedPtr h) {
        std::lock_guard<std::mutex> lk(gs->m);
        gs->responded = true;
        gs->accepted = static_cast<bool>(h);
        gs->handle = h;
      };
    opt.feedback_callback = [gs](GoalHandle::SharedPtr, const std::shared_ptr<const NavigateToPose::Feedback> fb) {
        std::lock_guard<std::mutex> lk(gs->m);
        gs->recov = fb->number_of_recoveries;
      };
    opt.result_callback = [gs](const GoalHandle::WrappedResult & r) {
        std::lock_guard<std::mutex> lk(gs->m);
        gs->code = r.code;
        gs->done = true;
      };
    {
      std::lock_guard<std::mutex> lk(gm_);
      cur_ = gs;
    }
    n_->client->async_send_goal(g, opt);
    return gs;
  }

  void cancel_and_stop(const std::shared_ptr<GoalState> & gs)
  {
    GoalHandle::SharedPtr h;
    {
      std::lock_guard<std::mutex> lk(gs->m);
      h = gs->handle;
    }
    if (h) {
      try {n_->client->async_cancel_goal(h);} catch (...) {}
    }
    double t_end = now_s() + 5.0;
    while (!gs->is_done() && now_s() < t_end) {sleep_s(0.02);}
    n_->drop_to_stop_mode();
  }

  std::string leg(int run, const std::string & src, const std::string & dst)
  {
    std::cout << "\n=== Lượt " << run << ": " << src << "->" << dst << " ===" << std::endl;
    std::string extra;
    if (n_->get_parameter("require_loc_ok").as_bool() && n_->loc_seen) {
      const std::string ls = wait_loc_ok(5.0);
      if (ls != "OK") {
        std::cout << "  KHÔNG chạy chặng này - định vị không tin được: " << ls << std::endl;
        abort_all_ = true;
        extra = ls;
      }
    }
    mon_.start();
    const double t0 = now_s();
    int pauses = 0, recov = 0;
    std::vector<double> stop_times;
    std::string status;
    const double timeout = n_->get_parameter("goal_timeout").as_double();
    std::vector<Pose2> track;
    {
      std::lock_guard<std::mutex> lk(n_->lock);
      n_->min_clear = std::numeric_limits<double>::infinity();
    }
    n_->measuring = true;
    if (abort_all_) {status = "ĐỊNH VỊ LỖI";}
    while (status.empty() && !g_stop) {
      if (n_->paused && !g_stop) {std::cout << "  chờ được phép chạy (" << n_->pause_reason() << ") ..." << std::endl;}
      while (n_->paused && !g_stop) {sleep_s(0.2);}
      if (g_stop) {break;}
      n_->gate_seen_true = false;
      auto gs = send_goal(dst);
      double t_resp = now_s() + 10.0;
      bool responded = false, accepted = false;
      while (now_s() < t_resp && !g_stop) {
        {
          std::lock_guard<std::mutex> lk(gs->m);
          responded = gs->responded; accepted = gs->accepted;
        }
        if (responded) {break;}
        sleep_s(0.02);
      }
      if (!responded || !accepted) {
        std::cout << "  Nav2 TỪ CHỐI goal (Nav2 chưa active? điểm đích nằm trong vật cản?) - xem terminal bringup"
                  << std::endl;
        status = "BỊ TỪ CHỐI";
        abort_all_ = true;
        break;
      }
      bool resend = false;
      const double t_goal = now_s();
      double last_track = 0.0;
      while (!gs->is_done() && !g_stop) {
        const double now = now_s();
        if (now - last_track >= 0.2) {
          if (auto p = n_->robot_pose(0.05)) {track.push_back(*p);}
          last_track = now;
        }
        if (!n_->gate_seen_true && now - t_goal > 3.0) {
          extra = n_->gate_reason();
          std::cout << "  nav_mode_gate KHÔNG cho Nav2 lái: " << extra << " -> huỷ goal" << std::endl;
          cancel_and_stop(gs);
          status = "GATE CHẶN";
          abort_all_ = true;
          break;
        }
        if (n_->paused) {
          ++pauses;
          const double tp = now_s();
          std::cout << "  PAUSE (" << n_->pause_reason() << "): huỷ goal, chờ xe dừng ..." << std::endl;
          cancel_and_stop(gs);
          while (now_s() - tp < 5.0 && n_->speed >= 0.01) {sleep_s(0.05);}
          stop_times.push_back(now_s() - tp);
          std::cout << "  xe dừng sau " << fmt("%.2f", stop_times.back()) << " s" << std::endl;
          if (!n_->get_parameter("resume_after_pause").as_bool()) {status = "PAUSE"; break;}
          resend = true;      // vòng ngoài chờ nhả pause rồi gửi lại goal
          break;
        }
        if (n_->gate_seen_true && !n_->gate_active && n_->gate_false_for() > 1.0 && !gs->is_done()) {
          // gate ngừng giữ 0x07 giữa chặng (định vị hỏng, odom reset, App kết nối ...): xe đã tự dừng, huỷ goal
          extra = n_->gate_reason();
          std::cout << "  nav_mode_gate NGỪNG cho Nav2 lái giữa chặng: " << extra << " -> huỷ goal, dừng" << std::endl;
          cancel_and_stop(gs);
          status = "GATE CHẶN";
          abort_all_ = true;
          break;
        }
        if (now - t0 > timeout) {
          std::cout << "  QUÁ GIỜ: huỷ goal" << std::endl;
          cancel_and_stop(gs);
          status = "QUÁ GIỜ";
          break;
        }
        sleep_s(0.05);
      }
      {
        std::lock_guard<std::mutex> lk(gs->m);
        recov += gs->recov;
        if (status.empty() && !resend && gs->done) {
          switch (gs->code) {
            case rclcpp_action::ResultCode::SUCCEEDED: status = "ĐẾN NƠI"; break;
            case rclcpp_action::ResultCode::ABORTED: status = "THẤT BẠI"; break;
            case rclcpp_action::ResultCode::CANCELED: status = "ĐÃ HUỶ"; break;
            default: status = "mã " + std::to_string(static_cast<int>(gs->code)); break;
          }
        }
      }
    }
    n_->measuring = false;
    if (g_stop && status.empty()) {status = "NGỪNG (Ctrl+C)";}
    const double dur = now_s() - t0;
    const Usage u = mon_.stop();
    sleep_s(0.5);
    auto pose = n_->robot_pose();
    const auto & goal = poses_[dst];
    double e_xy = NAN, e_yaw = NAN;
    if (pose) {
      e_xy = std::hypot(pose->x - goal.x, pose->y - goal.y);
      e_yaw = wrap(pose->yaw - goal.yaw) * 180.0 / M_PI;
      track.push_back(*pose);
    }
    const auto & s = poses_[src];
    const double seg = std::max(std::hypot(goal.x - s.x, goal.y - s.y), 1e-6);
    double dev = track.empty() ? NAN : 0.0, dist = 0.0;
    for (size_t i = 0; i < track.size(); ++i) {
      const auto & p = track[i];
      dev = std::max(dev, std::fabs((goal.x - s.x) * (s.y - p.y) - (s.x - p.x) * (goal.y - s.y)) / seg);
      if (i) {dist += std::hypot(p.x - track[i - 1].x, p.y - track[i - 1].y);}
    }
    double clear;
    {
      std::lock_guard<std::mutex> lk(n_->lock);
      clear = n_->min_clear;
    }
    std::string stops;
    for (double x : stop_times) {stops += (stops.empty() ? "" : " ") + fmt("%.2f", x);}
    std::vector<std::string> row = {
      std::to_string(run), src + "->" + dst, status, note_ + (extra.empty() ? "" : (note_.empty() ? "" : "; ") + extra),
      fmt("%.1f", dur), fmt("%.1f", e_xy * 100),
      fmt("%.1f", e_yaw), fmt("%.1f", clear * 100), fmt("%.1f", dev * 100), fmt("%.2f", dist),
      std::to_string(recov), std::to_string(pauses), stops, fmt("%.1f", u.cpu_avg), fmt("%.1f", u.cpu_max),
      fmt("%.1f", u.tool_avg), fmt("%.1f", u.cpu_avg - u.tool_avg), fmt("%.0f", u.ram_max), fmt("%.1f", u.temp_max)};
    rows_.push_back(row);
    if (status == "ĐẾN NƠI") {
      ok_xy_.push_back(e_xy * 100); ok_yaw_.push_back(std::fabs(e_yaw)); ok_t_.push_back(dur);
    }
    if (std::isfinite(clear)) {clears_.push_back(clear * 100);}
    if (std::isfinite(u.cpu_avg) && std::isfinite(u.tool_avg)) {nav_cpu_.push_back(u.cpu_avg - u.tool_avg);}
    std::cout << "  " << status << ": " << fmt("%.1f", dur) << " s, sai số " << row[5] << " cm / " << row[6]
              << "°, khe hở min " << row[7] << " cm, lệch ngang max " << row[8] << " cm, CPU tb " << row[13]
              << "% max " << row[14] << "% (công cụ đo " << row[15] << "%, còn lại " << row[16] << "%), RAM max "
              << row[17] << " MB, nhiệt max " << row[18] << std::endl;
    std::lock_guard<std::mutex> lk(gm_);
    cur_.reset();
    return status;
  }

  void report()
  {
    if (rows_.empty()) {return;}
    const std::vector<std::string> keys = {
      "luot", "chang", "ket_qua", "ghi_chu", "thoi_gian_s", "sai_so_cm", "sai_so_goc_deg", "khe_ho_min_cm",
      "lech_ngang_max_cm", "quang_duong_m", "recovery", "pause", "dung_sau_pause_s", "cpu_tb", "cpu_max",
      "cpu_cong_cu_do", "cpu_tru_cong_cu", "ram_max_mb", "nhiet_max"};
    {
      std::ofstream f(fs::path(out_) / "ket_qua.csv");
      for (size_t i = 0; i < keys.size(); ++i) {f << (i ? "," : "") << keys[i];}
      f << "\n";
      for (const auto & r : rows_) {
        for (size_t i = 0; i < r.size(); ++i) {
          std::string c = r[i];
          std::replace(c.begin(), c.end(), ',', ';');
          f << (i ? "," : "") << c;
        }
        f << "\n";
      }
    }
    const std::vector<std::string> heads = {
      "Lượt", "Chặng", "Kết quả", "Ghi chú", "Thời gian (s)", "Sai số (cm)", "Sai số góc (°)", "Khe hở min (cm)",
      "Lệch ngang max (cm)", "Quãng đường (m)", "Recovery", "Pause", "Dừng sau pause (s)", "CPU tb %", "CPU max %",
      "CPU công cụ đo %", "CPU trừ công cụ %", "RAM max MB", "Nhiệt max °C"};
    std::ostringstream summ;
    summ << "\nĐến nơi " << ok_xy_.size() << "/" << rows_.size() << " chặng.";
    auto avg = [](const std::vector<double> & v) {double s = 0; for (double x : v) {s += x;} return s / v.size();};
    if (!ok_xy_.empty()) {
      summ << " Sai số vị trí tb " << fmt("%.1f", avg(ok_xy_)) << " cm (max "
           << fmt("%.1f", *std::max_element(ok_xy_.begin(), ok_xy_.end())) << "), góc tb "
           << fmt("%.1f", avg(ok_yaw_)) << "°, thời gian tb " << fmt("%.1f", avg(ok_t_)) << " s.";
      if (!clears_.empty()) {
        summ << " Khe hở nhỏ nhất thân xe - vật cản: "
             << fmt("%.1f", *std::min_element(clears_.begin(), clears_.end())) << " cm (ngưỡng >= 10 cm).";
      }
    }
    if (!nav_cpu_.empty()) {
      summ << "\nCPU cả máy trừ công cụ đo (demo_runner + rosbag) tb " << fmt("%.1f", avg(nav_cpu_))
           << "% (ngưỡng < 75%).";
    }
    summ << "\nSai số ở đây theo AMCL (xe tự ước lượng). Đo thêm bằng thước từ tâm trục bánh sau tới băng keo đích "
            "để có sai số thật. Khe hở tính từ /scan tới hình chữ nhật thân xe 0.6 x 0.6 m (mọi vật: thùng, tường, "
            "bàn ghế, cả người đứng gần).";
    const std::string text = "## Kết quả demo_runner\n\n" + md_table(rows_, heads) + "\n" + summ.str() + "\n";
    std::ofstream(fs::path(out_) / "ket_qua.md") << text;
    std::cout << "\n" << text << "\nĐã lưu: " << out_ << std::endl;
  }

  std::shared_ptr<DemoNode> n_;
  std::map<std::string, P> poses_;
  std::string start_, goal_, out_, note_;
  std::vector<std::vector<std::string>> rows_;
  std::vector<double> ok_xy_, ok_yaw_, ok_t_, clears_, nav_cpu_;
  std::atomic<pid_t> bag_pid_{0};
  bool abort_all_{false};
  Monitor mon_;
  std::mutex gm_;
  std::shared_ptr<GoalState> cur_;
};

static void on_sigint(int)
{
  g_stop = true;
}

int main(int argc, char ** argv)
{
  // Tự xử lý Ctrl+C: huỷ goal + đưa xe về 0x01 trước khi tắt ROS.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  struct sigaction sa {};
  sa.sa_handler = on_sigint;
  sigemptyset(&sa.sa_mask);
  sa.sa_flags = 0;                 // không SA_RESTART: getline() đang chờ Enter cũng thoát khi Ctrl+C
  sigaction(SIGINT, &sa, nullptr);
  sigaction(SIGTERM, &sa, nullptr);

  auto node = std::make_shared<DemoNode>();
  rclcpp::executors::SingleThreadedExecutor ex;
  ex.add_node(node);
  std::thread spin_th([&ex]() {ex.spin();});

  int code = 0;
  {
    Runner runner(node);
    std::atomic<bool> done{false};
    std::thread watcher([&]() {      // Ctrl+C lúc đang chạy: huỷ goal ngay (vòng chính sẽ thấy g_stop và kết thúc)
        bool told = false;
        while (!done) {
          if (g_stop && !told) {
            std::cout << "\nCtrl+C: huỷ goal, dừng xe ..." << std::endl;
            runner.cancel_all();
            told = true;
          }
          sleep_s(0.05);
        }
      });
    try {
      runner.prepare();
      runner.run();
    } catch (const SetupError & e) {
      std::cout << e.what() << std::endl;
      code = 1;
    } catch (const std::exception & e) {
      std::cout << "LỖI: " << e.what() << std::endl;
      code = 1;
    }
    runner.cancel_all();
    runner.bag_stop();
    done = true;
    watcher.join();
    sleep_s(0.3);
  }
  ex.cancel();
  spin_th.join();
  rclcpp::shutdown();
  return code;
}
