// Bước 6-7: giữ robot_mode = 0x07 (NAV2) CHỈ khi đang có goal Nav2, không ai khác đang điều khiển
// VÀ xe đang định vị đúng. Bản C++ (thay agv_navigation/nav_mode_gate.py, cùng tên node / topic / tham số cũ).
//
//   (navigation.launch.py tự chạy node này)
//   ros2 run agv_nav_cpp nav_mode_gate --ros-args -p always_on:=true -p check_localization:=false   # test kê bánh
//
// Phát /robot_mode = 7 (10 Hz) khi đủ TẤT CẢ:
//   1. Có goal NavigateToPose đang chạy (ACCEPTED / EXECUTING / CANCELING) - hoặc always_on:=true.
//   2. /control_source == 0 (App giữ quyền, không phải PLC/Follow), tin còn mới trong 1 s.
//   3. Không có node nào khác gửi robot_mode khác 7 trong 'yield_time' giây (App lái đang kết nối -> nhường).
//   4. (check_localization, v1.3) Định vị còn tin được - quy tắc an toàn "lỗi TF/LiDAR/odom thì không cho tự đi":
//      - odom KHÔNG bị reset (agv.service khởi động lại làm /odom/filtered nhảy về 0: AMCL hiểu nhầm là xe vừa đi
//        và lạc - đã gặp trên xe 27/11). Bị reset -> chặn tới khi đặt lại vị trí (set_pose A, tức là /initialpose);
//      - có /map, /scan còn mới (<= scan_timeout) và tra được TF map -> laser;
//      - tỉ lệ điểm laser nằm cách vật trên bản đồ <= 0.10 m, trung bình 2 s, KHÔNG dưới lost_below (45%).
//        Đo trên bag thật: chạy đúng 57-92% (có thùng + người đứng gần: thấp nhất 57%), AMCL lạc 22-37%.
//        Đã chặn vì lạc thì chỉ mở lại khi trung bình >= ok_above (55%).
// Khi không còn phát 7, robot_main_controller tự về 0x01 sau nav_mode_timeout (1 s) -> xe dừng.
// Topic phụ: /agv/nav_gate_active (Bool), /agv/nav_gate_reason (String, lý do đang chặn), /agv/loc_match (Float32),
// /agv/loc_status (String: "OK" hoặc lý do định vị không tin được - có cả khi chưa có goal).

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "action_msgs/msg/goal_status.hpp"
#include "action_msgs/msg/goal_status_array.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int8.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using action_msgs::msg::GoalStatus;
using action_msgs::msg::GoalStatusArray;

static double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

class NavModeGate : public rclcpp::Node
{
public:
  NavModeGate()
  : Node("nav_mode_gate")
  {
    rate_ = declare_parameter<double>("rate", 10.0);
    always_on_ = declare_parameter<bool>("always_on", false);
    require_source_ = declare_parameter<bool>("require_control_source", true);
    yield_time_ = declare_parameter<double>("yield_time", 0.5);
    const auto status_topic =
      declare_parameter<std::string>("status_topic", "/navigate_to_pose/_action/status");
    check_loc_ = declare_parameter<bool>("check_localization", true);
    match_tol_ = declare_parameter<double>("match_tol", 0.10);
    lost_below_ = declare_parameter<double>("lost_below", 0.45);
    ok_above_ = declare_parameter<double>("ok_above", 0.55);
    window_ = declare_parameter<double>("match_window", 2.0);
    scan_timeout_ = declare_parameter<double>("scan_timeout", 1.0);
    jump_m_ = declare_parameter<double>("odom_jump_m", 0.25);
    jump_rad_ = declare_parameter<double>("odom_jump_deg", 25.0) * M_PI / 180.0;
    // v1.4: chế độ khám phá (SLAM) - bản đồ đang lớn dần nên "laser khớp bản đồ" không nói lên lạc hay không:
    // explore.launch.py đặt match_check:=false (vẫn giữ kiểm tra odom reset, /scan, /map, TF).
    match_check_ = declare_parameter<bool>("match_check", true);
    reset_hint_ = declare_parameter<std::string>(
      "reset_hint", "đưa xe về băng keo A rồi: ros2 run agv_navigation set_pose A");
    if (rate_ <= 0.0) {rate_ = 10.0;}

    mode_pub_ = create_publisher<std_msgs::msg::Int8>("/robot_mode", 10);
    active_pub_ = create_publisher<std_msgs::msg::Bool>("/agv/nav_gate_active", 10);
    reason_pub_ = create_publisher<std_msgs::msg::String>(
      "/agv/nav_gate_reason", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
    match_pub_ = create_publisher<std_msgs::msg::Float32>("/agv/loc_match", 10);
    loc_pub_ = create_publisher<std_msgs::msg::String>(
      "/agv/loc_status", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());

    auto latched = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    status_sub_ = create_subscription<GoalStatusArray>(
      status_topic, latched, [this](GoalStatusArray::ConstSharedPtr msg) {
        bool active = false;
        for (const auto & s : msg->status_list) {
          if (s.status == GoalStatus::STATUS_ACCEPTED || s.status == GoalStatus::STATUS_EXECUTING ||
          s.status == GoalStatus::STATUS_CANCELING)
          {
            active = true;
            break;
          }
        }
        goal_active_ = active;
      });
    source_sub_ = create_subscription<std_msgs::msg::Int8>(
      "/control_source", 10, [this](std_msgs::msg::Int8::ConstSharedPtr msg) {
        control_source_ = msg->data;
        source_t_ = now_s();
      });
    mode_sub_ = create_subscription<std_msgs::msg::Int8>(
      "/robot_mode", 10, [this](std_msgs::msg::Int8::ConstSharedPtr msg) {
        if (msg->data != kNavMode) {   // tin 7 có thể là của chính node này hoặc nút NAV2 của App
          if (msg->data == 1 && now_s() - self_stop_t_ < 0.6) {return;}   // lệnh dừng do chính node này gửi
          foreign_mode_ = msg->data;
          foreign_t_ = now_s();
        }
      });

    if (check_loc_) {
      tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
      tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
      map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        declare_parameter<std::string>("map_topic", "/map"), latched,
        [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {on_map(*m);});
      scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        declare_parameter<std::string>("scan_topic", "/scan"), rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {on_scan(*m);});
      odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        declare_parameter<std::string>("odom_topic", "/odom/filtered"), rclcpp::SensorDataQoS(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {on_odom(*m);});
      init_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        declare_parameter<std::string>("initialpose_topic", "/initialpose"), 10,
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr) {
          if (odom_reset_) {
            RCLCPP_INFO(get_logger(), "Nhận /initialpose (set_pose): bỏ chặn do odom reset");
          }
          odom_reset_ = false;
          hist_.clear();          // tính lại tỉ lệ khớp theo vị trí mới
        });
    }

    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate_), [this]() {tick();});
    RCLCPP_INFO(
      get_logger(), "nav_mode_gate (C++) sẵn sàng: chỉ phát robot_mode = 7 khi có goal Nav2%s%s",
      check_loc_ ? ", odom không bị reset và laser khớp bản đồ" : " (KHÔNG kiểm tra định vị)",
      always_on_ ? " (always_on: LUÔN PHÁT - chỉ dùng khi test kê bánh)" : "");
  }

private:
  static constexpr int8_t kNavMode = 7;

  double now_s() const
  {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  // ---------------------------------------------------------------- định vị
  void on_map(const nav_msgs::msg::OccupancyGrid & m)
  {
    const int w = static_cast<int>(m.info.width), h = static_cast<int>(m.info.height);
    if (w <= 0 || h <= 0 || m.info.resolution <= 0.0) {return;}
    res_ = m.info.resolution;
    mw_ = w; mh_ = h;
    mox_ = m.info.origin.position.x; moy_ = m.info.origin.position.y;
    moyaw_ = yaw_of(m.info.origin.orientation);
    const int k = static_cast<int>(std::ceil(match_tol_ / res_ - 1e-9));
    // ô "gần vật": trong vòng k ô (chuẩn 8 hướng, như check_localization) có ô bị chiếm (>= 65)
    std::vector<uint8_t> occ(static_cast<size_t>(w) * h, 0), tmp(occ.size(), 0);
    for (size_t i = 0; i < occ.size(); ++i) {occ[i] = m.data[i] >= 65 ? 1 : 0;}
    for (int y = 0; y < h; ++y) {
      for (int x = 0; x < w; ++x) {
        uint8_t v = 0;
        for (int dx = -k; dx <= k && !v; ++dx) {
          const int xx = x + dx;
          if (xx >= 0 && xx < w) {v = occ[static_cast<size_t>(y) * w + xx];}
        }
        tmp[static_cast<size_t>(y) * w + x] = v;
      }
    }
    near_.assign(occ.size(), 0);
    for (int y = 0; y < h; ++y) {
      for (int x = 0; x < w; ++x) {
        uint8_t v = 0;
        for (int dy = -k; dy <= k && !v; ++dy) {
          const int yy = y + dy;
          if (yy >= 0 && yy < h) {v = tmp[static_cast<size_t>(yy) * w + x];}
        }
        near_[static_cast<size_t>(y) * w + x] = v;
      }
    }
    RCLCPP_INFO(get_logger(), "Đã nhận /map %dx%d ô, %.3f m/ô (kiểm tra laser khớp bản đồ)", w, h, res_);
  }

  void on_scan(const sensor_msgs::msg::LaserScan & m)
  {
    last_scan_t_ = now_s();
    if (near_.empty()) {return;}
    geometry_msgs::msg::TransformStamped t;
    try {
      t = tf_buffer_->lookupTransform("map", m.header.frame_id, tf2_ros::fromMsg(m.header.stamp),
          tf2::durationFromSec(0.05));
    } catch (const tf2::TransformException &) {
      try {
        t = tf_buffer_->lookupTransform("map", m.header.frame_id, tf2::TimePointZero);
      } catch (const tf2::TransformException &) {
        tf_ok_ = false;
        return;
      }
    }
    tf_ok_ = true;
    const double lx = t.transform.translation.x, ly = t.transform.translation.y;
    const double lyaw = yaw_of(t.transform.rotation);
    const double c0 = std::cos(-moyaw_), s0 = std::sin(-moyaw_);
    int n = 0, hit = 0;
    for (size_t i = 0; i < m.ranges.size(); ++i) {
      const double r = m.ranges[i];
      if (!std::isfinite(r) || r < std::max(static_cast<double>(m.range_min), 0.30) ||
        r > std::min(static_cast<double>(m.range_max), 10.0))
      {
        continue;
      }
      const double a = lyaw + m.angle_min + i * m.angle_increment;
      double px = lx + r * std::cos(a) - mox_, py = ly + r * std::sin(a) - moy_;
      if (moyaw_ != 0.0) {
        const double qx = c0 * px - s0 * py, qy = s0 * px + c0 * py;
        px = qx; py = qy;
      }
      ++n;
      const int cx = static_cast<int>(std::floor(px / res_)), cy = static_cast<int>(std::floor(py / res_));
      if (cx >= 0 && cx < mw_ && cy >= 0 && cy < mh_ && near_[static_cast<size_t>(cy) * mw_ + cx]) {++hit;}
    }
    if (n < 30) {return;}
    const double now = now_s();
    hist_.emplace_back(now, static_cast<double>(hit) / n);
    while (!hist_.empty() && now - hist_.front().first > window_) {hist_.pop_front();}
    double sum = 0.0;
    for (const auto & h : hist_) {sum += h.second;}
    match_avg_ = sum / hist_.size();
    if (!match_check_) {
      loc_lost_ = false;
    } else if (!loc_lost_ && match_avg_ < lost_below_ && hist_.size() >= 5) {
      loc_lost_ = true;
      RCLCPP_ERROR(
        get_logger(), "Laser chỉ khớp bản đồ %.0f%% (TB %.0f s) < %.0f%%: AMCL có thể đã LẠC -> chặn Nav2",
        match_avg_ * 100, window_, lost_below_ * 100);
    } else if (loc_lost_ && match_avg_ >= ok_above_ && hist_.size() >= 5) {
      loc_lost_ = false;
      RCLCPP_INFO(get_logger(), "Laser khớp bản đồ trở lại %.0f%%: bỏ chặn", match_avg_ * 100);
    }
    std_msgs::msg::Float32 f;
    f.data = static_cast<float>(match_avg_);
    match_pub_->publish(f);
  }

  void on_odom(const nav_msgs::msg::Odometry & m)
  {
    const double x = m.pose.pose.position.x, y = m.pose.pose.position.y, th = yaw_of(m.pose.pose.orientation);
    if (have_odom_) {
      const double d = std::hypot(x - ox_, y - oy_);
      const double dth = std::fabs(std::atan2(std::sin(th - oth_), std::cos(th - oth_)));
      if ((d > jump_m_ || dth > jump_rad_) && !odom_reset_) {
        odom_reset_ = true;
        RCLCPP_ERROR(
          get_logger(), "/odom/filtered NHẢY %.2f m / %.0f° giữa 2 tin (agv.service / ekf vừa khởi động lại?). "
          "Định vị không còn tin được -> chặn Nav2. Cách sửa: %s", d, dth * 180.0 / M_PI, reset_hint_.c_str());
      }
    }
    ox_ = x; oy_ = y; oth_ = th; have_odom_ = true;
  }

  std::string loc_reason() const
  {
    char buf[300];
    if (odom_reset_) {
      return "odom bị reset (agv.service vừa khởi động lại?) -> " + reset_hint_;
    }
    if (near_.empty()) {return "chưa nhận /map (localization hoặc SLAM có chạy không?)";}
    if (now_s() - last_scan_t_ > scan_timeout_) {return "mất /scan (LiDAR)";}
    if (!tf_ok_) {return "không tra được TF map -> laser (AMCL/SLAM chưa định vị?)";}
    if (!match_check_) {return "";}
    if (hist_.size() < 5) {return "đang đo laser khớp bản đồ ...";}
    if (loc_lost_) {
      std::snprintf(
        buf, sizeof(buf), "laser chỉ khớp bản đồ %.0f%% (< %.0f%%): AMCL có thể đã LẠC -> đưa xe về A, "
        "ros2 run agv_navigation set_pose A, lái chậm ~1 m", match_avg_ * 100, lost_below_ * 100);
      return buf;
    }
    return "";
  }

  std::string reason_blocked() const
  {
    const double now = now_s();
    if (!(goal_active_ || always_on_)) {return "idle";}
    if (require_source_) {
      if (control_source_ < -1 || now - source_t_ > 1.0) {
        return "không nhận được /control_source (plc_gateway_node có chạy không?)";
      }
      if (control_source_ != 0) {
        return "control_source = " + std::to_string(control_source_) + " (PLC/Follow đang giữ quyền)";
      }
    }
    if (foreign_mode_ >= 0 && now - foreign_t_ < yield_time_) {
      char buf[200];
      std::snprintf(
        buf, sizeof(buf),
        "có node khác gửi robot_mode = 0x%02X (App lái đang kết nối?) -> nhường. "
        "Ngắt kết nối App hoặc bấm nút NAV2 (0x07) trên App", foreign_mode_);
      return buf;
    }
    if (check_loc_) {return loc_reason();}
    return "";
  }

  void tick()
  {
    const std::string reason = reason_blocked();
    const bool allow = reason.empty();
    if (allow) {
      std_msgs::msg::Int8 m;
      m.data = kNavMode;
      mode_pub_->publish(m);
    }
    // Đang cho Nav2 lái mà định vị hỏng: gửi robot_mode = 1 để xe dừng NGAY (không chờ nav_mode_timeout 1 s).
    // Không làm khi lý do là App / PLC giữ quyền (để họ điều khiển) hay chỉ là hết goal.
    if (!allow && publishing_ && check_loc_ && !loc_reason().empty()) {stop_burst_ = 3;}
    if (stop_burst_ > 0) {
      std_msgs::msg::Int8 m;
      m.data = 1;
      mode_pub_->publish(m);
      self_stop_t_ = now_s();
      --stop_burst_;
    }
    if (allow != publishing_ || (reason != last_reason_ && reason != "idle")) {
      if (allow) {
        RCLCPP_INFO(get_logger(), "GIỮ robot_mode = 0x07 (Nav2 được lái xe)");
      } else if (reason == "idle") {
        RCLCPP_INFO(get_logger(), "Không còn goal: ngừng phát 0x07 (xe tự về 0x01 sau 1 s)");
      } else {
        RCLCPP_WARN(get_logger(), "KHÔNG cho Nav2 lái: %s", reason.c_str());
      }
    }
    if (reason != last_reason_) {
      std_msgs::msg::String s;
      s.data = allow ? "OK" : reason;
      reason_pub_->publish(s);
    }
    if (check_loc_) {            // trạng thái định vị, kể cả khi chưa có goal (demo_runner kiểm tra trước khi chạy)
      const std::string lr = loc_reason();
      if (lr != last_loc_) {
        std_msgs::msg::String s;
        s.data = lr.empty() ? "OK" : lr;
        loc_pub_->publish(s);
        last_loc_ = lr;
      }
    }
    publishing_ = allow;
    last_reason_ = reason;
    std_msgs::msg::Bool b;
    b.data = allow;
    active_pub_->publish(b);
  }

  double rate_{10.0};
  bool always_on_{false};
  bool require_source_{true};
  double yield_time_{0.5};
  bool goal_active_{false};
  int control_source_{-1000};       // < -1: chưa nhận
  double source_t_{0.0};
  int foreign_mode_{-1};
  double foreign_t_{0.0};
  bool publishing_{false};
  std::string last_reason_{"(chưa có)"};
  std::string last_loc_{"(chưa có)"};
  int stop_burst_{0};
  double self_stop_t_{-1e9};

  // định vị
  bool check_loc_{true};
  bool match_check_{true};
  std::string reset_hint_;
  double match_tol_{0.10}, lost_below_{0.45}, ok_above_{0.55}, window_{2.0}, scan_timeout_{1.0};
  double jump_m_{0.25}, jump_rad_{0.436};
  std::vector<uint8_t> near_;
  double res_{0.05}, mox_{0.0}, moy_{0.0}, moyaw_{0.0};
  int mw_{0}, mh_{0};
  std::deque<std::pair<double, double>> hist_;
  double match_avg_{0.0};
  bool loc_lost_{false}, tf_ok_{false};
  double last_scan_t_{-1e9};
  bool have_odom_{false}, odom_reset_{false};
  double ox_{0}, oy_{0}, oth_{0};

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr mode_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr active_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr reason_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr match_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr loc_pub_;
  rclcpp::Subscription<GoalStatusArray>::SharedPtr status_sub_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr source_sub_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr mode_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NavModeGate>());
  rclcpp::shutdown();
  return 0;
}
