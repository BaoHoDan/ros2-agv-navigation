// Bước 6-7: giữ robot_mode = 0x07 (NAV2) CHỈ khi đang có goal Nav2 và không ai khác đang điều khiển.
// Bản C++ (thay bản Python agv_navigation/nav_mode_gate.py, cùng tên node, topic và tham số) - nhẹ CPU hơn trên Pi 4.
//
//   (navigation.launch.py tự chạy node này)
//   ros2 run agv_nav_cpp nav_mode_gate --ros-args -p always_on:=true   # chỉ dùng khi test kê bánh
//
// Quy tắc phát /robot_mode = 7 (10 Hz):
//   1. Có goal NavigateToPose đang chạy (ACCEPTED / EXECUTING / CANCELING) - hoặc always_on:=true.
//   2. /control_source == 0 (App giữ quyền, không phải PLC/Follow), tin còn mới trong 1 s.
//   3. Không có node nào khác gửi robot_mode khác 7 trong 'yield_time' giây gần nhất (App lái đang kết nối
//      gửi robot_mode 40 Hz -> nhường ngay; Space / Emergency Stop 0x01 trên App luôn thắng).
// Khi không còn phát 7, robot_main_controller tự về 0x01 sau nav_mode_timeout (1 s); lệnh Nav2 cũ hết hạn sau 0.5 s.

#include <chrono>
#include <cstdio>
#include <memory>
#include <string>

#include "action_msgs/msg/goal_status.hpp"
#include "action_msgs/msg/goal_status_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int8.hpp"

using action_msgs::msg::GoalStatus;
using action_msgs::msg::GoalStatusArray;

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
    if (rate_ <= 0.0) {rate_ = 10.0;}

    mode_pub_ = create_publisher<std_msgs::msg::Int8>("/robot_mode", 10);
    active_pub_ = create_publisher<std_msgs::msg::Bool>("/agv/nav_gate_active", 10);

    auto status_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    status_sub_ = create_subscription<GoalStatusArray>(
      status_topic, status_qos, [this](GoalStatusArray::ConstSharedPtr msg) {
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
          foreign_mode_ = msg->data;
          foreign_t_ = now_s();
        }
      });
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate_), [this]() {tick();});

    RCLCPP_INFO(
      get_logger(), "nav_mode_gate (C++) sẵn sàng: chỉ phát robot_mode = 7 khi có goal Nav2%s",
      always_on_ ? " (always_on: LUÔN PHÁT - chỉ dùng khi test kê bánh)" : "");
  }

private:
  static constexpr int8_t kNavMode = 7;

  double now_s() const
  {
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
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
    if (allow != publishing_ || (reason != last_reason_ && reason != "idle")) {
      if (allow) {
        RCLCPP_INFO(get_logger(), "GIỮ robot_mode = 0x07 (Nav2 được lái xe)");
      } else if (reason == "idle") {
        RCLCPP_INFO(get_logger(), "Không còn goal: ngừng phát 0x07 (xe tự về 0x01 sau 1 s)");
      } else {
        RCLCPP_WARN(get_logger(), "KHÔNG cho Nav2 lái: %s", reason.c_str());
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
  std::string last_reason_;

  rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr mode_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr active_pub_;
  rclcpp::Subscription<GoalStatusArray>::SharedPtr status_sub_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr source_sub_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr mode_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NavModeGate>());
  rclcpp::shutdown();
  return 0;
}
