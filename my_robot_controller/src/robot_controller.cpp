#include <memory>
#include <chrono>
#include <algorithm>
#include <cmath>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/int8.hpp"
#include "std_msgs/msg/bool.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/twist.hpp"          // [BƯỚC 6] lệnh vận tốc Nav2 (mode 0x07)
#include "sensor_msgs/msg/laser_scan.hpp"       // [BƯỚC 6] theo dõi LiDAR còn sống (mode 0x07)
#include "my_robot_controller/nav_cmd_adapter.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <string>

using namespace std::chrono_literals;

struct WheelSpeeds {
    float left;
    float right;
};

struct Waypoint {
    double x;
    double y;
};

class RobotMainController : public rclcpp::Node {
public:
    RobotMainController() : Node("robot_main_controller") {
        // --- THÔNG SỐ CƠ KHÍ (Nạp từ YAML, có giá trị mặc định an toàn) ---
        R = this->declare_parameter<double>("wheel_radius", 0.035);          // Bán kính bánh xe (m)
        L = this->declare_parameter<double>("half_wheelbase", 0.2625);       // Nửa khoảng cách 2 bánh (m), 2 bánh cách nhau 0.525 m

        // --- THÔNG SỐ ĐIỀU KHIỂN (Đã hiệu chỉnh lại sau khi dùng đúng nửa khoảng cách L) ---
        k_p_linear = this->declare_parameter<double>("k_p_linear", 1.0);
        k_p_angular = this->declare_parameter<double>("k_p_angular", 0.65);  // Giảm từ 1.3 -> 0.65 do dùng đúng L (nhân 2 tốc độ quay thực)
        dist_threshold = this->declare_parameter<double>("dist_threshold", 0.02);   // Cách đích 2cm là coi như tới
        angle_threshold = this->declare_parameter<double>("angle_threshold", 0.05); // Sai số góc chấp nhận được (rad)
        v_max = this->declare_parameter<double>("v_max", 0.3);               // Vận tốc tối đa (m/s)
        w_max = this->declare_parameter<double>("w_max", 0.75);              // Giảm từ 1.5 -> 0.75 rad/s để giữ cùng giới hạn bánh xe
        min_w_d_ = this->declare_parameter<double>("min_w_d", 0.2);          // Giảm từ 0.4 -> 0.2 rad/s để giữ lực nhích tối thiểu tương đương cũ

        // --- THÔNG SỐ PURE PURSUIT ---
        pure_pursuit_v_ = this->declare_parameter<double>("pure_pursuit_v", 0.2);
        lookahead_distance_ = this->declare_parameter<double>("lookahead_distance", 0.30); // Tăng từ 0.15 -> 0.30 m để tránh đánh lái quá gắt

        // --- TẠO QUỸ ĐẠO HÌNH TRÒN CHO PURE PURSUIT (Mode 0x04) ---
        path_.clear();
        double center_x = 1.5, center_y = 1.5, radius = 1.0;
        int num_points = 200; 
        for (int i = 0; i < num_points; ++i) {
            double angle = i * (2.0 * M_PI / num_points);
            path_.push_back({center_x + radius * std::cos(angle), center_y + radius * std::sin(angle)});
        }

        this->declare_parameter<bool>("use_external_safety", true); // Mặc định là bật (true)
        this->get_parameter("use_external_safety", use_external_safety_);

        // --- [BƯỚC 6] MODE 0x07 (NAV2): tham số, giá trị mặc định là giá trị an toàn ---
        const std::string nav_cmd_topic = this->declare_parameter<std::string>("nav_cmd_topic", "/nav2/cmd_vel");
        const std::string nav_scan_topic = this->declare_parameter<std::string>("nav_scan_topic", "/scan");
        const std::string nav_pause_topic = this->declare_parameter<std::string>("nav_pause_topic", "/agv/nav_pause");
        nav_odom_timeout_ = this->declare_parameter<double>("nav_odom_timeout", 0.3);   // odom cũ hơn -> dừng
        nav_scan_timeout_ = this->declare_parameter<double>("nav_scan_timeout", 0.5);   // LiDAR cũ hơn -> dừng
        nav_mode_timeout_ = this->declare_parameter<double>("nav_mode_timeout", 1.0);   // không còn robot_mode=7 -> 0x01
        nav_use_external_pause_ = this->declare_parameter<bool>("nav_use_external_pause", true);
        {
            agv::Nav2CmdAdapter::Params np;
            np.wheel_radius = R;
            np.half_track = L;
            np.v_max = this->declare_parameter<double>("nav_v_max", 0.30);
            np.w_max = this->declare_parameter<double>("nav_w_max", 0.75);
            np.timeout = this->declare_parameter<double>("nav_cmd_timeout", 0.5);       // watchdog lệnh Nav2
            // xoay tại chỗ chậm hơn mức này thì nâng lên (bánh thắng ma sát nghỉ); 0 = tắt.
            // Giá trị đo bằng: ros2 run agv_navigation rot_min_check (Bước 7)
            np.w_min_turn = this->declare_parameter<double>("nav_w_min_turn", 0.0);
            np.wheel_max = this->declare_parameter<double>("nav_wheel_max", 0.0);       // rad/s mỗi bánh, 0 = không giới hạn thêm
            nav_adapter_.setParams(np);
            RCLCPP_INFO(this->get_logger(),
                "MODE 0x07 (Nav2): %s, v<=%.2f m/s, w<=%.2f rad/s, watchdog %.2f s, w_min_turn %.2f rad/s, external_pause %s",
                nav_cmd_topic.c_str(), np.v_max, np.w_max, np.timeout, np.w_min_turn,
                nav_use_external_pause_ ? "BẬT" : "TẮT");
        }

        // 1. Publishers
        pub_cmd_to_uart = this->create_publisher<std_msgs::msg::Float32MultiArray>("cmd_vel", 10);
        pub_telemetry = this->create_publisher<std_msgs::msg::Float32MultiArray>("telemetry_data", 10);

        // 2. Subscribers
        sub_mode = this->create_subscription<std_msgs::msg::Int8>(
            "robot_mode", 10, [this](const std_msgs::msg::Int8::SharedPtr msg) {
                // [BƯỚC 6] vào / rời mode 0x07 thì bỏ lệnh Nav2 cũ: xe đứng yên tới khi có lệnh mới
                const uint8_t new_mode = static_cast<uint8_t>(msg->data);
                if (new_mode == 0x07) {
                    this->last_nav_mode_time_ = this->now();
                    if (this->current_state_run != 0x07) { this->nav_adapter_.reset(); }
                } else if (this->current_state_run == 0x07) {
                    this->nav_adapter_.reset();
                }
                this->current_state_run = new_mode;
            });

        sub_manual_cmd = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            "cmd_vel_manual", 10, std::bind(&RobotMainController::manual_cb, this, std::placeholders::_1));

        sub_odom_filtered = this->create_subscription<nav_msgs::msg::Odometry>(
            "odom/filtered", 10, std::bind(&RobotMainController::odom_callback, this, std::placeholders::_1));

        sub_imu_status = this->create_subscription<std_msgs::msg::Int8>(
            "imu/status", 10, [this](const std_msgs::msg::Int8::SharedPtr msg) {
                this->imu_calib_status = msg->data;
            });

        last_safety_msg_time_ = this->now();
        sub_external_pause = this->create_subscription<std_msgs::msg::Bool>(
            "external_pause_request", 10, [this](const std_msgs::msg::Bool::SharedPtr msg) {
                this->external_pause_requested_ = msg->data;
                this->last_safety_msg_time_ = this->now(); // [MỚI] Ghi nhận thời điểm nhận tín hiệu
            });

        // [BƯỚC 6] MODE 0x07: lệnh Twist của Nav2, lệnh dừng cục bộ, nhịp LiDAR
        last_nav_mode_time_ = this->now();
        last_odom_time_ = this->now();
        last_scan_time_ = this->now();
        sub_nav_cmd = this->create_subscription<geometry_msgs::msg::Twist>(
            nav_cmd_topic, 10, [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
                this->nav_adapter_.onTwist(msg->linear.x, msg->angular.z, this->steady_clock_.now().seconds());
            });
        sub_nav_pause = this->create_subscription<std_msgs::msg::Bool>(
            nav_pause_topic, 10, [this](const std_msgs::msg::Bool::SharedPtr msg) {
                this->nav_pause_requested_ = msg->data;
            });
        sub_scan = this->create_subscription<sensor_msgs::msg::LaserScan>(
            nav_scan_topic, rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::LaserScan::SharedPtr) {
                this->last_scan_time_ = this->now();
                this->has_scan_ = true;
            });

        // 3. Timer (50Hz)
        timer_ = this->create_wall_timer(20ms, std::bind(&RobotMainController::control_loop, this));
        last_manual_time = this->now();
        
        RCLCPP_INFO(this->get_logger(),
            "--- Robot Main Controller Started (k_p_angular=%.2f, min_w_d=%.2f, w_max=%.2f, lookahead=%.2f) ---",
            k_p_angular, min_w_d_, w_max, lookahead_distance_);
    }

private:
    // --- CALLBACKS ---
    void manual_cb(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        if (msg->data.size() >= 7) {
            set_x = msg->data[0]; set_y = msg->data[1]; set_theta = msg->data[2];
            set_v = msg->data[3]; set_w = msg->data[4];
            set_wL = msg->data[5]; set_wR = msg->data[6];
            last_manual_time = this->now();
        }
    }

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        last_odom_time_ = this->now();  // [BƯỚC 6] mode 0x07 dừng nếu odom bị cũ
        has_odom_ = true;
        // 1. Lấy vị trí thực tế
        current_x = msg->pose.pose.position.x;
        current_y = msg->pose.pose.position.y;

        tf2::Quaternion q(
            msg->pose.pose.orientation.x, msg->pose.pose.orientation.y,
            msg->pose.pose.orientation.z, msg->pose.pose.orientation.w);
        tf2::Matrix3x3 m(q);
        double r, p, yaw;
        m.getRPY(r, p, yaw);
        current_yaw = yaw;

        // 2. Lấy vận tốc thực tế (từ EKF Odometry Twist)
        current_v = msg->twist.twist.linear.x;
        current_w = msg->twist.twist.angular.z;

        // Tính ngược ra tốc độ 2 bánh thực tế (L là nửa khoảng cách 2 bánh)
        current_wL = (current_v - current_w * L) / R;
        current_wR = (current_v + current_w * L) / R;
    }

    // ====================================================================
    // THUẬT TOÁN 1: PURE PURSUIT (Dùng cho Mode 0x04)
    // ====================================================================
    WheelSpeeds compute_pure_pursuit() {
        if (path_.empty()) return {0.0, 0.0};

        double min_dist = 1e9; int closest_idx = 0;
        for (size_t i = 0; i < path_.size(); ++i) {
            double dx = current_x - path_[i].x;
            double dy = current_y - path_[i].y;
            double d = std::sqrt(dx * dx + dy * dy);
            if (d < min_dist) { min_dist = d; closest_idx = i; }
        }

        int target_idx = closest_idx;
        for (size_t i = closest_idx; i < closest_idx + path_.size(); ++i) {
            int idx = i % path_.size(); 
            double dx = path_[idx].x - current_x;
            double dy = path_[idx].y - current_y;
            if (std::sqrt(dx * dx + dy * dy) >= lookahead_distance_) {
                target_idx = idx; break;
            }
        }

        // Cập nhật tọa độ Củ cà rốt (Target) ra biến toàn cục để vẽ đồ thị
        target_goal_x = path_[target_idx].x;
        target_goal_y = path_[target_idx].y;

        double angle_to_target = std::atan2(target_goal_y - current_y, target_goal_x - current_x);
        double alpha = normalize_angle(angle_to_target - current_yaw);
        
        target_goal_theta = angle_to_target; // Lưu lại để vẽ đồ thị

        double v_d = pure_pursuit_v_; 
        double w_d = (2.0 * v_d * std::sin(alpha)) / lookahead_distance_;
        w_d = std::clamp(w_d, -w_max, w_max);

        float speed_l = (v_d - w_d * L) / R;
        float speed_r = (v_d + w_d * L) / R;

        return {speed_l, speed_r};
    }

    // ====================================================================
    // THUẬT TOÁN 2: PID POINT-TO-POINT (Mode 0x05 và 0x06)
    // ====================================================================
    WheelSpeeds compute_point_to_point(double goal_x, double goal_y, double goal_theta) {
        // Lưu ra biến toàn cục để vẽ đồ thị
        target_goal_x = goal_x; 
        target_goal_y = goal_y;
        target_goal_theta = goal_theta;

        double ex = goal_x - current_x;
        double ey = goal_y - current_y;
        double distance = std::sqrt(ex * ex + ey * ey);

        double v_d = 0.0, w_d = 0.0;

        if (distance > dist_threshold) {
            double angle_to_goal = std::atan2(ey, ex);
            double e_theta = normalize_angle(angle_to_goal - current_yaw);

            w_d = k_p_angular * e_theta;
            w_d = std::clamp(w_d, -w_max, w_max);

            if (std::abs(e_theta) > 0.1) {
                v_d = 0.0;
            } else {
                double vx_cmd = k_p_linear * ex;
                double vy_cmd = k_p_linear * ey;
                double limit_v = (set_v > 0.0) ? std::min((double)set_v, v_max) : v_max;
                
                double alpha_proj = std::atan2(ey, ex);
                double vx_dmax = limit_v * std::cos(alpha_proj);
                double vy_dmax = limit_v * std::sin(alpha_proj);

                vx_cmd = std::clamp(vx_cmd, -std::abs(vx_dmax), std::abs(vx_dmax));
                vy_cmd = std::clamp(vy_cmd, -std::abs(vy_dmax), std::abs(vy_dmax));

                v_d = std::sqrt(vx_cmd * vx_cmd + vy_cmd * vy_cmd);
            }
        } 
        else {
            double e_theta_final = normalize_angle(goal_theta - current_yaw);
            
            // Tăng nhẹ khoảng chấp nhận sai số lên 0.08 rad (khoảng 4.5 độ) để dễ chốt đích hơn
            if (std::abs(e_theta_final) > 0.08) {
                v_d = 0.0; // Đứng yên
                w_d = k_p_angular * e_theta_final; 

                // FIX LỖI QUAY TRÒN MÃI: 
                // Khi góc lệch nhỏ, w_d sẽ rất nhỏ, động cơ không đủ sức quay (bị rít).
                // Ta bơm thêm 1 lực tối thiểu (min_w_d_, mặc định 0.2 rad/s) để ép xe phải nhích tới đích.
                if (w_d > 0.0 && w_d < min_w_d_) w_d = min_w_d_;
                if (w_d < 0.0 && w_d > -min_w_d_) w_d = -min_w_d_;

                w_d = std::clamp(w_d, -w_max, w_max);
            } else {
                // Đã đạt cả Vị trí và Góc
                return {0.0, 0.0};
            }
        }

        float speed_l = (v_d - w_d * L) / R;
        float speed_r = (v_d + w_d * L) / R;
        return {speed_l, speed_r};
    }

    // ====================================================================
    // [BƯỚC 6] THUẬT TOÁN 3: NAV2 (Mode 0x07)
    // Nhận Twist (v, w) của Nav2 trên /nav2/cmd_vel -> kẹp -> wL, wR theo đúng công thức của xe.
    // Chỉ cho bánh quay khi đủ điều kiện; thiếu một điều kiện thì trả {0, 0}.
    // ====================================================================
    WheelSpeeds compute_nav2(const rclcpp::Time & now) {
        const char * block = nullptr;
        const agv::WheelCmd cmd = nav_adapter_.compute(steady_clock_.now().seconds());
        if (!cmd.active) {
            block = nullptr;  // không có lệnh Nav2 mới (watchdog nav_cmd_timeout) -> đứng yên, không cần cảnh báo
        } else if (!has_odom_ || (now - last_odom_time_).seconds() > nav_odom_timeout_) {
            block = "mất /odom/filtered";
        } else if (!has_scan_ || (now - last_scan_time_).seconds() > nav_scan_timeout_) {
            block = "mất /scan (LiDAR)";
        } else if (nav_pause_requested_) {
            block = "nav_pause = true";
        } else if (nav_use_external_pause_ &&
                   (external_pause_requested_ || (now - last_safety_msg_time_).seconds() > 1.0)) {
            block = "external_pause_request (camera/MQTT) đang dừng hoặc mất tín hiệu";
        } else {
            return {static_cast<float>(cmd.wl), static_cast<float>(cmd.wr)};
        }
        if (block != nullptr) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "MODE 0x07 DỪNG: %s", block);
        }
        return {0.0f, 0.0f};
    }

    // --- LOGIC CHÍNH ---
    void control_loop() {
        float final_v_l = 0.0;
        float final_v_r = 0.0;
        float target_id = 1.0; 
        auto now = this->now();

        if (current_state_run == 0x07) {
            // [BƯỚC 6] mode 0x07 không dùng cmd_vel_manual: có watchdog riêng (nav_cmd_timeout) và
            // tự về 0x01 khi không còn ai giữ robot_mode = 7 (nav_mode_gate phát 10 Hz khi có goal)
            if ((now - last_nav_mode_time_).seconds() > nav_mode_timeout_) {
                current_state_run = 0x01;
                nav_adapter_.reset();
                RCLCPP_WARN(this->get_logger(), "MODE 0x07: không còn robot_mode = 7 -> về 0x01 (dừng)");
            }
        } else if ((now - last_manual_time).seconds() > 1.0) { current_state_run = 0x01; }

        // ========================================================================
        // TẦNG KIỂM SOÁT AN TOÀN CAO NHẤT (OVERRIDE TUYỆT ĐỐI)
        // ========================================================================
        bool safety_node_timeout = (now - last_safety_msg_time_).seconds() > 1.0;

        // ====================================================================
        // ƯU TIÊN 1: QUÁ TRÌNH KHỞI TẠO PHẦN CỨNG (Được miễn trừ khóa an toàn mạng)
        // ====================================================================
        if (imu_calib_status == 0) { 
            target_id = 1.0; final_v_l = 0.0f; final_v_r = 0.0f; 
        } 
        else if (imu_calib_status == 1) { 
            // Xe được phép xoay để Calibrate dù chưa có mạng/Node-RED
            target_id = 2.0; final_v_l = -3.17f; final_v_r = 3.17f; 
        } 
        else if (imu_calib_status == 3) {
            // Xoay xong, chờ 2 giây ổn định
            if (!is_calib_done_latch) { 
                is_calib_done_latch = true; calib_finish_time = this->now(); 
            }
            
            if ((this->now() - calib_finish_time).seconds() < 2.0) { 
                target_id = 1.0; final_v_l = 0.0f; final_v_r = 0.0f; 
            } 
            else {
                // ====================================================================
                // ƯU TIÊN 2: KHI ĐÃ SẴN SÀNG CHẠY THỰC TẾ -> KÍCH HOẠT KHIÊN AN TOÀN
                // ====================================================================
                bool trigger_safety_lock = use_external_safety_ && (external_pause_requested_ || safety_node_timeout);

                if (trigger_safety_lock) {
                    // Ép dừng xe hoàn toàn
                    final_v_l = 0.0f; final_v_r = 0.0f; target_id = 1.0; 
                    target_goal_x = current_x; target_goal_y = current_y; target_goal_theta = current_yaw;

                    if (safety_node_timeout) {
                        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, 
                            "⚠️ SYSTEM PAUSED: Mất kết nối an toàn! Chờ Node-RED khởi động...");
                    } else {
                        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, 
                            "⚠️ SYSTEM PAUSED: Ngoại lệ an toàn (Camera/MQTT)! Tắt truyền động.");
                    }
                } 
                else {
                    // ================================================================
                    // NẾU AN TOÀN (SAFE): THỰC THI LOGIC ĐIỀU KHIỂN BÌNH THƯỜNG
                    // ================================================================
                    target_id = 2.0;
                    switch (current_state_run) {
                        case 0x01: 
                            final_v_l = 0.0f; final_v_r = 0.0f; target_id = 1.0; 
                            target_goal_x = current_x; target_goal_y = current_y; target_goal_theta = current_yaw;
                            break;
                        case 0x02: case 0x03: 
                            final_v_l = set_wL; final_v_r = set_wR; 
                            target_goal_x = current_x; target_goal_y = current_y; target_goal_theta = current_yaw;
                            break;
                        case 0x04: 
                            { WheelSpeeds ws = compute_pure_pursuit(); final_v_l = ws.left; final_v_r = ws.right; break; }
                        case 0x05: 
                            { WheelSpeeds ws = compute_point_to_point(0.0, 0.0, 0.0); final_v_l = ws.left; final_v_r = ws.right; if (final_v_l == 0.0 && final_v_r == 0.0) target_id = 1.0; break; }
                        case 0x06: 
                            { WheelSpeeds ws = compute_point_to_point(set_x, set_y, set_theta); final_v_l = ws.left; final_v_r = ws.right; if (final_v_l == 0.0 && final_v_r == 0.0) target_id = 1.0; break; }
                        case 0x07: // [BƯỚC 6] NAV2
                            { WheelSpeeds ws = compute_nav2(now); final_v_l = ws.left; final_v_r = ws.right;
                              if (final_v_l == 0.0 && final_v_r == 0.0) target_id = 1.0;
                              target_goal_x = current_x; target_goal_y = current_y; target_goal_theta = current_yaw;
                              break; }
                        default: 
                            final_v_l = 0.0f; final_v_r = 0.0f; target_id = 1.0; break;
                    }
                }
            }
        }
        
        // 1. Gửi lệnh xuống Motor
        auto cmd_msg = std_msgs::msg::Float32MultiArray();
        cmd_msg.data = {target_id, final_v_l, final_v_r};
        pub_cmd_to_uart->publish(cmd_msg);

        // 2. TÍNH TOÁN NGƯỢC (Kinematics) TỪ final_v_l, final_v_r RA v_d, w_d mong muốn
        double final_v_d = (final_v_r + final_v_l) * R / 2.0;
        double final_w_d = (final_v_r - final_v_l) * R / (2.0 * L);

        // 3. ĐÓNG GÓI VÀ BẮN LÊN GIAO DIỆN APP C#
        // Yêu cầu của bạn: [x_d, x, y_d, y, theta_d, theta, v_d, v, w_d, w, wL_d, wL, wR_d, wR]
        auto graph_msg = std_msgs::msg::Float32MultiArray();
        graph_msg.data.resize(14);
        
        graph_msg.data[0] = target_goal_x;      // x_d
        graph_msg.data[1] = current_x;          // x
        graph_msg.data[2] = target_goal_y;      // y_d
        graph_msg.data[3] = current_y;          // y
        graph_msg.data[4] = target_goal_theta;  // theta_d
        graph_msg.data[5] = current_yaw;        // theta
        graph_msg.data[6] = final_v_d;          // v_d
        graph_msg.data[7] = current_v;          // v
        graph_msg.data[8] = final_w_d;          // w_d
        graph_msg.data[9] = current_w;          // w
        graph_msg.data[10] = final_v_l;         // wL_d
        graph_msg.data[11] = current_wL;        // wL
        graph_msg.data[12] = final_v_r;         // wR_d
        graph_msg.data[13] = current_wR;        // wR

        pub_telemetry->publish(graph_msg);
    }

    double normalize_angle(double angle) {
        while (angle > M_PI) angle -= 2.0 * M_PI;
        while (angle < -M_PI) angle += 2.0 * M_PI;
        return angle;
    }

    // Biến thành viên
    double R, L;
    double current_x = 0.0, current_y = 0.0, current_yaw = 0.0;
    double current_v = 0.0, current_w = 0.0, current_wL = 0.0, current_wR = 0.0;
    double target_goal_x = 0.0, target_goal_y = 0.0, target_goal_theta = 0.0;

    double k_p_linear, k_p_angular, dist_threshold, angle_threshold;
    double v_max, w_max, min_w_d_, pure_pursuit_v_;
    int imu_calib_status = 0; 
    bool is_calib_done_latch = false;

    bool external_pause_requested_ = false;

    uint8_t current_state_run = 0x01;
    float set_x = 0.0, set_y = 0.0, set_theta = 0.0;
    float set_v = 0.0, set_w = 0.0;
    float set_wL = 0.0, set_wR = 0.0;

    double lookahead_distance_ = 0.30;
    std::vector<Waypoint> path_;

    rclcpp::Time calib_finish_time;
    rclcpp::Time last_manual_time;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pub_cmd_to_uart;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pub_telemetry; // Publisher Đồ Thị
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr sub_manual_cmd;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_filtered;
    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr sub_mode;
    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr sub_imu_status;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_external_pause;
    rclcpp::Time last_safety_msg_time_;
    rclcpp::TimerBase::SharedPtr timer_;

    bool use_external_safety_ = true;

    // [BƯỚC 6] MODE 0x07 (NAV2)
    agv::Nav2CmdAdapter nav_adapter_;
    rclcpp::Clock steady_clock_{RCL_STEADY_TIME};   // watchdog lệnh Nav2 không bị ảnh hưởng khi chỉnh giờ
    double nav_odom_timeout_ = 0.3, nav_scan_timeout_ = 0.5, nav_mode_timeout_ = 1.0;
    bool nav_use_external_pause_ = true;
    bool nav_pause_requested_ = false;
    bool has_odom_ = false, has_scan_ = false;
    rclcpp::Time last_nav_mode_time_, last_odom_time_, last_scan_time_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_nav_cmd;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_nav_pause;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RobotMainController>());
    rclcpp::shutdown();
    return 0;
}