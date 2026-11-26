/**
 * @file person_orbit_360_node.cpp
 * @brief Điều khiển Robot Mecanum 4 bánh chạy xoay tròn 360 độ xung quanh người
 *        kết hợp dữ liệu nhận diện người từ mô đun YOLOv8 / Ankle Tracker của Trí.
 * 
 * Thuật toán động học Mecanum Holonomic Orbit:
 * 1. Bám tâm hình ảnh (Yaw Control w_z): Giữ camera luôn hướng thẳng vào người.
 * 2. Duy trì khoảng cách quỹ đạo (Radial Control v_x): Giữ cự ly R_target (mặc định 1.5m).
 * 3. Chạy tịnh tiến ngang tiếp tuyến (Tangential Strafe v_y): Tạo quỹ đạo tròn liên tục.
 * 4. Tích phân góc quay 360 độ: Sử dụng Odometry EKF để xác định đủ 1 vòng 360 độ (2*pi rad)
 *    và tự động hãm phanh an toàn.
 */

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <cmath>
#include <algorithm>
#include <chrono>

using namespace std::chrono_literals;

class PersonOrbit360Node : public rclcpp::Node {
public:
    PersonOrbit360Node() : Node("person_orbit_360_node") {
        // --- 1. KHAI BÁO CÁC THAM SỐ THUẬT TOÁN (ROS 2 Parameters) ---
        this->declare_parameter<double>("target_distance", 1.5);       // Cự ly cách người (mét)
        this->declare_parameter<double>("orbit_speed", 0.20);          // Vận tốc tiếp tuyến v_y (m/s)
        this->declare_parameter<double>("kp_yaw", 1.8);               // Hệ số P quay hướng camera
        this->declare_parameter<double>("kp_dist", 1.2);              // Hệ số P cự ly tịnh tiến v_x
        this->declare_parameter<double>("kd_dist", 0.15);             // Hệ số D cự ly
        this->declare_parameter<double>("max_v_linear", 0.35);        // Vận tốc tịnh tiến tối đa (m/s)
        this->declare_parameter<double>("max_w_yaw", 1.2);            // Tốc độ góc tối đa (rad/s)
        this->declare_parameter<int>("orbit_direction", 1);           // 1: Cùng chiều kim đồng hồ (CW), -1: Ngược chiều (CCW)
        this->declare_parameter<double>("frame_width", 640.0);        // Độ phân giải chiều ngang camera
        this->declare_parameter<double>("frame_height", 480.0);       // Độ phân giải chiều dọc camera
        this->declare_parameter<double>("focal_length_px", 520.0);    // Tiêu cự camera f (pixels)
        this->declare_parameter<double>("person_real_height", 1.65);   // Chiều cao trung bình người (m)

        load_parameters();

        // --- 2. THIẾT LẬP CƠ HỌC MECANUM 4 BÁNH (Giống robot_controller.cpp) ---
        wheel_radius_ = 0.04; // 40mm
        lx_ = 0.126;
        ly_ = 0.152;
        L_ = lx_ + ly_; // 0.278m

        // --- 3. ĐĂNG KÝ CÁC PUBLISHER ---
        // Gửi tới robot_controller qua kênh manual cmd_vel_manual (10 phần tử)
        pub_manual_cmd_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("cmd_vel_manual", 10);
        // Gửi Twist tiêu chuẩn ROS 2
        pub_cmd_vel_twist_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel_orbit", 10);
        // Gửi lệnh chuyển chế độ Robot
        pub_robot_mode_ = this->create_publisher<std_msgs::msg::Int8>("robot_mode", 10);
        // Báo cáo trạng thái tiến độ hoàn thành vòng 360 độ
        pub_status_ = this->create_publisher<std_msgs::msg::String>("orbit/status", 10);

        // --- 4. ĐĂNG KÝ CÁC SUBSCRIBER ---
        // Nhận dữ liệu nhận diện người từ mô đun của Trí (Ankle Tracker / YOLOv8)
        // Format mảng: [found (0/1), center_x, center_y, box_w, box_h, depth_dist]
        sub_person_detection_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            "vision/person_detected", 10,
            std::bind(&PersonOrbit360Node::person_detection_cb, this, std::placeholders::_1));

        // Nhận Odometry từ EKF Fusion để đo góc tích phân 360 độ
        sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "odom/filtered", 10,
            std::bind(&PersonOrbit360Node::odom_cb, this, std::placeholders::_1));

        // --- 5. ĐĂNG KÝ SERVICE ĐIỀU KHIỂN ---
        srv_start_orbit_ = this->create_service<std_srvs::srv::Trigger>(
            "orbit/start",
            std::bind(&PersonOrbit360Node::srv_start_orbit_cb, this, std::placeholders::_1, std::placeholders::_2));

        srv_stop_orbit_ = this->create_service<std_srvs::srv::Trigger>(
            "orbit/stop",
            std::bind(&PersonOrbit360Node::srv_stop_orbit_cb, this, std::placeholders::_1, std::placeholders::_2));

        srv_toggle_dir_ = this->create_service<std_srvs::srv::Trigger>(
            "orbit/toggle_direction",
            std::bind(&PersonOrbit360Node::srv_toggle_dir_cb, this, std::placeholders::_1, std::placeholders::_2));

        // --- 6. VÒNG LẶP ĐIỀU KHIỂN CHÍNH 50Hz (20ms) ---
        timer_ = this->create_wall_timer(20ms, std::bind(&PersonOrbit360Node::control_loop, this));

        RCLCPP_INFO(this->get_logger(), "=======================================================");
        RCLCPP_INFO(this->get_logger(), " Node Person 360 Orbit Controller (Mecanum) Đã Khởi Động!");
        RCLCPP_INFO(this->get_logger(), " Cự ly mục tiêu: %.2fm | Vận tốc quay: %.2fm/s", target_distance_, orbit_speed_);
        RCLCPP_INFO(this->get_logger(), " Sẵn sàng nhận Trigger 'orbit/start' hoặc chạy tự động.");
        RCLCPP_INFO(this->get_logger(), "=======================================================");
    }

private:
    // Cấu hình tham số
    double target_distance_;
    double orbit_speed_;
    double kp_yaw_, kp_dist_, kd_dist_;
    double max_v_linear_, max_w_yaw_;
    int orbit_direction_; // +1: CW, -1: CCW
    double frame_width_, frame_height_;
    double focal_length_px_, person_real_height_;

    // Cơ học xe Mecanum
    double wheel_radius_;
    double lx_, ly_, L_;

    // Trạng thái vận hành
    enum class OrbitState { IDLE, ACQUIRING_TARGET, ORBITING, COMPLETED, SAFETY_STOP };
    OrbitState state_ = OrbitState::IDLE;

    // Dữ liệu nhận diện người từ mô đun của Trí
    bool person_found_ = false;
    double person_center_x_ = 320.0;
    double person_center_y_ = 240.0;
    double person_box_h_ = 0.0;
    double person_box_w_ = 0.0;
    double estimated_distance_ = 0.0;
    rclcpp::Time last_detection_time_{0, 0, RCL_ROS_TIME};

    // Dữ liệu Odometry
    double odom_x_ = 0.0, odom_y_ = 0.0, current_yaw_ = 0.0;
    double prev_yaw_ = 0.0;
    bool has_initial_yaw_ = false;
    double accumulated_yaw_rad_ = 0.0; // Tích phân tổng góc quay (rad)

    // Bộ điều khiển vi phân
    double prev_dist_error_ = 0.0;

    // Publishers / Subscribers / Services
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pub_manual_cmd_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel_twist_;
    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr pub_robot_mode_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;

    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr sub_person_detection_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;

    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_start_orbit_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_stop_orbit_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_toggle_dir_;

    rclcpp::TimerBase::SharedPtr timer_;

    void load_parameters() {
        this->get_parameter("target_distance", target_distance_);
        this->get_parameter("orbit_speed", orbit_speed_);
        this->get_parameter("kp_yaw", kp_yaw_);
        this->get_parameter("kp_dist", kp_dist_);
        this->get_parameter("kd_dist", kd_dist_);
        this->get_parameter("max_v_linear", max_v_linear_);
        this->get_parameter("max_w_yaw", max_w_yaw_);
        this->get_parameter("orbit_direction", orbit_direction_);
        this->get_parameter("frame_width", frame_width_);
        this->get_parameter("frame_height", frame_height_);
        this->get_parameter("focal_length_px", focal_length_px_);
        this->get_parameter("person_real_height", person_real_height_);
    }

    // --- CALLBACK NHẬN DIỆN NGƯỜI (TỪ MODULE CỦA TRÍ) ---
    void person_detection_cb(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        if (msg->data.size() < 5) return;

        person_found_ = (msg->data[0] > 0.5f);
        if (person_found_) {
            person_center_x_ = msg->data[1];
            person_center_y_ = msg->data[2];
            person_box_w_    = msg->data[3];
            person_box_h_    = msg->data[4];

            // Nếu mô đun của Trí có gửi kèm trường disparity/depth thì lấy, ngược lại tính theo chiều cao box
            if (msg->data.size() >= 6 && msg->data[5] > 0.05f) {
                estimated_distance_ = msg->data[5];
            } else if (person_box_h_ > 20.0) {
                // Công thức thị giác đơn sắc Pinhole: Z = (f * H_real) / h_pixels
                estimated_distance_ = (focal_length_px_ * person_real_height_) / person_box_h_;
            }

            last_detection_time_ = this->now();
        }
    }

    // --- CALLBACK ODOMETRY EKF ĐO GÓC 360 ĐỘ ---
    void odom_cb(const nav_msgs::msg::Odometry::SharedPtr msg) {
        odom_x_ = msg->pose.pose.position.x;
        odom_y_ = msg->pose.pose.position.y;

        tf2::Quaternion q(
            msg->pose.pose.orientation.x,
            msg->pose.pose.orientation.y,
            msg->pose.pose.orientation.z,
            msg->pose.pose.orientation.w
        );
        tf2::Matrix3x3 m(q);
        double roll, pitch, yaw;
        m.getRPY(roll, pitch, yaw);
        current_yaw_ = yaw;

        if (!has_initial_yaw_) {
            prev_yaw_ = current_yaw_;
            has_initial_yaw_ = true;
            accumulated_yaw_rad_ = 0.0;
        } else if (state_ == OrbitState::ORBITING) {
            // Tích phân delta yaw liên tục
            double delta_yaw = normalize_angle(current_yaw_ - prev_yaw_);
            accumulated_yaw_rad_ += std::abs(delta_yaw);
            prev_yaw_ = current_yaw_;
        } else {
            prev_yaw_ = current_yaw_;
        }
    }

    // --- CHUẨN HOÁ GÓC VỀ [-PI, PI] ---
    double normalize_angle(double angle) {
        while (angle > M_PI) angle -= 2.0 * M_PI;
        while (angle < -M_PI) angle += 2.0 * M_PI;
        return angle;
    }

    // --- ĐỘNG HỌC NGHỊCH MECANUM 4 BÁNH ---
    void compute_mecanum_speeds(double vx, double vy, double w, float& w1, float& w2, float& w3, float& w4) {
        w1 = (vx + vy - w * L_) / wheel_radius_; // M1: Trái sau
        w2 = (vx - vy - w * L_) / wheel_radius_; // M2: Trái trước
        w3 = (vx - vy + w * L_) / wheel_radius_; // M3: Phải sau
        w4 = (vx + vy + w * L_) / wheel_radius_; // M4: Phải trước
    }

    // --- VÒNG LẶP ĐIỀU KHIỂN CHÍNH (50Hz) ---
    void control_loop() {
        double vx_cmd = 0.0;
        double vy_cmd = 0.0;
        double w_cmd  = 0.0;

        auto now = this->now();
        bool is_detection_fresh = ((now - last_detection_time_).seconds() < 0.6);

        // Kiểm tra an toàn: nếu mất dấu người quá lâu khi đang quay
        if (state_ == OrbitState::ORBITING && !is_detection_fresh) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                                 "CẢNH BÁO: Mất dấu người trong khi đang xoay! Tạm dừng bánh xe để tìm lại.");
            // Giảm tốc và dừng
            publish_stop_command();
            return;
        }

        switch (state_) {
            case OrbitState::IDLE: {
                // Robot đứng yên chờ lệnh
                break;
            }

            case OrbitState::ACQUIRING_TARGET: {
                // Đang căn chỉnh hướng và cự ly chuẩn trước khi bắt đầu xoay tròn
                if (is_detection_fresh && person_found_) {
                    double norm_error_x = (person_center_x_ - (frame_width_ / 2.0)) / (frame_width_ / 2.0);
                    double dist_error   = estimated_distance_ - target_distance_;

                    w_cmd  = -kp_yaw_ * norm_error_x;
                    vx_cmd = kp_dist_ * dist_error;

                    // Giới hạn
                    w_cmd  = std::clamp(w_cmd, -max_w_yaw_, max_w_yaw_);
                    vx_cmd = std::clamp(vx_cmd, -max_v_linear_, max_v_linear_);

                    // Khi đã căn tương đối chuẩn (góc lệch < 8 độ, cự ly sai < 15cm) -> chuyển sang ORBITING
                    if (std::abs(norm_error_x) < 0.12 && std::abs(dist_error) < 0.15) {
                        RCLCPP_INFO(this->get_logger(), "Đã khóa mục tiêu chuẩn xác! BẮT ĐẦU CHẠY XOAY TRÒN 360 ĐỘ...");
                        state_ = OrbitState::ORBITING;
                        accumulated_yaw_rad_ = 0.0;
                        prev_yaw_ = current_yaw_;
                    }
                }
                break;
            }

            case OrbitState::ORBITING: {
                // --- THUẬT TOÁN 360 ORBIT MECANUM ---
                if (is_detection_fresh && person_found_) {
                    // 1. Điều khiển Góc Yaw (w): Giữ người ở chính giữa màn hình camera
                    double norm_error_x = (person_center_x_ - (frame_width_ / 2.0)) / (frame_width_ / 2.0);
                    w_cmd = -kp_yaw_ * norm_error_x;

                    // 2. Điều khiển Cự ly Tịnh tiến Tiến/Lùi (vx): Giữ bán kính R
                    double dist_error = estimated_distance_ - target_distance_;
                    double dist_derivative = (dist_error - prev_dist_error_) / 0.02;
                    prev_dist_error_ = dist_error;

                    vx_cmd = (kp_dist_ * dist_error) + (kd_dist_ * dist_derivative);

                    // 3. Điều khiển Tịnh tiến Ngang Tiếp Tuyến (vy): Trượt ngang để quay tròn
                    // Hướng quay: orbit_direction_ (+1: CW, -1: CCW)
                    vy_cmd = orbit_direction_ * orbit_speed_;

                    // 4. Giới hạn gia tốc và vận tốc an toàn
                    vx_cmd = std::clamp(vx_cmd, -max_v_linear_, max_v_linear_);
                    vy_cmd = std::clamp(vy_cmd, -max_v_linear_, max_v_linear_);
                    w_cmd  = std::clamp(w_cmd,  -max_w_yaw_,    max_w_yaw_);

                    // 5. Kiểm tra hoàn thành 360 độ (2*pi rad = 6.283 rad)
                    double target_rot = 2.0 * M_PI;
                    double progress_pct = (accumulated_yaw_rad_ / target_rot) * 100.0;

                    // Bắn status lên ROS 2 topic
                    if (pub_status_->get_subscription_count() > 0) {
                        auto stat_msg = std_msgs::msg::String();
                        char buf[128];
                        snprintf(buf, sizeof(buf), "ORBITING: %.1f%% (%.2f/%.2f rad) | Dist: %.2fm", 
                                 std::min(progress_pct, 100.0), accumulated_yaw_rad_, target_rot, estimated_distance_);
                        stat_msg.data = buf;
                        pub_status_->publish(stat_msg);
                    }

                    if (accumulated_yaw_rad_ >= target_rot) {
                        RCLCPP_INFO(this->get_logger(), "🎉 ĐÃ HOÀN TẤT VÒNG XOAY 360 ĐỘ XUNG QUANH NGƯỜI (%.2f rad)! TỰ ĐỘNG DỪNG XE.", 
                                    accumulated_yaw_rad_);
                        state_ = OrbitState::COMPLETED;
                        vx_cmd = 0.0; vy_cmd = 0.0; w_cmd = 0.0;
                    }
                }
                break;
            }

            case OrbitState::COMPLETED: {
                vx_cmd = 0.0; vy_cmd = 0.0; w_cmd = 0.0;
                break;
            }

            case OrbitState::SAFETY_STOP: {
                vx_cmd = 0.0; vy_cmd = 0.0; w_cmd = 0.0;
                break;
            }
        }

        // Đóng gói và gửi lệnh điều khiển
        send_velocity_commands(vx_cmd, vy_cmd, w_cmd);
    }

    void send_velocity_commands(double vx, double vy, double w) {
        // 1. Tính toán vận tốc 4 bánh Mecanum
        float w1 = 0, w2 = 0, w3 = 0, w4 = 0;
        compute_mecanum_speeds(vx, vy, w, w1, w2, w3, w4);

        // 2. Publish Twist tiêu chuẩn
        auto twist_msg = geometry_msgs::msg::Twist();
        twist_msg.linear.x = vx;
        twist_msg.linear.y = vy;
        twist_msg.angular.z = w;
        pub_cmd_vel_twist_->publish(twist_msg);

        // 3. Publish cmd_vel_manual (Format 10 phần tử của robot_controller.cpp)
        // [set_x, set_y, set_theta, set_vx, set_vy, set_w, set_w1, set_w2, set_w3, set_w4]
        auto manual_msg = std_msgs::msg::Float32MultiArray();
        manual_msg.data.resize(10);
        manual_msg.data[0] = odom_x_;
        manual_msg.data[1] = odom_y_;
        manual_msg.data[2] = current_yaw_;
        manual_msg.data[3] = vx;
        manual_msg.data[4] = vy;
        manual_msg.data[5] = w;
        manual_msg.data[6] = w1;
        manual_msg.data[7] = w2;
        manual_msg.data[8] = w3;
        manual_msg.data[9] = w4;
        pub_manual_cmd_->publish(manual_msg);

        // 4. Nếu đang ORBITING hoặc ACQUIRING, đảm bảo robot_mode được set sang MANUAL (0x02 hoặc 0x03)
        if (state_ == OrbitState::ORBITING || state_ == OrbitState::ACQUIRING_TARGET) {
            auto mode_msg = std_msgs::msg::Int8();
            mode_msg.data = 0x02; // Manual speed mode trong robot_controller
            pub_robot_mode_->publish(mode_msg);
        }
    }

    void publish_stop_command() {
        send_velocity_commands(0.0, 0.0, 0.0);
    }

    // --- SERVICE CALLBACKS ---
    void srv_start_orbit_cb(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                            std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        load_parameters();
        state_ = OrbitState::ACQUIRING_TARGET;
        accumulated_yaw_rad_ = 0.0;
        prev_yaw_ = current_yaw_;
        has_initial_yaw_ = false;

        RCLCPP_INFO(this->get_logger(), "Đã nhận lệnh START ORBIT 360. Đang tìm và căn chỉnh mục tiêu...");
        response->success = true;
        response->message = "Bắt đầu chế độ xoay 360 độ xung quanh người";
    }

    void srv_stop_orbit_cb(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                           std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        state_ = OrbitState::IDLE;
        publish_stop_command();

        RCLCPP_INFO(this->get_logger(), "Đã nhận lệnh STOP ORBIT 360. Đã hãm phanh robot.");
        response->success = true;
        response->message = "Đã dừng xoay 360";
    }

    void srv_toggle_dir_cb(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                           std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        orbit_direction_ = -orbit_direction_;
        RCLCPP_INFO(this->get_logger(), "Đổi chiều xoay sang: %s", (orbit_direction_ > 0 ? "Cùng chiều kim đồng hồ (CW)" : "Ngược chiều kim đồng hồ (CCW)"));
        response->success = true;
        response->message = (orbit_direction_ > 0) ? "Đổi sang CW" : "Đổi sang CCW";
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PersonOrbit360Node>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
