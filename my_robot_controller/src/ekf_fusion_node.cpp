#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <Eigen/Dense>

using namespace std::chrono_literals;

class EKFFusionNode : public rclcpp::Node {
public:
    EKFFusionNode() : Node("ekf_fusion_node") {
        // --- Thông số Robot (Nạp từ YAML, mặc định khớp thông số cơ khí) ---
        R = this->declare_parameter<double>("wheel_radius", 0.035);     // Bán kính bánh xe (m)
        L = this->declare_parameter<double>("half_wheelbase", 0.2625);  // Nửa khoảng cách 2 bánh (m)

        // --- Khởi tạo Ma trận EKF & Nhiễu quá trình tách riêng (Nạp từ YAML) ---
        double p_init_cov = this->declare_parameter<double>("p_init_cov", 0.1);
        q_yaw_ = this->declare_parameter<double>("q_yaw", 0.1);               // Giữ nguyên 0.1 cho Yaw
        sigma_dist_ = this->declare_parameter<double>("sigma_dist", 0.25);    // Hệ số nhiễu theo quãng đường mỗi nhịp
        q_xy_floor_ = this->declare_parameter<double>("q_xy_floor", 1.0e-8);  // Sàn nhiễu vị trí rất nhỏ khi đứng yên
        covariance_max_ = this->declare_parameter<double>("covariance_max", 100.0); // Ngưỡng kẹp đường chéo đầu ra
        R_imu = this->declare_parameter<double>("r_imu_noise", 0.015);        // IMU noise thấp → tin IMU yaw cập nhật nhanh

        // Fail-fast nếu có tham số nhiễu / giới hạn bị âm
        if (q_yaw_ < 0.0) {
            RCLCPP_FATAL(this->get_logger(), "Tham số q_yaw (%.6f) không được âm!", q_yaw_);
            throw std::invalid_argument("q_yaw < 0");
        }
        if (sigma_dist_ < 0.0) {
            RCLCPP_FATAL(this->get_logger(), "Tham số sigma_dist (%.6f) không được âm!", sigma_dist_);
            throw std::invalid_argument("sigma_dist < 0");
        }
        if (q_xy_floor_ < 0.0) {
            RCLCPP_FATAL(this->get_logger(), "Tham số q_xy_floor (%.6e) không được âm!", q_xy_floor_);
            throw std::invalid_argument("q_xy_floor < 0");
        }
        if (covariance_max_ < 0.0) {
            RCLCPP_FATAL(this->get_logger(), "Tham số covariance_max (%.6f) không được âm!", covariance_max_);
            throw std::invalid_argument("covariance_max < 0");
        }

        // --- Tham số TF, Tần số xuất và Hiệp phương sai (Nạp từ YAML) ---
        odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
        base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");
        publish_tf_ = this->declare_parameter<bool>("publish_tf", true);
        publish_rate_hz_ = this->declare_parameter<double>("publish_rate_hz", 50.0);
        if (publish_rate_hz_ <= 0.0) {
            RCLCPP_WARN(this->get_logger(), "publish_rate_hz <= 0, dùng mặc định 50.0 Hz.");
            publish_rate_hz_ = 50.0;
        }

        pose_cov_unused_ = this->declare_parameter<double>("pose_cov_unused", 1e-6);
        twist_cov_vx_ = this->declare_parameter<double>("twist_cov_vx", 0.01);
        twist_cov_vy_ = this->declare_parameter<double>("twist_cov_vy", 1e-6);
        twist_cov_wz_ = this->declare_parameter<double>("twist_cov_wz", 0.02);
        twist_cov_unused_ = this->declare_parameter<double>("twist_cov_unused", 1e-6);

        X = Eigen::Vector3d::Zero(); // [x, y, theta]
        P = Eigen::Matrix3d::Identity() * p_init_cov; // Hiệp phương sai ban đầu

        // --- Subscribers ---
        // Nhận vận tốc từ uart_node
        sub_speeds = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            "motor_speeds", 10, std::bind(&EKFFusionNode::speed_callback, this, std::placeholders::_1));
        
        // Nhận IMU data (9 trục đã qua Madgwick)
        sub_imu = this->create_subscription<sensor_msgs::msg::Imu>(
            "/imu/data", 10, std::bind(&EKFFusionNode::imu_callback, this, std::placeholders::_1));

        // --- Publisher & TF Broadcaster ---
        pub_odom = this->create_publisher<nav_msgs::msg::Odometry>("odom/filtered", 10);
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        // --- Timer publish Odometry & TF theo tần số đều ---
        auto period_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / publish_rate_hz_));
        publish_timer_ = this->create_wall_timer(
            period_ns, std::bind(&EKFFusionNode::publish_odometry, this));

        last_time = this->now();
        RCLCPP_INFO(this->get_logger(),
            "Custom EKF Node sẵn sàng (R=%.4f, L=%.4f, q_yaw=%.3f, sigma_dist=%.3f, q_xy_floor=%.1e, cov_max=%.1f, R_imu=%.4f).",
            R, L, q_yaw_, sigma_dist_, q_xy_floor_, covariance_max_, R_imu);
    }

private:
    // --- Bước PREDICT (Dự đoán dựa trên Encoder) ---
    void speed_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {

        //return; // Tạm thời bỏ qua phần này để chỉ tập trung vào hiệu chỉnh IMU trước. Sau này sẽ mở lại để hoàn thiện EKF.
        // Chỉ bắt đầu Predict khi đã có mốc Yaw từ IMU
        if (!imu_initialized || msg->data.size() < 2) return;

        double dt = (this->now() - last_time).seconds();
        last_time = this->now();
        if (dt <= 0) return;

        float w_l = msg->data[0];
        float w_r = msg->data[1]; 

        // Tính vận tốc v và omega từ encoder (Kế thừa logic rasp_sub.cpp)
        double v = (R / 2.0) * (w_r + w_l); 
        double omega_enc = (R / (2.0 * L)) * (w_r - w_l);
        current_v_ = v;
        current_w_ = omega_enc;

        // Cập nhật trạng thái dự đoán
        double theta = X(2);
        X(0) += v * cos(theta) * dt;
        X(1) += v * sin(theta) * dt;
        X(2) += omega_enc * dt;
        X(2) = normalize_angle(X(2));

        // Ma trận Jacobian F (Đạo hàm của hàm chuyển trạng thái)
        Eigen::Matrix3d F = Eigen::Matrix3d::Identity();
        F(0, 2) = -v * sin(theta) * dt;
        F(1, 2) = v * cos(theta) * dt;

        // Tách nhiễu quá trình Q: vị trí tỷ lệ quãng đường trong nhịp + sàn nhỏ; Yaw giữ nguyên q_yaw_
        double ds = std::abs(v) * dt;
        double q_xy = std::pow(sigma_dist_ * ds, 2) + q_xy_floor_;
        Eigen::Matrix3d Q_step = Eigen::Matrix3d::Zero();
        Q_step(0, 0) = q_xy;
        Q_step(1, 1) = q_xy;
        Q_step(2, 2) = q_yaw_;

        // Dự đoán hiệp phương sai sai số: P = F*P*F' + Q_step
        P = F * P * F.transpose() + Q_step;
    }

    // --- Bước UPDATE (Hiệu chỉnh dựa trên IMU) ---
    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg) {
        // Chuyển Quaternion sang Euler để lấy Yaw
        tf2::Quaternion q(
            msg->orientation.x, msg->orientation.y,
            msg->orientation.z, msg->orientation.w);
        tf2::Matrix3x3 m(q);
        double roll, pitch, yaw_raw;
        m.getRPY(roll, pitch, yaw_raw);

        // Đánh dấu đã nhận IMU (để cho phép speed_callback chạy sau này)
        if (!imu_initialized) {
            imu_initialized = true;
            X(2) = yaw_raw; // Lấy luôn giá trị đầu (vì nó đã là 0 từ imu_node)
            RCLCPP_INFO(this->get_logger(), "EKF đã đồng bộ góc Yaw với IMU!");
        }

        // Bơm nhiễu ảo vào ma trận P để chống sụp đổ Kalman Gain khi test trên bàn (không có Encoder)
        //P(2,2) += 0.05; 

        // --- Thuật toán Kalman Update ---
        double z = yaw_raw; // Dùng trực tiếp yaw_raw
        double h = X(2); 
        double y = normalize_angle(z - h);

        // Kalman Gain
        Eigen::Vector3d H(0, 0, 1);
        double S = H.dot(P * H) + R_imu;
        Eigen::Vector3d K = (P * H) / S;

        // Cập nhật trạng thái
        X = X + K * y;
        X(2) = normalize_angle(X(2));

        // Cập nhật hiệp phương sai
        P = (Eigen::Matrix3d::Identity() - K * H.transpose()) * P;

        // //In ra để debug
        // double yaw_degrees = X(2) * 180.0 / M_PI;
        // RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 250, "EKF Yaw hiện tại: %.3f độ", yaw_degrees);
    }

    double normalize_angle(double angle) {
        while (angle > M_PI) angle -= 2.0 * M_PI;
        while (angle < -M_PI) angle += 2.0 * M_PI;
        return angle;
    }

    void publish_odometry() {
        // Dùng chung 1 timestamp cho cả odom/filtered và TF odom -> base_link
        rclcpp::Time stamp = this->now();

        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, X(2));
        geometry_msgs::msg::Quaternion q_msg = tf2::toMsg(q);

        // 1. Đóng gói Odometry
        nav_msgs::msg::Odometry odom;
        odom.header.stamp = stamp;
        odom.header.frame_id = odom_frame_;
        odom.child_frame_id = base_frame_;

        odom.pose.pose.position.x = X(0);
        odom.pose.pose.position.y = X(1);
        odom.pose.pose.position.z = 0.0;
        odom.pose.pose.orientation = q_msg;

        // Điền hiệp phương sai Pose 6x6 từ P nội bộ, kẹp các phần tử đường chéo bằng covariance_max_
        odom.pose.covariance.fill(0.0);
        odom.pose.covariance[0]  = std::clamp(P(0, 0), 0.0, covariance_max_); // var(x)
        odom.pose.covariance[1]  = P(0, 1); // cov(x, y)
        odom.pose.covariance[5]  = P(0, 2); // cov(x, yaw)
        odom.pose.covariance[6]  = P(1, 0); // cov(y, x)
        odom.pose.covariance[7]  = std::clamp(P(1, 1), 0.0, covariance_max_); // var(y)
        odom.pose.covariance[11] = P(1, 2); // cov(y, yaw)
        odom.pose.covariance[14] = std::clamp(pose_cov_unused_, 0.0, covariance_max_); // var(z)
        odom.pose.covariance[21] = std::clamp(pose_cov_unused_, 0.0, covariance_max_); // var(roll)
        odom.pose.covariance[28] = std::clamp(pose_cov_unused_, 0.0, covariance_max_); // var(pitch)
        odom.pose.covariance[30] = P(2, 0); // cov(yaw, x)
        odom.pose.covariance[31] = P(2, 1); // cov(yaw, y)
        odom.pose.covariance[35] = std::clamp(P(2, 2), 0.0, covariance_max_); // var(yaw)

        odom.twist.twist.linear.x = current_v_;
        odom.twist.twist.linear.y = 0.0;
        odom.twist.twist.angular.z = current_w_;

        // Điền hiệp phương sai Twist 6x6 từ tham số YAML, kẹp đường chéo bằng covariance_max_
        odom.twist.covariance.fill(0.0);
        odom.twist.covariance[0]  = std::clamp(twist_cov_vx_, 0.0, covariance_max_);
        odom.twist.covariance[7]  = std::clamp(twist_cov_vy_, 0.0, covariance_max_);
        odom.twist.covariance[14] = std::clamp(twist_cov_unused_, 0.0, covariance_max_);
        odom.twist.covariance[21] = std::clamp(twist_cov_unused_, 0.0, covariance_max_);
        odom.twist.covariance[28] = std::clamp(twist_cov_unused_, 0.0, covariance_max_);
        odom.twist.covariance[35] = std::clamp(twist_cov_wz_, 0.0, covariance_max_);

        pub_odom->publish(odom);

        // 2. Phát TF odom -> base_link (bật/tắt bằng publish_tf)
        if (publish_tf_) {
            geometry_msgs::msg::TransformStamped tf_msg;
            tf_msg.header.stamp = stamp;
            tf_msg.header.frame_id = odom_frame_;
            tf_msg.child_frame_id = base_frame_;

            tf_msg.transform.translation.x = X(0);
            tf_msg.transform.translation.y = X(1);
            tf_msg.transform.translation.z = 0.0;
            tf_msg.transform.rotation = q_msg;

            tf_broadcaster_->sendTransform(tf_msg);
        }
    }

    // Biến thành viên
    double R, L, R_imu;
    double q_yaw_, sigma_dist_, q_xy_floor_, covariance_max_;
    double yaw_offset = 0.0;
    double current_v_ = 0.0;
    double current_w_ = 0.0;
    bool imu_initialized = false;

    std::string odom_frame_, base_frame_;
    bool publish_tf_ = true;
    double publish_rate_hz_ = 50.0;
    double pose_cov_unused_, twist_cov_vx_, twist_cov_vy_, twist_cov_wz_, twist_cov_unused_;

    Eigen::Vector3d X; 
    Eigen::Matrix3d P;
    rclcpp::Time last_time;
    
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr sub_speeds;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr publish_timer_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<EKFFusionNode>());
    } catch (const std::exception &e) {
        RCLCPP_FATAL(rclcpp::get_logger("ekf_fusion_node"), "Dừng node do cấu hình không hợp lệ: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}