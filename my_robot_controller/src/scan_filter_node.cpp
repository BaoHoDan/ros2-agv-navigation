#include <cmath>
#include <limits>
#include <string>
#include <vector>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

class ScanFilterNode : public rclcpp::Node {
public:
    ScanFilterNode() : Node("scan_filter_node") {
        // --- Đọc tham số từ YAML ---
        input_topic_ = this->declare_parameter<std::string>("input_topic", "scan_raw");
        output_topic_ = this->declare_parameter<std::string>("output_topic", "scan");

        filter_enabled_ = this->declare_parameter<bool>("filter_enabled", false);
        range_filter_enabled_ = this->declare_parameter<bool>("range_filter_enabled", false);
        min_valid_range_ = this->declare_parameter<double>("min_valid_range", 0.05);
        max_valid_range_ = this->declare_parameter<double>("max_valid_range", 12.0);

        angle_filter_enabled_ = this->declare_parameter<bool>("angle_filter_enabled", false);
        exclude_max_distance_ = this->declare_parameter<double>("exclude_max_distance", 0.0);
        exclude_min_deg_ = this->declare_parameter<std::vector<double>>(
            "exclude_angles_min_deg", std::vector<double>{});
        exclude_max_deg_ = this->declare_parameter<std::vector<double>>(
            "exclude_angles_max_deg", std::vector<double>{});

        if (exclude_min_deg_.size() != exclude_max_deg_.size()) {
            RCLCPP_WARN(this->get_logger(),
                "Kích thước exclude_angles_min_deg (%zu) và exclude_angles_max_deg (%zu) không khớp! Sẽ lấy theo cặp nhỏ hơn.",
                exclude_min_deg_.size(), exclude_max_deg_.size());
        }

        // Subscribe bằng SensorDataQoS (tương thích cả BestEffort lẫn Reliable từ sllidar_node)
        sub_scan_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            input_topic_, rclcpp::SensorDataQoS(),
            std::bind(&ScanFilterNode::scan_callback, this, std::placeholders::_1));

        // Publish bằng Reliable QoS để RViz2, slam_toolbox và Nav2 đều nhận ổn định
        pub_scan_ = this->create_publisher<sensor_msgs::msg::LaserScan>(
            output_topic_, rclcpp::QoS(rclcpp::KeepLast(10)).reliable());

        RCLCPP_INFO(this->get_logger(),
            "Scan Filter Node sẵn sàng (%s -> %s | filter_enabled=%s, range_filter=%s, angle_filter=%s).",
            input_topic_.c_str(), output_topic_.c_str(),
            filter_enabled_ ? "true" : "false",
            range_filter_enabled_ ? "true" : "false",
            angle_filter_enabled_ ? "true" : "false");
    }

private:
    void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        // Nếu tắt lọc: chuyển thẳng nguyên vẹn dữ liệu ra /scan
        if (!filter_enabled_) {
            pub_scan_->publish(*msg);
            return;
        }

        auto filtered = *msg;
        const size_t n = filtered.ranges.size();
        const bool has_intensities = (filtered.intensities.size() == n);
        const size_t num_sectors = std::min(exclude_min_deg_.size(), exclude_max_deg_.size());
        const float inf_val = std::numeric_limits<float>::infinity();

        for (size_t i = 0; i < n; ++i) {
            float r = filtered.ranges[i];
            if (!std::isfinite(r)) {
                continue;
            }

            bool drop_ray = false;

            // 1. Lọc theo khoảng cách (loại bỏ điểm nằm trong vùng mù / thân xe gần tâm LiDAR)
            if (range_filter_enabled_) {
                if (r < static_cast<float>(min_valid_range_) ||
                    r > static_cast<float>(max_valid_range_)) {
                    drop_ray = true;
                }
            }

            // 2. Lọc theo vùng góc bị che (hỗ trợ cả dải góc băng qua +-180 độ, vd: min=165, max=-165)
            if (!drop_ray && angle_filter_enabled_ && num_sectors > 0) {
                double angle_rad = filtered.angle_min + static_cast<double>(i) * filtered.angle_increment;
                double angle_deg = std::atan2(std::sin(angle_rad), std::cos(angle_rad)) * 180.0 / M_PI;

                for (size_t k = 0; k < num_sectors; ++k) {
                    double a_min = exclude_min_deg_[k];
                    double a_max = exclude_max_deg_[k];
                    bool in_sector = (a_min <= a_max)
                        ? (angle_deg >= a_min && angle_deg <= a_max)
                        : (angle_deg >= a_min || angle_deg <= a_max);

                    if (in_sector) {
                        // Nếu exclude_max_distance <= 0: cắt toàn bộ tia trong góc đó;
                        // Ngược lại chỉ cắt tia gần hơn exclude_max_distance (vd: cắt riêng thân cột)
                        if (exclude_max_distance_ <= 0.0 || r <= static_cast<float>(exclude_max_distance_)) {
                            drop_ray = true;
                            break;
                        }
                    }
                }
            }

            if (drop_ray) {
                filtered.ranges[i] = inf_val;
                if (has_intensities) {
                    filtered.intensities[i] = 0.0f;
                }
            }
        }

        pub_scan_->publish(filtered);
    }

    std::string input_topic_, output_topic_;
    bool filter_enabled_, range_filter_enabled_, angle_filter_enabled_;
    double min_valid_range_, max_valid_range_, exclude_max_distance_;
    std::vector<double> exclude_min_deg_, exclude_max_deg_;

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_scan_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ScanFilterNode>());
    rclcpp::shutdown();
    return 0;
}