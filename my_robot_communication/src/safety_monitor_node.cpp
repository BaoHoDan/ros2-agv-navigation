#include "my_robot_communication/safety_monitor_node.hpp"
#include <nlohmann/json.hpp>
#include <iostream>

using json = nlohmann::json;
using namespace std::chrono_literals;

SafetyMonitorNode::SafetyMonitorNode(const std::string& node_name)
    : Node(node_name), mosqpp::mosquittopp("ros2_safety_monitor", true),
      is_currently_paused_(false)
{
    load_parameters();

    // 1. Khởi tạo ROS2 Publisher
    pause_pub_ = this->create_publisher<std_msgs::msg::Bool>("external_pause_request", 10);

    // 2. Khởi tạo MQTT TLS
    mosqpp::lib_init();
    setup_mqtt();

    // Khởi tạo thời gian nhận tin nhắn mặc định là Now (để watchdog bắt đầu đếm)
    last_msg_time_ = this->now();

    // 3. Khởi tạo Timer kiểm tra Timeout định kỳ (chạy mỗi 100ms)
    watchdog_timer_ = this->create_wall_timer(
        100ms, std::bind(&SafetyMonitorNode::check_timeout_callback, this));
        
    RCLCPP_INFO(this->get_logger(), "SafetyMonitorNode khởi tạo thành công.");
}

SafetyMonitorNode::~SafetyMonitorNode() {
    this->loop_stop(true);
    this->disconnect();
    mosqpp::lib_cleanup();
}

void SafetyMonitorNode::load_parameters() {
    this->declare_parameter("mqtt_broker_ip", "192.168.2.249");
    this->declare_parameter("mqtt_broker_port", 8883);
    this->declare_parameter("mqtt_username", "");
    this->declare_parameter("mqtt_password", "");
    this->declare_parameter("mqtt_ca_cert_path", "");
    this->declare_parameter("mqtt_topic", "oia/labdemo/agv01/proximity_alert");
    this->declare_parameter("timeout_ms", 500);

    mqtt_ip_ = this->get_parameter("mqtt_broker_ip").as_string();
    mqtt_port_ = this->get_parameter("mqtt_broker_port").as_int();
    mqtt_user_ = this->get_parameter("mqtt_username").as_string();
    mqtt_pass_ = this->get_parameter("mqtt_password").as_string();
    ca_cert_ = this->get_parameter("mqtt_ca_cert_path").as_string();
    topic_ = this->get_parameter("mqtt_topic").as_string();
    timeout_ms_ = this->get_parameter("timeout_ms").as_int();
}

void SafetyMonitorNode::setup_mqtt() {
    if (!mqtt_user_.empty() && !mqtt_pass_.empty()) {
        this->username_pw_set(mqtt_user_.c_str(), mqtt_pass_.c_str());
    }

    if (!ca_cert_.empty()) {
        int tls_rc = this->tls_set(ca_cert_.c_str(), nullptr, nullptr, nullptr, nullptr);
        if (tls_rc != MOSQ_ERR_SUCCESS) {
            RCLCPP_ERROR(this->get_logger(), "[MQTT] Cấu hình TLS thất bại: %d", tls_rc);
        }
    }

    int rc = this->connect_async(mqtt_ip_.c_str(), mqtt_port_, 60);
    if (rc == MOSQ_ERR_SUCCESS) {
        this->loop_start();
    } else {
        RCLCPP_ERROR(this->get_logger(), "[MQTT] Lỗi kết nối Broker: %d", rc);
    }
}

void SafetyMonitorNode::on_connect(int rc) {
    if (rc == 0) {
        RCLCPP_INFO(this->get_logger(), "[MQTT] Đã kết nối Broker. Đang subscribe: %s", topic_.c_str());
        this->subscribe(nullptr, topic_.c_str(), 0);
    } else {
        RCLCPP_ERROR(this->get_logger(), "[MQTT] Kết nối bị từ chối, mã lỗi: %d", rc);
    }
}

void SafetyMonitorNode::on_disconnect(int rc) {
    if (rc != 0) {
        RCLCPP_WARN(this->get_logger(), "[MQTT] Mất kết nối! Đang tự động kết nối lại...");
    }
}

void SafetyMonitorNode::on_message(const struct mosquitto_message *message) {
    if (message->payload == nullptr) return;
    std::string payload_str(static_cast<char*>(message->payload), message->payloadlen);
    
    try {
        auto j = json::parse(payload_str);
        if (j.contains("alertLevel")) {
            std::string alert = j["alertLevel"].get<std::string>();
            bool should_pause = (alert == "STOP" || alert == "SLOW");
            
            // Khóa an toàn luồng và cập nhật trạng thái
            std::lock_guard<std::mutex> lock(state_mutex_);
            last_msg_time_ = this->now();
            
            // Chỉ in ra màn hình khi có sự thay đổi thực sự từ camera
            if (is_currently_paused_ != should_pause) {
                is_currently_paused_ = should_pause;
                if (is_currently_paused_) {
                    RCLCPP_INFO(this->get_logger(), "==> AGV PAUSED (MQTT STOP requested)");
                } else {
                    RCLCPP_INFO(this->get_logger(), "==> AGV RESUMED (SAFE)");
                }
            }
        }
    } catch (const json::parse_error& e) {
        // Bỏ qua lỗi parse để không làm trôi log
    }
}

void SafetyMonitorNode::check_timeout_callback() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    auto elapsed_ms = (this->now() - last_msg_time_).seconds() * 1000.0;
    
    // 1. Kiểm tra nếu rớt mạng MQTT
    if (elapsed_ms > timeout_ms_) {
        if (!is_currently_paused_) {
            is_currently_paused_ = true; // Ép dừng
            RCLCPP_WARN(this->get_logger(), "[SAFETY] Mất tín hiệu MQTT Proximity! Kích hoạt DỪNG KHẨN CẤP.");
        }
    }
    
    // 2. LUÔN LUÔN PUBLISH TRẠNG THÁI (10 LẦN/GIÂY) BẰNG LUỒNG CỦA ROS 2
    // Đảm bảo Controller không bao giờ bị đói tín hiệu ROS
    std_msgs::msg::Bool msg;
    msg.data = is_currently_paused_;
    pause_pub_->publish(msg);
}

void SafetyMonitorNode::evaluate_and_publish(bool request_pause) {
    // 1. CHỈ IN LOG KHI CÓ SỰ THAY ĐỔI (để tránh spam Terminal)
    if (is_currently_paused_ != request_pause) {
        if (request_pause) {
            RCLCPP_INFO(this->get_logger(), "==> AGV PAUSED (STOP requested or Timeout)");
        } else {
            RCLCPP_INFO(this->get_logger(), "==> AGV RESUMED (SAFE)");
        }
    }
    
    // Cập nhật biến trạng thái
    is_currently_paused_ = request_pause;
    
    // 2. LUÔN LUÔN PUBLISH LIÊN TỤC (Level-triggered) - Bỏ điều kiện if
    std_msgs::msg::Bool msg;
    msg.data = is_currently_paused_;
    pause_pub_->publish(msg);
}

int main(int argc, char **argv)
{
    // Khởi tạo ROS 2
    rclcpp::init(argc, argv);
    
    // Tạo node
    auto node = std::make_shared<SafetyMonitorNode>();
    
    // Đưa node vào vòng lặp spin của ROS 2 để xử lý timer, callback
    rclcpp::spin(node);
    
    // Dọn dẹp trước khi thoát
    rclcpp::shutdown();
    
    return 0;
}