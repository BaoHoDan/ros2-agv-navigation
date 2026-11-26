#include "my_robot_communication/follow_controller_node.hpp"
#include <chrono>
#include <cmath>
#include <algorithm> // Chứa hàm std::clamp

using namespace std::chrono_literals;

FollowControllerNode::FollowControllerNode() : Node("follow_controller_node"), mosqpp::mosquittopp() {
    this->declare_parameter<std::string>("mqtt_broker_ip", "127.0.0.1");
    this->declare_parameter<int>("mqtt_broker_port", 1883);
    this->declare_parameter<std::string>("mqtt_sub_topic", "oia/labdemo/agv01/follow_target");
    this->declare_parameter<std::string>("mqtt_username", "");
    this->declare_parameter<std::string>("mqtt_password", "");
    this->declare_parameter<std::string>("mqtt_ca_cert_path", "");

    this->declare_parameter<double>("v_max", 2.0);
    this->declare_parameter<double>("w_max", 3.0); 
    this->declare_parameter<double>("k_bearing", 1.5);
    this->declare_parameter<double>("k_distance", 0.8);
    this->declare_parameter<double>("safe_distance_min", 0.5);
    this->declare_parameter<double>("desired_distance", 1.2);
    this->declare_parameter<int>("data_timeout_ms", 400);

    this->declare_parameter<double>("wheel_radius", 0.035);
    this->declare_parameter<double>("wheel_base", 0.2625);

    // Gán dữ liệu (Hàm .as_double() cast tự động xuống float của C++ một cách an toàn)
    mqtt_broker_ip_ = this->get_parameter("mqtt_broker_ip").as_string();
    mqtt_broker_port_ = this->get_parameter("mqtt_broker_port").as_int();
    mqtt_sub_topic_ = this->get_parameter("mqtt_sub_topic").as_string();
    mqtt_username_ = this->get_parameter("mqtt_username").as_string();
    mqtt_password_ = this->get_parameter("mqtt_password").as_string();
    mqtt_ca_cert_path_ = this->get_parameter("mqtt_ca_cert_path").as_string();
    
    v_max_ = this->get_parameter("v_max").as_double();
    w_max_ = this->get_parameter("w_max").as_double();
    k_bearing_ = this->get_parameter("k_bearing").as_double();
    k_distance_ = this->get_parameter("k_distance").as_double();
    safe_distance_min_ = this->get_parameter("safe_distance_min").as_double();
    desired_distance_ = this->get_parameter("desired_distance").as_double();
    data_timeout_ms_ = this->get_parameter("data_timeout_ms").as_int();
    
    R_ = this->get_parameter("wheel_radius").as_double();
    L_ = this->get_parameter("wheel_base").as_double();

    // =======================================================================
    // KHỞI TẠO MQTT CLIENT
    // =======================================================================
    mosqpp::lib_init();
    std::string client_id = "pi_follow_controller_node";
    this->reinitialise(client_id.c_str(), true); 

    if (!mqtt_username_.empty() || !mqtt_password_.empty()) {
        this->username_pw_set(
            mqtt_username_.empty() ? nullptr : mqtt_username_.c_str(), 
            mqtt_password_.empty() ? nullptr : mqtt_password_.c_str()
        );
    }
    if (!mqtt_ca_cert_path_.empty()) {
        this->tls_set(mqtt_ca_cert_path_.c_str(), nullptr, nullptr, nullptr, nullptr);
    }

    this->connect_async(mqtt_broker_ip_.c_str(), mqtt_broker_port_, 60);
    this->loop_start();

    // =======================================================================
    // KHỞI TẠO ROS 2 PUBLISHER / SUBSCRIBER
    // =======================================================================
    manual_cmd_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("cmd_vel_manual", 10);
    mode_pub_ = this->create_publisher<std_msgs::msg::Int8>("robot_mode", 10);
    follow_request_pub_ = this->create_publisher<std_msgs::msg::Bool>("follow_mode_requested", 10);

    control_source_sub_ = this->create_subscription<std_msgs::msg::Int8>(
        "control_source", 10, std::bind(&FollowControllerNode::control_source_callback, this, std::placeholders::_1));
        
    plc_status_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "plc_connection_ok", 10, std::bind(&FollowControllerNode::plc_status_callback, this, std::placeholders::_1));

    last_received_time_ = this->now();
    // Vòng lặp điều khiển 50Hz (20ms)
    timer_ = this->create_wall_timer(20ms, std::bind(&FollowControllerNode::control_loop, this));
}

FollowControllerNode::~FollowControllerNode() {
    this->loop_stop(true);
    this->disconnect();
    mosqpp::lib_cleanup();
}

// =======================================================================
// MQTT CALLBACKS
// =======================================================================
void FollowControllerNode::on_connect(int rc) {
    if (rc == 0) this->subscribe(nullptr, mqtt_sub_topic_.c_str(), 0);
}

void FollowControllerNode::on_disconnect(int) {}

void FollowControllerNode::on_message(const struct mosquitto_message *message) {
    if (message->payload == nullptr) return;
    std::string payload_str(static_cast<char*>(message->payload), message->payloadlen);
    
    try {
        auto j = json::parse(payload_str);
        
        std::lock_guard<std::mutex> lock(data_mutex_);
        
        if (j.contains("personDetected") && j["personDetected"].is_boolean()) {
            person_detected_ = j["personDetected"];
        }
        
        if (j.contains("distance") && j["distance"].is_number()) {
            distance_ = j["distance"];
        }
        if (j.contains("bearing") && j["bearing"].is_number()) {
            bearing_ = j["bearing"];
        }
        if (j.contains("timestamp") && j["timestamp"].is_string()) {
            last_data_timestamp_ = j["timestamp"];
        }
        
        last_received_time_ = this->now(); 

    } catch (const json::exception&) {}
}

// =======================================================================
// ROS 2 CALLBACKS
// =======================================================================
void FollowControllerNode::control_source_callback(const std_msgs::msg::Int8::SharedPtr msg) {
    current_control_source_ = msg->data;
}

void FollowControllerNode::plc_status_callback(const std_msgs::msg::Bool::SharedPtr msg) {
    plc_connection_ok_ = msg->data;
}

// =======================================================================
// BƯỚC 6: VÒNG LẶP ĐIỀU KHIỂN (CONTROL LOOP)
// =======================================================================
void FollowControllerNode::control_loop() {
    // 1. LẤY DỮ LIỆU TỪ CACHE (Trong Mutex)
    bool local_detected;
    float local_distance;
    float local_bearing;
    double elapsed_ms;

    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        local_detected = person_detected_;
        local_distance = distance_;
        local_bearing = bearing_;
        elapsed_ms = (this->now() - last_received_time_).seconds() * 1000.0;
    }

    // Luôn báo cáo yêu cầu "Xin quyền Follow" cho plc_gateway_node
    // Yêu cầu chỉ hợp lệ khi AI thấy người VÀ data chưa bị timeout
    bool is_valid_target = local_detected && (elapsed_ms < data_timeout_ms_);
    auto req_msg = std_msgs::msg::Bool();
    req_msg.data = is_valid_target;
    follow_request_pub_->publish(req_msg);

    // ==========================================================
    // ĐIỀU KIỆN 1: Dừng ngay nếu chế độ khác (App, PLC) đang lái
    // ==========================================================
    if (current_control_source_ != 2) {
        return; 
    }

    // Chuẩn bị biến tính toán
    float v = 0.0f;
    float w = 0.0f;
    float wL = 0.0f;
    float wR = 0.0f;

    // ==========================================================
    // KIỂM TRA ĐIỀU KIỆN 2, 3, 4
    // ==========================================================
    if (plc_connection_ok_ && local_detected && (elapsed_ms < data_timeout_ms_)) {
        
        // Tính toán Vận tốc góc quay (w)
        float w_raw = k_bearing_ * local_bearing;
        w = std::clamp(w_raw, -w_max_, w_max_);

        // Tính toán Vận tốc tịnh tiến (v)
        if (local_distance < safe_distance_min_) {
            v = 0.0f; // Ở quá gần -> Phanh gấp / Đứng yên
        } else {
            float v_raw = k_distance_ * (local_distance - desired_distance_);
            v = std::clamp(v_raw, -v_max_, v_max_);
        }
    } 
    else {
        // Một trong các điều kiện an toàn vi phạm (mất sóng PLC, mất người, timeout...)
        v = 0.0f;
        w = 0.0f;
        // Bắt buộc phải tính tiếp wL, wR (sẽ = 0) và publish đi
    }

    // ==========================================================
    // TÍNH TOÁN KINEMATICS (Từ v, w ra tốc độ 2 bánh)
    // ==========================================================
    wL = (v - w * (L_ / 2.0f)) / R_;
    wR = (v + w * (L_ / 2.0f)) / R_;

    // ==========================================================
    // ĐÓNG GÓI VÀ PUBLISH
    // ==========================================================
    // Bắt buộc phải publish liên tục dù wL = wR = 0, để robot_main_controller
    // không bị dính cơ chế tự động hạ mode (fallback sang 0x01 sau 1s mất lệnh).
    auto mode_msg = std_msgs::msg::Int8();
    mode_msg.data = 0x02; // Mode 0x02: Đọc trực tiếp tốc độ 2 bánh wL, wR
    mode_pub_->publish(mode_msg);

    auto cmd_msg = std_msgs::msg::Float32MultiArray();
    // Mảng 7 phần tử: [x, y, theta, v, w, wL, wR]
    // robot_main_controller.cpp chỉ lấy phần tử index [5] và [6] với Mode 0x02.
    // Các phần tử khác điền 0.0 theo yêu cầu.
    cmd_msg.data = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, wL, wR};
    manual_cmd_pub_->publish(cmd_msg);
}

// =======================================================================
// MAIN ENTRY POINT
// =======================================================================
int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FollowControllerNode>());
    rclcpp::shutdown();
    return 0;
}