#include "my_robot_communication/vda5050_node.hpp"
#include <chrono>
#include <iomanip>
#include <sstream>

using namespace std::chrono_literals;

Vda5050Node::Vda5050Node() : Node("vda5050_node"), mosqpp::mosquittopp() {
    // 0. KHAI BÁO VÀ ĐỌC PARAMETERS
    this->declare_parameter<std::string>("mqtt_broker_ip", "127.0.0.1");
    this->declare_parameter<int>("mqtt_broker_port", 1883);
    this->declare_parameter<std::string>("mqtt_username", "");
    this->declare_parameter<std::string>("mqtt_password", "");
    this->declare_parameter<std::string>("mqtt_ca_cert_path", "");
    this->declare_parameter<std::string>("manufacturer", "DefaultCorp");
    this->declare_parameter<std::string>("serial_number", "AGV-000");
    this->declare_parameter<std::string>("version", "1.0.0");
    this->declare_parameter<int>("state_publish_period_ms", 1000);

    mqtt_broker_ip_ = this->get_parameter("mqtt_broker_ip").as_string();
    mqtt_broker_port_ = this->get_parameter("mqtt_broker_port").as_int();
    mqtt_username_ = this->get_parameter("mqtt_username").as_string();
    mqtt_password_ = this->get_parameter("mqtt_password").as_string();
    mqtt_ca_cert_path_ = this->get_parameter("mqtt_ca_cert_path").as_string();
    manufacturer_ = this->get_parameter("manufacturer").as_string();
    serial_number_ = this->get_parameter("serial_number").as_string();
    version_ = this->get_parameter("version").as_string();
    state_publish_period_ms_ = this->get_parameter("state_publish_period_ms").as_int();

    this->declare_parameter<double>("max_v", 2.0);
    this->declare_parameter<double>("min_v", -2.0);
    max_v_ = this->get_parameter("max_v").as_double();
    min_v_ = this->get_parameter("min_v").as_double();

    // 1. KHỞI TẠO MQTT CLIENT
    mosqpp::lib_init();
    
    // Gán client_id duy nhất dựa trên Serial Number
    std::string client_id = serial_number_ + "_vda5050_bridge";
    this->reinitialise(client_id.c_str(), true); // true = clean session
    
    if (!mqtt_username_.empty() || !mqtt_password_.empty()) {
        this->username_pw_set(
            mqtt_username_.empty() ? nullptr : mqtt_username_.c_str(), 
            mqtt_password_.empty() ? nullptr : mqtt_password_.c_str()
        );
    }

    if (!mqtt_ca_cert_path_.empty()) {
        // tls_set(cafile, capath, certfile, keyfile, pw_callback)
        int tls_rc = this->tls_set(mqtt_ca_cert_path_.c_str(), nullptr, nullptr, nullptr, nullptr);
        if (tls_rc == MOSQ_ERR_SUCCESS) {
            RCLCPP_INFO(this->get_logger(), ">>> TLS Configured via CA: %s <<<", mqtt_ca_cert_path_.c_str());
        } else {
            RCLCPP_ERROR(this->get_logger(), "TLS Setup Failed! Error code: %d", tls_rc);
        }
    }

    // Thiết lập Backoff (Reconnect tự động chống nghẽn mạng)
    this->reconnect_delay_set(2, 30, true);

    // Thiết lập LWT trước khi gọi connect
    std::string conn_topic = "uagv/v2/" + manufacturer_ + "/" + serial_number_ + "/connection";
    std::string lwt_payload = build_lwt_payload();
    this->will_set(conn_topic.c_str(), lwt_payload.length(), lwt_payload.c_str(), 1, true);

    // Kết nối không chặn (Async) tới MQTT Broker
    int conn_res = this->connect_async(mqtt_broker_ip_.c_str(), mqtt_broker_port_, 60);
    if (conn_res == MOSQ_ERR_SUCCESS) {
        RCLCPP_INFO(this->get_logger(), "MQTT Connect Async initiated to %s:%d", mqtt_broker_ip_.c_str(), mqtt_broker_port_);
    } else {
        RCLCPP_ERROR(this->get_logger(), "MQTT Connect Async Failed! Code: %d", conn_res);
    }
    
    this->loop_start(); 

    // 2. KHỞI TẠO ROS SUBSCRIBERS VÀ TIMER
    telemetry_sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
        "telemetry_data", 10, std::bind(&Vda5050Node::telemetry_callback, this, std::placeholders::_1));

    mode_sub_ = this->create_subscription<std_msgs::msg::Int8>(
        "robot_mode", 10, std::bind(&Vda5050Node::robot_mode_callback, this, std::placeholders::_1));

    control_source_sub_ = this->create_subscription<std_msgs::msg::Int8>(
        "control_source", 10, std::bind(&Vda5050Node::control_source_callback, this, std::placeholders::_1));
    
    plc_status_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "plc_connection_ok", 10, std::bind(&Vda5050Node::plc_status_callback, this, std::placeholders::_1));

    state_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(state_publish_period_ms_), 
        std::bind(&Vda5050Node::state_publish_loop, this));
        
    RCLCPP_INFO(this->get_logger(), "VDA5050 Node initialized. ID: %s", client_id.c_str());
}

// --- HÀM HỦY ---
Vda5050Node::~Vda5050Node() {
    // 1. CHỦ ĐỘNG BÁO OFFLINE TRƯỚC KHI TẮT
    std::string conn_topic = "uagv/v2/" + manufacturer_ + "/" + serial_number_ + "/connection";
    std::string offline_payload = build_connection_payload("OFFLINE");

    // Publish với QoS 1 và Retain = true
    this->publish(nullptr, conn_topic.c_str(), offline_payload.length(), offline_payload.c_str(), 1, true);

    // [QUAN TRỌNG] Để Node ngủ 100ms. 
    // Lý do: mosquitto chạy gửi data ở một thread nền bất đồng bộ. 
    // Nếu gọi loop_stop(true) ngay lập tức, thread sẽ bị giết trước khi kịp đẩy bản tin OFFLINE ra card mạng.
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // 2. Ngắt thread và socket an toàn
    this->loop_stop(true);
    this->disconnect();
    mosqpp::lib_cleanup();
    RCLCPP_INFO(this->get_logger(), ">>> VDA5050 Node published OFFLINE and shut down gracefully. <<<");
}

// =======================================================================
// MQTT CALLBACKS
// =======================================================================
void Vda5050Node::on_connect(int rc) {
    if (rc == 0) {
        RCLCPP_INFO(this->get_logger(), ">>> MQTT BROKER CONNECTED SUCESSFULLY! <<<");
        
        std::string conn_topic = "uagv/v2/" + manufacturer_ + "/" + serial_number_ + "/connection";
        std::string conn_payload = build_connection_payload();
        this->publish(nullptr, conn_topic.c_str(), conn_payload.length(), conn_payload.c_str(), 1, true);

        std::string fact_topic = "uagv/v2/" + manufacturer_ + "/" + serial_number_ + "/factsheet";
        std::string fact_payload = build_factsheet_payload();
        this->publish(nullptr, fact_topic.c_str(), fact_payload.length(), fact_payload.c_str(), 1, true);
    } else {
        RCLCPP_WARN(this->get_logger(), "MQTT Connection Refused! RC: %d", rc);
    }
}

void Vda5050Node::on_disconnect(int rc) {
    if (rc != 0) {
        RCLCPP_WARN(this->get_logger(), ">>> MQTT CONNECTION LOST! (RC: %d). Auto-reconnecting... <<<", rc);
    } else {
        RCLCPP_INFO(this->get_logger(), ">>> MQTT Client gracefully disconnected. <<<");
    }
}

// =======================================================================
// ROS 2 CALLBACKS
// =======================================================================
void Vda5050Node::telemetry_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
    if (msg->data.size() < 14) return;
    
    std::lock_guard<std::mutex> lock(data_mutex_);
    has_received_telemetry_ = true;
    current_x_ = msg->data[1];
    current_y_ = msg->data[3];
    current_theta_ = msg->data[5]; 
    current_v_ = msg->data[7];
    current_w_ = msg->data[9];
    current_wl_ = msg->data[11];
    current_wr_ = msg->data[13];
}

void Vda5050Node::robot_mode_callback(const std_msgs::msg::Int8::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    robot_mode_ = msg->data;
}

void Vda5050Node::control_source_callback(const std_msgs::msg::Int8::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    control_source_ = msg->data;
}

void Vda5050Node::plc_status_callback(const std_msgs::msg::Bool::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    plc_connection_ok_ = msg->data;
}

// =======================================================================
// TIMER LOOP
// =======================================================================
void Vda5050Node::state_publish_loop() {
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (!has_received_telemetry_) return; // Chưa có tọa độ thực từ ROS -> Chưa publish lên Server để tránh báo sai
    }
    
    std::string state_payload = build_state_payload();
    std::string topic = "uagv/v2/" + manufacturer_ + "/" + serial_number_ + "/state";
    
    this->publish(nullptr, topic.c_str(), state_payload.length(), state_payload.c_str(), 0, false);
    RCLCPP_INFO(this->get_logger(), "Published State [%d] to MQTT", state_msg_id_ - 1);
}

// =======================================================================
// JSON BUILDERS
// =======================================================================
std::string Vda5050Node::build_lwt_payload() {
    std::lock_guard<std::mutex> lock(data_mutex_); // Bảo vệ counter khi chạy ở thread constructor
    json lwt_json;
    lwt_json["headerId"] = connection_msg_id_++;
    lwt_json["timestamp"] = get_iso8601_timestamp();
    lwt_json["version"] = version_;
    lwt_json["manufacturer"] = manufacturer_;
    lwt_json["serialNumber"] = serial_number_;
    lwt_json["connectionState"] = "CONNECTIONBROKEN"; 
    return lwt_json.dump();
}

std::string Vda5050Node::build_connection_payload(const std::string& status) {
    std::lock_guard<std::mutex> lock(data_mutex_); // Bảo vệ counter khi chạy ở thread mosquitto
    json conn_json;
    conn_json["headerId"] = connection_msg_id_++;
    conn_json["timestamp"] = get_iso8601_timestamp();
    conn_json["version"] = version_;
    conn_json["manufacturer"] = manufacturer_;
    conn_json["serialNumber"] = serial_number_;
    
    conn_json["connectionState"] = status; 
    
    return conn_json.dump();
}

std::string Vda5050Node::build_factsheet_payload() {
    std::lock_guard<std::mutex> lock(data_mutex_); // Bảo vệ counter
    json fact_json;
    fact_json["headerId"] = factsheet_msg_id_++;
    fact_json["timestamp"] = get_iso8601_timestamp();
    fact_json["version"] = version_;
    fact_json["manufacturer"] = manufacturer_;
    fact_json["serialNumber"] = serial_number_;

    // Cấu trúc chuẩn theo Schema: agvKinematic nằm trong typeSpecification
    fact_json["typeSpecification"] = {
        {"agvKinematic", "DIFF"},
        {"agvClass", "CARRIER"} // Có thể tùy chọn thêm để FMS/OIA dễ nhận diện
    };
    
    fact_json["physicalParameters"] = {
        {"speedMin", min_v_},
        {"speedMax", max_v_},
        {"accelerationMax", 1.0}, 
        {"decelerationMax", 2.0}
    };
    
    fact_json["protocolFeatures"] = {
        {"agvActionSupported", false}
    };

    return fact_json.dump();
}

std::string Vda5050Node::build_state_payload() {
    std::lock_guard<std::mutex> lock(data_mutex_); 
    json state_json;
    state_json["headerId"] = state_msg_id_++;
    state_json["timestamp"] = get_iso8601_timestamp();
    state_json["version"] = version_;
    state_json["manufacturer"] = manufacturer_;
    state_json["serialNumber"] = serial_number_;

    // Order Info (Mặc định khi chưa chạy map)
    state_json["orderId"] = ""; 
    state_json["orderUpdateId"] = 0;
    
    // Position
    state_json["agvPosition"] = {
        {"x", current_x_},
        {"y", current_y_},
        {"theta", current_theta_},
        {"mapId", "my_map"},
        {"positionInitialized", true}
    };
    
    // Velocity
    state_json["velocity"] = {
        {"vx", current_v_},
        {"vy", 0.0},
        {"omega", current_w_}
    };

    // Driving
    bool is_driving = (std::abs(current_v_) > 0.05f || std::abs(current_w_) > 0.05f);
    state_json["driving"] = is_driving;

    state_json["nodeStates"] = json::array();
    state_json["edgeStates"] = json::array();
    state_json["actionStates"] = json::array();
    
    state_json["safetyState"] = {
        {"eStop", "NONE"},
        {"fieldViolation", false}
    };
    
    state_json["paused"] = false; 
    state_json["newBaseRequest"] = false;
    state_json["distanceSinceLastNode"] = 0.0;

    // Battery 
    state_json["batteryState"] = {{"batteryCharge", battery_charge_}};
    
    // Operating Mode
    // Dựa vào hệ thống hiện tại: 0 = App C# lái (MANUAL), 1 = PLC lái (AUTOMATIC)
    if (control_source_ == 1) {
        state_json["operatingMode"] = "AUTOMATIC";
    } else {
        state_json["operatingMode"] = "MANUAL";
    }

    // Errors array
    json errors_array = json::array(); 
    if (!plc_connection_ok_) {
        errors_array.push_back({
            {"errorType", "PLC_CONNECTION_LOST"},
            {"errorLevel", "WARNING"}, // Dùng WARNING hoặc FATAL tùy hệ thống
            {"errorDescription", "Lost connection or heartbeat to the PLC gateway."}
        });
    }
    state_json["errors"] = errors_array;
    
    return state_json.dump(); 
}

// =======================================================================
// UTILS
// =======================================================================
std::string Vda5050Node::get_iso8601_timestamp() {
    auto now = std::chrono::system_clock::now();
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;
    std::time_t now_c = std::chrono::system_clock::to_time_t(now);
    std::tm* now_tm = std::gmtime(&now_c); 

    std::ostringstream ss;
    ss << std::put_time(now_tm, "%Y-%m-%dT%H:%M:%S");
    ss << '.' << std::setfill('0') << std::setw(3) << ms.count() << 'Z';
    return ss.str();
}

// =======================================================================
// MAIN ENTRY POINT
// =======================================================================
int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Vda5050Node>());
    rclcpp::shutdown();
    return 0;
}