#include "my_robot_communication/plc_gateway_node.hpp"
#include "my_robot_communication/modbus_backend.hpp"
#include "my_robot_communication/opcua_backend.hpp"
#include <algorithm>
#include <cmath>

using namespace std::chrono_literals;

// =========================================================================
// NODE ROS 2 CHÍNH (SINGLE LOGIC GATEWAY)
// =========================================================================
PlcGatewayNode :: PlcGatewayNode() : Node("plc_gateway_node") {
    // 1. Khai báo và đọc tham số
    this->declare_parameter<std::string>("protocol", "opcua");
    this->declare_parameter<std::string>("opcua_url", "opc.tcp://127.0.0.1:4840");
    this->declare_parameter<int>("modbus_port", 5020);

    std::string protocol = this->get_parameter("protocol").as_string();
    std::string opcua_url = this->get_parameter("opcua_url").as_string();
    int modbus_port = this->get_parameter("modbus_port").as_int();

    if (protocol == "modbus") {
        backend_ = std::make_unique<ModbusBackend>(modbus_port);
        RCLCPP_INFO(this->get_logger(), "== STARTING MODBUS TCP ON PORT: %d ==", modbus_port);
    } else {
        backend_ = std::make_unique<OpcUaBackend>(opcua_url);
        RCLCPP_INFO(this->get_logger(), "== STARTING OPC UA TO URL: %s ==", opcua_url.c_str());
    }
    
    backend_->start();

    control_source_pub_ = this->create_publisher<std_msgs::msg::Int8>("control_source", 10);
    manual_cmd_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("cmd_vel_manual", 10);
    mode_pub_ = this->create_publisher<std_msgs::msg::Int8>("robot_mode", 10);
    plc_status_pub_ = this->create_publisher<std_msgs::msg::Bool>("plc_connection_ok", 10);
    telemetry_sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
        "telemetry_data", 10, std::bind(&PlcGatewayNode::telemetry_callback, this, std::placeholders::_1));
    
    follow_request_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "follow_mode_requested", 10, std::bind(&PlcGatewayNode::follow_request_callback, this, std::placeholders::_1));
    
    last_hb_time_ = this->now();
    timer_ = this->create_wall_timer(20ms, std::bind(&PlcGatewayNode::ros_publish_loop, this));
}

void PlcGatewayNode::follow_request_callback(const std_msgs::msg::Bool::SharedPtr msg) {
    is_follow_requested_ = msg->data;
}

void PlcGatewayNode::ros_publish_loop() {
    // 1. LẤY DỮ LIỆU & KIỂM TRA TRẠNG THÁI MẠNG (Transport Layer)
    PlcReadData read_data = backend_->read_data();
    bool is_network_ok = backend_->is_connected();

    // 2. KIỂM TRA HEARTBEAT STALENESS (Application Layer)
    if (read_data.heartbeat_rx != last_hb_val_) {
        last_hb_val_ = read_data.heartbeat_rx;
        last_hb_time_ = this->now();
    }
    bool is_plc_alive = (this->now() - last_hb_time_).seconds() < 2.0;
    
    // Cấp quyền dựa vào sự toàn vẹn của cả Mạng lẫn Logic
    bool is_plc_enabled = is_network_ok && (read_data.control_word & 0x10) != 0;

    // Publish trạng thái mạng PLC ra cho các Node khác (VDA5050 Node)
    auto plc_status_msg = std_msgs::msg::Bool();
    plc_status_msg.data = (is_network_ok && is_plc_alive);
    plc_status_pub_->publish(plc_status_msg);

    // 3. LUÔN DUY TRÌ GHI (ECHO & TELEMETRY) VỀ PLC ĐỀU ĐẶN
    {
        std::lock_guard<std::mutex> lock(write_mutex_);
        write_data_cache_.heartbeat_echo = read_data.heartbeat_rx;
        backend_->write_data(write_data_cache_);
    }

    // ====================================================================
    // 4. ARBITRATION: PHÂN XỬ QUYỀN ĐIỀU KHIỂN THEO MỨC ƯU TIÊN
    // ====================================================================
    int8_t active_control_source = 0; // Mặc định là 0 (App C# Local)

    if (is_plc_enabled && is_plc_alive) {
        active_control_source = 1; // Ưu tiên cao nhất: PLC điều khiển
    } 
    // YÊU CẦU AN TOÀN: Tính năng Follow chỉ được cấp khi mạng PLC vẫn còn SỐNG
    else if (is_follow_requested_ && is_network_ok && is_plc_alive) {
        active_control_source = 2; // Ưu tiên trung bình: Follow Person
    }

    // Publish trạng thái nguồn điều khiển hiện tại ra ROS (cho UDP Node và Follow Node)
    auto src_msg = std_msgs::msg::Int8();
    src_msg.data = active_control_source; 
    control_source_pub_->publish(src_msg);

    // Báo Log để Debug trên Terminal
    if (is_network_ok) {
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000, 
            "\n[PLC -> ROBOT] CtrlWord: %d | Mode: %d | HB: %d | Alive: %s\n"
            "   Targets -> X: %.2f | Y: %.2f | Theta: %.2f\n"
            "   Manual  -> V: %.2f | W: %.2f | wL: %.2f | wR: %.2f",
            read_data.control_word, read_data.mode, read_data.heartbeat_rx, 
            is_plc_alive ? "YES" : "NO",
            read_data.target_x, read_data.target_y, read_data.target_theta,
            read_data.manual_v, read_data.manual_w, read_data.manual_wl, read_data.manual_wr);
    }

    // ====================================================================
    // 5. CHẶN LỆNH LÁI TỪ PLC NẾU KHÔNG CÓ QUYỀN
    // ====================================================================
    if (active_control_source != 1) {
        if (!is_plc_alive && is_plc_enabled && is_network_ok) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                "PLC LOGIC DEAD! Yielding control.");
        }
        if (!is_network_ok) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                "NETWORK LOST! Yielding control.");
        }
        // Trả return ở đây để ngưng việc parse lệnh của PLC đẩy xuống Robot 
        // (để nhường chỗ cho App hoặc Follow Node tự đẩy lệnh của chúng)
        return; 
    }

    // ====================================================================
    // 6. NẾU QUYỀN THUỘC VỀ PLC: BÓC LỆNH & CLAMP AN TOÀN RỒI ĐẨY XUỐNG
    // ====================================================================
    uint8_t ros_mode = 0x01; 
    float set_x = 0.0, set_y = 0.0, set_th = 0.0;
    float set_v = 0.0, set_w = 0.0, set_wL = 0.0, set_wR = 0.0;

    switch (read_data.mode) {
        case 1: ros_mode = 0x02; set_wL = read_data.manual_wl; set_wR = read_data.manual_wr; break;
        case 2: ros_mode = 0x04; break;
        case 3: 
            ros_mode = 0x06; 
            set_x = read_data.target_x; set_y = read_data.target_y; 
            set_th = read_data.target_theta * (M_PI / 180.0);
            set_v = read_data.manual_v; set_w = read_data.manual_w; break;
        case 4: ros_mode = 0x05; break;
    }

    set_x = std::clamp(set_x, -100.0f, 100.0f);
    set_y = std::clamp(set_y, -100.0f, 100.0f);
    set_v = std::clamp(set_v, -2.0f, 2.0f);
    set_w = std::clamp(set_w, -3.0f, 3.0f);
    set_wL = std::clamp(set_wL, -12.0f, 12.0f);
    set_wR = std::clamp(set_wR, -12.0f, 12.0f);

    auto mode_msg = std_msgs::msg::Int8(); mode_msg.data = ros_mode;
    mode_pub_->publish(mode_msg);

    auto cmd_msg = std_msgs::msg::Float32MultiArray();
    cmd_msg.data = {set_x, set_y, set_th, set_v, set_w, set_wL, set_wR};
    manual_cmd_pub_->publish(cmd_msg);
}

void PlcGatewayNode::telemetry_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
    if (msg->data.size() < 14) return;
    std::lock_guard<std::mutex> lock(write_mutex_);
    
    write_data_cache_.current_x = msg->data[1];
    write_data_cache_.current_y = msg->data[3];
    write_data_cache_.current_theta = msg->data[5] * (180.0 / M_PI);
    write_data_cache_.current_v = msg->data[7];
    write_data_cache_.current_w = msg->data[9];
    write_data_cache_.current_wl = msg->data[11];
    write_data_cache_.current_wr = msg->data[13];

    write_data_cache_.status_word = 0x0001;
    if (std::abs(write_data_cache_.current_v) > 0.05f || std::abs(write_data_cache_.current_w) > 0.05f) {
        write_data_cache_.status_word |= 0x0002;
    }
    write_data_cache_.battery = 95;

    if (backend_->is_connected()) {
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000, 
            "\n[ROBOT -> PLC] Status: %d | Batt: %d%%\n"
            "   Current -> X: %.2f | Y: %.2f | Theta: %.2f",
            write_data_cache_.status_word, write_data_cache_.battery, 
            write_data_cache_.current_x, write_data_cache_.current_y, write_data_cache_.current_theta);
    }
}