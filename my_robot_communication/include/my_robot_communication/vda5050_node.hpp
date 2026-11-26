#ifndef MY_ROBOT_COMMUNICATION_VDA5050_NODE_HPP
#define MY_ROBOT_COMMUNICATION_VDA5050_NODE_HPP

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/int8.hpp"
#include "std_msgs/msg/bool.hpp"
#include <mosquittopp.h>
#include <nlohmann/json.hpp>
#include <mutex>
#include <string>

using json = nlohmann::json;

class Vda5050Node : public rclcpp::Node, public mosqpp::mosquittopp {
public:
    Vda5050Node();
    ~Vda5050Node();

private:
    // --- Override MQTT Callbacks ---
    void on_connect(int rc) override;
    void on_disconnect(int rc) override;

    // --- LWT (Last Will and Testament) ---
    std::string build_lwt_payload();

    // --- 1. ROS 2 Callbacks ---
    void telemetry_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg);
    void robot_mode_callback(const std_msgs::msg::Int8::SharedPtr msg);
    void control_source_callback(const std_msgs::msg::Int8::SharedPtr msg);
    void plc_status_callback(const std_msgs::msg::Bool::SharedPtr msg);

    // --- 2. Timer Loop ---
    void state_publish_loop();

    // --- 3. Trình tạo JSON độc lập ---
    std::string build_state_payload();
    std::string build_connection_payload(const std::string& status = "ONLINE");
    std::string build_factsheet_payload();

    // --- Helper tạo chuỗi ISO8601 Timestamp (Bắt buộc trong VDA5050) ---
    std::string get_iso8601_timestamp();

    // --- 4. Thành phần ROS 2 ---
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr telemetry_sub_;
    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr mode_sub_;
    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr control_source_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr plc_status_sub_;
    rclcpp::TimerBase::SharedPtr state_timer_;

    // --- 5. Data Cache & Thread Safety ---
    std::mutex data_mutex_;
    
    float current_x_ = 0.0f;
    float current_y_ = 0.0f;
    float current_theta_ = 0.0f;
    float current_v_ = 0.0f;
    float current_w_ = 0.0f;
    float current_wl_ = 0.0f; 
    float current_wr_ = 0.0f;
    int8_t robot_mode_ = 0;
    int8_t control_source_ = 0;
    float battery_charge_ = 95.0f; //Fake batterry

    bool has_received_telemetry_ = false; 
    bool plc_connection_ok_ = true;

    float max_v_ = 2.0f;
    float min_v_ = -2.0f;

    // --- 6. VDA5050 Header Counters ---
    uint32_t state_msg_id_ = 0;
    uint32_t connection_msg_id_ = 0;
    uint32_t factsheet_msg_id_ = 0;

    // --- 7. Cấu hình định danh AGV ---
    std::string manufacturer_;
    std::string serial_number_;
    std::string version_;
    
    std::string mqtt_broker_ip_;
    int mqtt_broker_port_;
    std::string mqtt_username_;
    std::string mqtt_password_;
    std::string mqtt_ca_cert_path_;
    int state_publish_period_ms_;
};

#endif // MY_ROBOT_COMMUNICATION_VDA5050_NODE_HPP