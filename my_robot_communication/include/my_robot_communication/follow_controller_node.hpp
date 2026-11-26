#ifndef MY_ROBOT_COMMUNICATION_FOLLOW_CONTROLLER_NODE_HPP
#define MY_ROBOT_COMMUNICATION_FOLLOW_CONTROLLER_NODE_HPP

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/int8.hpp"
#include "std_msgs/msg/bool.hpp"
#include <mosquittopp.h>
#include <nlohmann/json.hpp>
#include <mutex>
#include <string>
#include <algorithm> // Cho std::clamp

using json = nlohmann::json;

class FollowControllerNode : public rclcpp::Node, public mosqpp::mosquittopp {
public:
    FollowControllerNode();
    ~FollowControllerNode();

private:
    // --- Override MQTT Callbacks ---
    void on_connect(int rc) override;
    void on_disconnect(int rc) override;
    void on_message(const struct mosquitto_message *message) override;

    // --- ROS 2 Callbacks & Timer ---
    void control_source_callback(const std_msgs::msg::Int8::SharedPtr msg);
    void plc_status_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void control_loop();

    // --- Publishers / Subscribers (Bước 3, 4) ---
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr manual_cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr mode_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr follow_request_pub_;
    
    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr control_source_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr plc_status_sub_;
    
    rclcpp::TimerBase::SharedPtr timer_;

    // --- Thông số MQTT ---
    std::string mqtt_broker_ip_;
    int mqtt_broker_port_;
    std::string mqtt_sub_topic_;
    std::string mqtt_username_;
    std::string mqtt_password_;
    std::string mqtt_ca_cert_path_;
    
    // --- Parameters Điều khiển & Cơ khí (Bước 5) ---
    float v_max_;
    float w_max_;
    float k_bearing_;
    float k_distance_;
    float safe_distance_min_;
    float desired_distance_;
    int data_timeout_ms_;
    float R_; 
    float L_; 

    // --- Data Caches ---
    std::mutex data_mutex_;
    bool person_detected_ = false;
    float distance_ = 0.0f;
    float bearing_ = 0.0f;
    std::string last_data_timestamp_;
    
    int8_t current_control_source_ = 0;   
    bool plc_connection_ok_ = true;
    rclcpp::Time last_received_time_;     
};

#endif // MY_ROBOT_COMMUNICATION_FOLLOW_CONTROLLER_NODE_HPP