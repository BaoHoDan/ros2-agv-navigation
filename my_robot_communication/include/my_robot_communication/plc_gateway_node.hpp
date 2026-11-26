#pragma once
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/int8.hpp"
#include "my_robot_communication/i_plc_backend.hpp"
#include <memory>
#include <mutex>

class PlcGatewayNode : public rclcpp::Node {
public:
    PlcGatewayNode();

private:
    std::unique_ptr<IPlcBackend> backend_;
    PlcWriteData write_data_cache_;
    std::mutex write_mutex_;
    
    uint16_t last_hb_val_ = 0;
    rclcpp::Time last_hb_time_;

    bool is_follow_requested_ = false;

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr control_source_pub_, mode_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr manual_cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr plc_status_pub_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr telemetry_sub_;

     rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr follow_request_sub_;

    void ros_publish_loop();
    void telemetry_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg);

    void follow_request_callback(const std_msgs::msg::Bool::SharedPtr msg);
};