#ifndef SAFETY_MONITOR_NODE_HPP
#define SAFETY_MONITOR_NODE_HPP

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <mosquittopp.h>
#include <string>
#include <mutex>

class SafetyMonitorNode : public rclcpp::Node, public mosqpp::mosquittopp {
public:
    SafetyMonitorNode(const std::string& node_name = "safety_monitor_node");
    virtual ~SafetyMonitorNode();

private:
    // Cấu hình từ params.yaml
    std::string mqtt_ip_;
    int mqtt_port_;
    std::string mqtt_user_;
    std::string mqtt_pass_;
    std::string ca_cert_;
    std::string topic_;
    int timeout_ms_;

    // Trạng thái nội bộ
    rclcpp::Time last_msg_time_;
    bool is_currently_paused_;
    std::mutex state_mutex_;

    // ROS 2 Interfaces
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pause_pub_;
    rclcpp::TimerBase::SharedPtr watchdog_timer_;

    // Khai báo hàm nội bộ
    void load_parameters();
    void setup_mqtt();
    void evaluate_and_publish(bool request_pause);
    void check_timeout_callback();

    // Override các callback của mosquittopp
    void on_connect(int rc) override;
    void on_disconnect(int rc) override;
    void on_message(const struct mosquitto_message *message) override;
};

#endif // SAFETY_MONITOR_NODE_HPP