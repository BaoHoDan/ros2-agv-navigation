#include "rclcpp/rclcpp.hpp"
#include "my_robot_communication/plc_gateway_node.hpp"
#include <memory>

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PlcGatewayNode>());
    rclcpp::shutdown();
    return 0;
}