#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/int8.hpp"
#include <sys/socket.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <cstring>
#include <thread>
#include <vector>
#include <chrono>

using namespace std::chrono_literals;

#define STX 0xAA
#define ETX 0x55
#define UDP_PORT 5001          

// =========================================================================
// THAY ĐỔI CẤU TRÚC GÓI TIN (GỬI LÊN APP C#)
// =========================================================================
#pragma pack(push, 1)          
struct RobotFrameTX {
    uint8_t stx = STX;
    uint16_t seq = 0;          
    float data[14] = {0.0f};   
    uint8_t control_status = 0; // [MỚI] 0: App, 1: PLC, 2: Follow
    uint16_t crc = 0;          
    uint8_t etx = ETX;
};
#pragma pack(pop)

class UDPBridgeNode : public rclcpp::Node {
public:
    UDPBridgeNode() : Node("udp_bridge_node"), sock_fd_(-1), seq_count_(0), client_connected_(false) {
        
        manual_cmd_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("cmd_vel_manual", 10);
        mode_pub_ = this->create_publisher<std_msgs::msg::Int8>("robot_mode", 10);
        
        telemetry_sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            "telemetry_data", 10, std::bind(&UDPBridgeNode::telemetry_callback, this, std::placeholders::_1));

        // [MỚI] SUBSCRIBER LẮNG NGHE QUYỀN ĐIỀU KHIỂN TỪ MODBUS NODE
        control_source_sub_ = this->create_subscription<std_msgs::msg::Int8>(
            "control_source", 10, [this](const std_msgs::msg::Int8::SharedPtr msg) {
                this->current_control_source_ = msg->data; // 0 = LOCAL, 1 = PLC
            });

        ring_buffer_.resize(256);

        start_udp_server();
        udp_thread_ = std::thread(&UDPBridgeNode::receive_and_process_udp, this);
        
        RCLCPP_INFO(this->get_logger(), "UDP Bridge Node Started on Port %d", UDP_PORT);
    }

    ~UDPBridgeNode() {
        RCLCPP_INFO(this->get_logger(), "Shutting down UDP Node...");
        if (sock_fd_ >= 0) {
            shutdown(sock_fd_, SHUT_RDWR);
            close(sock_fd_);
        }
        if (udp_thread_.joinable()) udp_thread_.join();
    }

private:
    uint16_t calculate_crc16(const uint8_t* data, uint16_t length) {
        uint16_t crc = 0xFFFF;
        for (uint16_t i = 0; i < length; ++i) {
            crc ^= data[i];
            for (uint8_t j = 0; j < 8; ++j) {
                if (crc & 1) { crc >>= 1; crc ^= 0xA001; }
                else { crc >>= 1; }
            }
        }
        return crc;
    }

    void start_udp_server() {
        sock_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
        int opt = 1;
        setsockopt(sock_fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = INADDR_ANY;
        addr.sin_port = htons(UDP_PORT);

        if (bind(sock_fd_, (sockaddr*)&addr, sizeof(addr)) < 0) {
            RCLCPP_ERROR(this->get_logger(), "Bind UDP Socket thất bại!");
        }
    }

    void receive_and_process_udp() {
        uint8_t recv_buf[64];
        sockaddr_in temp_client_addr{};
        socklen_t addr_len = sizeof(temp_client_addr);

        while (rclcpp::ok()) {
            ssize_t n = recvfrom(sock_fd_, recv_buf, sizeof(recv_buf), 0, 
                                 (sockaddr*)&temp_client_addr, &addr_len);
            if (n <= 0) continue;

            // KỊCH BẢN 1: App C# yêu cầu gửi lại gói bị rớt
            if (n == 5 && recv_buf[0] == STX && recv_buf[1] == 0xFF && recv_buf[4] == ETX) {
                client_addr_ = temp_client_addr; 
                client_connected_ = true;

                uint16_t req_seq = recv_buf[2] | (recv_buf[3] << 8);
                RobotFrameTX missing_frame = ring_buffer_[req_seq % 256];
                if (missing_frame.seq == req_seq) {
                    sendto(sock_fd_, &missing_frame, sizeof(RobotFrameTX), 0, 
                           (sockaddr*)&client_addr_, sizeof(client_addr_));
                }
                continue;
            }

            // KỊCH BẢN 2: Nhận lệnh điều khiển từ App C#
            if (n == 35 && recv_buf[0] == STX && recv_buf[34] == ETX) {
                uint16_t received_crc = recv_buf[32] | (recv_buf[33] << 8);
                uint16_t calculated_crc = calculate_crc16(recv_buf, 32);
                if (received_crc != calculated_crc) continue; 

                client_addr_ = temp_client_addr;
                client_connected_ = true;

                // ====================================================================
                // ARBITRATION (PHÂN QUYỀN ĐIỀU KHIỂN)
                // ====================================================================
                if (current_control_source_ != 0) {
                    // Nếu quyền KHÔNG thuộc về App (PLC = 1 hoặc Follow = 2), BỎ QUA lệnh từ App.
                    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, 
                        "App command ignored! System is currently locked by another source (PLC/Follow).");
                    continue; 
                }

                // Nếu là LOCAL (App có quyền), giải mã và publish lệnh như bình thường
                uint8_t state_run = recv_buf[3];
                float set_x, set_y, set_theta, set_v, set_w, set_wL, set_wR;
                
                std::memcpy(&set_x,     &recv_buf[4],  4);
                std::memcpy(&set_y,     &recv_buf[8],  4);
                std::memcpy(&set_theta, &recv_buf[12], 4);
                std::memcpy(&set_v,     &recv_buf[16], 4);
                std::memcpy(&set_w,     &recv_buf[20], 4);
                std::memcpy(&set_wL,    &recv_buf[24], 4);
                std::memcpy(&set_wR,    &recv_buf[28], 4);

                auto mode_msg = std_msgs::msg::Int8();
                mode_msg.data = state_run; 
                mode_pub_->publish(mode_msg);

                auto cmd_msg = std_msgs::msg::Float32MultiArray();
                cmd_msg.data = {set_x, set_y, set_theta, set_v, set_w, set_wL, set_wR}; 
                manual_cmd_pub_->publish(cmd_msg);
            }
        }
    }

    void telemetry_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        if (!client_connected_) return;

        RobotFrameTX frame;
        frame.seq = seq_count_;

        // Đổ 14 data Float
        size_t copy_elements = std::min(static_cast<size_t>(14), msg->data.size());
        for (size_t i = 0; i < copy_elements; ++i) {
            frame.data[i] = msg->data[i];
        }

        // BÁO TRẠNG THÁI QUYỀN ĐIỀU KHIỂN VỀ CHO APP C# BIẾT
        frame.control_status = current_control_source_;

        // LƯU Ý MỚI: Độ dài tính CRC bây giờ là 60 byte (STX 1 + SEQ 2 + DATA 56 + STATUS 1)
        uint16_t crc = calculate_crc16(reinterpret_cast<uint8_t*>(&frame), 60);
        frame.crc = crc;

        ring_buffer_[seq_count_ % 256] = frame;

        sendto(sock_fd_, &frame, sizeof(RobotFrameTX), 0, (sockaddr*)&client_addr_, sizeof(client_addr_));
        seq_count_++;
    }

    int sock_fd_;
    sockaddr_in client_addr_;
    bool client_connected_;
    uint16_t seq_count_;
    uint8_t current_control_source_ = 0; // 0 = App C#, 1 = PLC
    
    std::vector<RobotFrameTX> ring_buffer_; 
    std::thread udp_thread_;
    
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr manual_cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr mode_pub_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr telemetry_sub_;
    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr control_source_sub_; // [MỚI]
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<UDPBridgeNode>());
    rclcpp::shutdown();
    return 0;
}