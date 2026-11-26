#include <chrono>
#include <functional>
#include <memory>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cstring>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_msgs/msg/int8.hpp"

using namespace std::chrono_literals;

// Định nghĩa cấu trúc Frame khớp với STM32
// Tổng: 1 + 1 + 4 + 4 + 2 + 2 + 2 + 1 = 17 byte
#pragma pack(push, 1)
struct RobotFrame {
    uint8_t stx;
    uint8_t id;
    float speed_l;
    float speed_r;
    int16_t pulse_l;
    int16_t pulse_r;
    uint16_t crc;
    uint8_t etx;
};
#pragma pack(pop)

#pragma pack(push, 1)
struct ControlFrame {
    uint8_t stx;
    uint8_t id;
    float set_vel_l;
    float set_vel_r;
    uint16_t crc;
    uint8_t etx;
};
#pragma pack(pop)

class UARTNode : public rclcpp::Node {
public:
    UARTNode() : Node("uart_node") {
        // Cấu hình cổng Serial (Giữ nguyên hoặc đổi /dev/ttyS0 tùy board)
        serial_port_ = open("/dev/ttyAMA0", O_RDWR | O_NOCTTY);
        if (serial_port_ < 0) {
            RCLCPP_ERROR(this->get_logger(), "Không thể mở cổng Serial!");
            return;
        }

        configure_serial();

        sub_cmd_vel = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            "cmd_vel", 10, std::bind(&UARTNode::cmd_vel_callback, this, std::placeholders::_1));

        // 2. Subscriber nhận lệnh ID (Stop/Run) - có thể dùng Int8
        sub_control_id = this->create_subscription<std_msgs::msg::Int8>(
            "robot_control_id", 10, [this](const std_msgs::msg::Int8::SharedPtr msg) {
                this->current_id_ = msg->data;
            });

        current_id_ = 0x01; // Mặc định là Stop khi mới bật node

        // Publisher cho vận tốc (rad/s) và số xung
        pub_speeds = this->create_publisher<std_msgs::msg::Float32MultiArray>("motor_speeds", 10);
        pub_pulses = this->create_publisher<std_msgs::msg::Int32MultiArray>("motor_pulses", 10);
        
        // Timer 10ms (100Hz) là đủ để hốt data từ STM32 (gửi mỗi 20ms)
        read_timer_ = this->create_wall_timer(10ms, std::bind(&UARTNode::uart_loop, this));
        
        RCLCPP_INFO(this->get_logger(), "UART Node Optimized - Ready.");
    }

private:
    void configure_serial() 
    {
        struct termios tty;
        if(tcgetattr(serial_port_, &tty) != 0) {
            RCLCPP_ERROR(this->get_logger(), "Không thể lấy cấu hình serial hiện tại");
            return;
        }

        cfsetospeed(&tty, B115200);
        cfsetispeed(&tty, B115200);

        // 1. Cấu hình CFLAG (Phần cứng)
        tty.c_cflag &= ~CSIZE;           // Xóa kích thước data cũ trước
        tty.c_cflag |= CS8;              // Gán kích thước chuẩn: 8-bit data
        tty.c_cflag &= ~PARENB;          // Không dùng Parity (N)
        tty.c_cflag &= ~CSTOPB;          // 1 Stop bit (1)
        tty.c_cflag |= (CLOCAL | CREAD); // Bỏ qua tín hiệu modem, bật bộ nhận

        // 2. Cấu hình LFLAG (Chế độ Local / Raw)
        tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG); // Tắt Canonical, tắt Echo

        // 3. Cấu hình IFLAG (Đầu vào)
        tty.c_iflag &= ~(IXON | IXOFF | IXANY); // Tắt Software Flow Control (XON/XOFF)
        tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL); // Tắt mọi xử lý ký tự đặc biệt

        // 4. Cấu hình OFLAG (Đầu ra)
        tty.c_oflag &= ~OPOST; // Chế độ Raw Output (Không thêm \r trước \n)

        // 5. Cấu hình thời gian đọc (Non-blocking)
        tty.c_cc[VMIN] = 0;
        tty.c_cc[VTIME] = 0;

        // Áp dụng cấu hình ngay lập tức
        tcsetattr(serial_port_, TCSANOW, &tty);
        tcflush(serial_port_, TCIOFLUSH); // Dọn dẹp buffer rác cũ

        fcntl(serial_port_, F_SETFL, 0);
    }

    void cmd_vel_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) 
    {
        if (msg->data.size() >= 3) 
        {
            uint8_t id_from_msg = static_cast<uint8_t>(msg->data[0]);
            float v_l = msg->data[1];
            float v_r = msg->data[2];
            //RCLCPP_INFO(this->get_logger(), "Sending to STM32: V_L=%.2f, V_R=%.2f, ID=0x%02X", v_l, v_r, id_from_msg);
            send_control_frame(v_l, v_r, id_from_msg);
        }
        else if (msg->data.size() == 2)
        {
            send_control_frame(msg->data[0], msg->data[1], current_id_);
        }
    }

    void send_control_frame(float speed1, float speed2, uint8_t id) 
    {
        ControlFrame frame; // Tạo instance của struct

        // 1. Gán dữ liệu trực tiếp (Cực kỳ trực quan)
        frame.stx = 0xAA;
        frame.id = id;
        frame.set_vel_l = speed1;
        frame.set_vel_r = speed2;
        frame.etx = 0x55;

        // 2. Tính toán CRC
        // Dữ liệu cần tính CRC bắt đầu từ byte ID đến hết set_vel_r
        // Độ dài = sizeof(ControlFrame) - STX(1) - CRC(2) - ETX(1) = 13 - 4 = 9 byte
        uint8_t* data_ptr = reinterpret_cast<uint8_t*>(&frame.id);
        frame.crc = CRC16_Calculate(data_ptr, 9);

        // 3. Gửi toàn bộ struct qua UART
        // sizeof(ControlFrame) đảm bảo luôn là 13 byte nhờ pragma pack(1)
        ssize_t n = write(serial_port_, &frame, sizeof(ControlFrame));
    
        if (n < (ssize_t)sizeof(ControlFrame)) 
        {
            RCLCPP_ERROR(this->get_logger(), "UART gửi thiếu byte: %ld/%ld", n, sizeof(ControlFrame));
        }

        // 4. Debug (Optional)
        // Nếu muốn in HEX để kiểm tra, bạn có thể ép kiểu sang uint8_t*
        //uint8_t* raw = reinterpret_cast<uint8_t*>(&frame);
        //RCLCPP_INFO(this->get_logger(), "Gửi (Struct): %02X %02X ... %02X", raw[0], raw[1], raw[12]);
    }

    // --- Máy trạng thái xử lý byte ---
    void process_byte(uint8_t byte) {
        switch (state_) {
            case WAIT_STX:
                if (byte == 0xAA) {
                    buffer_[0] = byte;
                    index_ = 1;
                    state_ = RECEIVING;
                }
                break;

            case RECEIVING:
                buffer_[index_++] = byte;
                if (index_ >= 17) {
                    verify_and_publish();
                    state_ = WAIT_STX;
                    index_ = 0;
                }
                break;
        }
    }

    void verify_and_publish() {
        RobotFrame* frame = reinterpret_cast<RobotFrame*>(buffer_);

        // 1. Kiểm tra ETX
        if (frame->etx != 0x55) return;

        // 2. Kiểm tra CRC (Tính toán từ byte ID đến hết Pulse_R)
        uint16_t calc_crc = CRC16_Calculate(&buffer_[1], 13);
        if (calc_crc != frame->crc) {
            RCLCPP_WARN(this->get_logger(), "CRC Mismatch!");
            return;
        }

        // 3. IN DỮ LIỆU RA MÀN HÌNH ĐỂ XEM
        // RCLCPP_INFO(this->get_logger(), 
        //     "--- NHẬN TỪ STM32 ---");
        // RCLCPP_INFO(this->get_logger(), 
        //     "Speed: L=%.2f, R=%.2f | Pulse: L=%d, R=%d", 
        //     frame->speed_l, frame->speed_r, (int)frame->pulse_l, (int)frame->pulse_r);

        // 3. Publish vận tốc
        auto speed_msg = std_msgs::msg::Float32MultiArray();
        speed_msg.data = {frame->speed_l, frame->speed_r, static_cast<float>(frame->pulse_l), static_cast<float>(frame->pulse_r)};
        pub_speeds->publish(speed_msg);

        // 4. Publish số xung
        auto pulse_msg = std_msgs::msg::Int32MultiArray();
        pulse_msg.data = {static_cast<int32_t>(frame->pulse_l), static_cast<int32_t>(frame->pulse_r)};
        pub_pulses->publish(pulse_msg);
    }

    void uart_loop() {
        uint8_t temp_buf[128];
        ssize_t n = read(serial_port_, temp_buf, sizeof(temp_buf));
        if (n > 0) {
            for (ssize_t i = 0; i < n; ++i) {
                process_byte(temp_buf[i]);
            }
        }
    }

    // --- CRC16 ---
    unsigned short CRC16_Calculate(const unsigned char* data, size_t length)
    {
        unsigned short crc = 0xFFFF;
        for (size_t i = 0; i < length; ++i)
        {
            crc ^= data[i];
            for (char j = 8; j != 0; --j)
            {
                if ((crc & 0x0001) != 0)
                {
                    crc >>= 1;
                    crc ^= 0xA001;
                }
                else
                    crc = (crc >> 1);
            }
        }
        return crc;
    }

    enum State { WAIT_STX, RECEIVING };
    State state_ = WAIT_STX;
    uint8_t buffer_[32];
    int index_ = 0;
    int serial_port_;
    uint8_t current_id_;

    rclcpp::TimerBase::SharedPtr read_timer_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pub_speeds;
    rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr pub_pulses;
    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr sub_control_id;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr sub_cmd_vel;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<UARTNode>());
    rclcpp::shutdown();
    return 0;
}