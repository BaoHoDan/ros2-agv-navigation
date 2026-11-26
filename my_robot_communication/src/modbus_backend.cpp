#include "my_robot_communication/modbus_backend.hpp"
#include "rclcpp/rclcpp.hpp" // Để dùng logger
#include <sys/socket.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <cstring>

ModbusBackend::ModbusBackend(int port) : port_(port), server_sock_(-1), running_(false) {
    holding_regs_.resize(30, 0);
    input_regs_.resize(30, 0);
    input_regs_[0] = 1; // Default Ready
}

// POINT 4 FIX: Dọn dẹp luồng an toàn khi Node bị hủy
ModbusBackend::~ModbusBackend() {
    stop();
}

bool ModbusBackend::start() {
    running_ = true;
    server_sock_ = socket(AF_INET, SOCK_STREAM, 0);
    int opt = 1;
    setsockopt(server_sock_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(port_);

    if (bind(server_sock_, (sockaddr*)&addr, sizeof(addr)) < 0) return false;
    listen(server_sock_, 1);
    
    tcp_thread_ = std::thread(&ModbusBackend::tcp_listen_loop, this);
    return true;
}

void ModbusBackend::stop() {
    if (!running_) return; // Tránh gọi stop 2 lần
    running_ = false;
    int sock = client_sock_.load();
    if (sock >= 0) { shutdown(sock, SHUT_RDWR); close(sock); }
    if (server_sock_ >= 0) { shutdown(server_sock_, SHUT_RDWR); close(server_sock_); }
    if (tcp_thread_.joinable()) tcp_thread_.join();
}

bool ModbusBackend::is_connected() {
    return client_sock_.load() >= 0;
}

PlcReadData ModbusBackend::read_data() {
    std::lock_guard<std::mutex> lock(regs_mutex_);
    PlcReadData out;
    
    // POINT 1 & 2 FIX: Luôn trả về cache cuối cùng, không tự ý trả rỗng hay reset
    out.control_word = holding_regs_[0];
    out.mode         = holding_regs_[1];
    out.heartbeat_rx = holding_regs_[16];
    out.target_x     = regs_to_float(holding_regs_[2], holding_regs_[3]);
    out.target_y     = regs_to_float(holding_regs_[4], holding_regs_[5]);
    out.target_theta = regs_to_float(holding_regs_[6], holding_regs_[7]);
    out.manual_v     = regs_to_float(holding_regs_[8], holding_regs_[9]);
    out.manual_w     = regs_to_float(holding_regs_[10], holding_regs_[11]);
    out.manual_wl    = regs_to_float(holding_regs_[12], holding_regs_[13]);
    out.manual_wr    = regs_to_float(holding_regs_[14], holding_regs_[15]);
    return out;
}

void ModbusBackend::write_data(const PlcWriteData& data) {
    std::lock_guard<std::mutex> lock(regs_mutex_);
    input_regs_[0] = data.status_word;
    input_regs_[15] = data.battery;
    input_regs_[16] = data.heartbeat_echo;
    float_to_regs(data.current_x, input_regs_[1], input_regs_[2]);
    float_to_regs(data.current_y, input_regs_[3], input_regs_[4]);
    float_to_regs(data.current_theta, input_regs_[5], input_regs_[6]);
    float_to_regs(data.current_v, input_regs_[7], input_regs_[8]);
    float_to_regs(data.current_w, input_regs_[9], input_regs_[10]);
    float_to_regs(data.current_wl, input_regs_[11], input_regs_[12]);
    float_to_regs(data.current_wr, input_regs_[13], input_regs_[14]);
}

void ModbusBackend::float_to_regs(float value, uint16_t &hw, uint16_t &lw) {
    uint32_t i; std::memcpy(&i, &value, sizeof(float));
    hw = (i >> 16) & 0xFFFF; lw = i & 0xFFFF;
}
float ModbusBackend::regs_to_float(uint16_t hw, uint16_t lw) {
    uint32_t i = (static_cast<uint32_t>(hw) << 16) | lw;
    float v; std::memcpy(&v, &i, sizeof(float)); return v;
}

void ModbusBackend::tcp_listen_loop() {
    while (running_) {
        sockaddr_in client_addr{};
        socklen_t len = sizeof(client_addr);
        int new_sock = accept(server_sock_, (sockaddr*)&client_addr, &len);
        if (new_sock < 0) continue;

        struct timeval tv{2, 0};
        setsockopt(new_sock, SOL_SOCKET, SO_RCVTIMEO, (const char*)&tv, sizeof(tv));
        int keepalive = 1;
        setsockopt(new_sock, SOL_SOCKET, SO_KEEPALIVE, &keepalive, sizeof(keepalive));

        client_sock_.store(new_sock);

        RCLCPP_INFO(rclcpp::get_logger("Modbus"), ">>> PLC CONNECTED (IP: %s) <<<", inet_ntoa(client_addr.sin_addr));
        
        uint8_t rx_buffer[256];
        while (running_) {
            ssize_t n = recv(client_sock_.load(), rx_buffer, sizeof(rx_buffer), 0);
            if (n <= 0) {
                RCLCPP_WARN(rclcpp::get_logger("Modbus"), ">>> CONNECTION LOST OR TIMEOUT! <<<");
                close(client_sock_.load());
                client_sock_.store(-1);
                break;
            }
            if (n >= 8) process_request(rx_buffer, n);
        }
    }
}

void ModbusBackend::process_request(uint8_t* req, ssize_t len) {
    uint16_t trans_id = (req[0] << 8) | req[1];
    uint8_t uid = req[6], fc = req[7];
    std::lock_guard<std::mutex> lock(regs_mutex_);
    
    if (fc == 0x03 || fc == 0x04) {
        uint16_t start = (req[8] << 8) | req[9];
        uint16_t count = (req[10] << 8) | req[11];
        uint8_t payload[256]; payload[0] = count * 2;
        auto& regs = (fc == 0x03) ? holding_regs_ : input_regs_;
        for (int i = 0; i < count; i++) {
            payload[1 + i*2] = (regs[start+i] >> 8) & 0xFF;
            payload[2 + i*2] = regs[start+i] & 0xFF;
        }
        send_res(trans_id, uid, fc, payload, count * 2 + 1);
    }
    else if (fc == 0x10) {
        uint16_t start = (req[8] << 8) | req[9];
        uint16_t count = (req[10] << 8) | req[11];
        for (int i = 0; i < count; i++) 
            holding_regs_[start+i] = (req[13 + i*2] << 8) | req[14 + i*2];
        send_res(trans_id, uid, fc, &req[8], 4);
    }
}

void ModbusBackend::send_res(uint16_t tid, uint8_t uid, uint8_t fc, uint8_t* payload, uint16_t plen) {
    int sock = client_sock_.load();
    if (sock < 0) return;
    uint8_t res[256];
    uint16_t tlen = 1 + 1 + plen; 
    res[0] = tid >> 8; res[1] = tid & 0xFF;
    res[2] = 0; res[3] = 0;
    res[4] = tlen >> 8; res[5] = tlen & 0xFF; 
    res[6] = uid; res[7] = fc;
    std::memcpy(&res[8], payload, plen);
    send(sock, res, 6 + tlen, 0); 
}