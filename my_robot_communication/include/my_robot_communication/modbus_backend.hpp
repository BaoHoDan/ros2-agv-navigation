#pragma once
#include "my_robot_communication/i_plc_backend.hpp"
#include <atomic>
#include <thread>
#include <mutex>
#include <vector>

class ModbusBackend : public IPlcBackend {
public:
    ModbusBackend(int port);
    ~ModbusBackend() override;

    bool start() override;
    void stop() override;
    bool is_connected() override;
    
    PlcReadData read_data() override;
    void write_data(const PlcWriteData& data) override;

private:
    int port_, server_sock_;
    std::atomic<int> client_sock_{-1};
    std::atomic<bool> running_;
    std::thread tcp_thread_;
    std::mutex regs_mutex_;
    std::vector<uint16_t> holding_regs_, input_regs_;

    void float_to_regs(float value, uint16_t &hw, uint16_t &lw);
    float regs_to_float(uint16_t hw, uint16_t lw);
    void tcp_listen_loop();
    void process_request(uint8_t* req, ssize_t len);
    void send_res(uint16_t tid, uint8_t uid, uint8_t fc, uint8_t* payload, uint16_t plen);
};