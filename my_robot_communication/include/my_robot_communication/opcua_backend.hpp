#pragma once
#include "my_robot_communication/i_plc_backend.hpp"
#include <open62541/client_config_default.h>
#include <open62541/client_highlevel.h>
#include <string>
#include <atomic>
#include <thread>
#include <mutex>

class OpcUaBackend : public IPlcBackend {
public:
    OpcUaBackend(std::string url);
    ~OpcUaBackend() override;

    bool start() override;
    void stop() override;
    bool is_connected() override;
    
    PlcReadData read_data() override;
    void write_data(const PlcWriteData& data) override;

private:
    std::string url_;
    UA_Client* client_;
    std::atomic<bool> running_, connected_;
    std::thread opc_thread_;
    std::mutex data_mutex_;
    PlcReadData read_cache_;
    PlcWriteData write_cache_;

    float r_f(const char* node, float f_val);
    uint16_t r_u(const char* node, uint16_t f_val);
    void w_f(const char* node, float val);
    void w_u(const char* node, uint16_t val);
    void loop();
};