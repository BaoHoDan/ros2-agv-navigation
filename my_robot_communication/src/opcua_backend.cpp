#include "my_robot_communication/opcua_backend.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

namespace NodeID {
    constexpr const char* CW = "\"Robot_Data\".\"Control_Word\"";
    constexpr const char* MODE = "\"Robot_Data\".\"Mode\"";
    constexpr const char* HB_RX = "\"Robot_Data\".\"Heartbeat_PLC\"";
    constexpr const char* T_X = "\"Robot_Data\".\"Target_X\"";
    constexpr const char* T_Y = "\"Robot_Data\".\"Target_Y\"";
    constexpr const char* T_TH = "\"Robot_Data\".\"Target_Theta\"";
    constexpr const char* M_V = "\"Robot_Data\".\"Manual_V\"";
    constexpr const char* M_W = "\"Robot_Data\".\"Manual_W\"";
    constexpr const char* M_WL = "\"Robot_Data\".\"Manual_WL\"";
    constexpr const char* M_WR = "\"Robot_Data\".\"Manual_WR\"";
    constexpr const char* SW = "\"Robot_Data\".\"Status_Word\"";
    constexpr const char* HB_TX = "\"Robot_Data\".\"Heartbeat_Echo\"";
    constexpr const char* C_X = "\"Robot_Data\".\"Current_X\"";
    constexpr const char* C_Y = "\"Robot_Data\".\"Current_Y\"";
    constexpr const char* C_TH = "\"Robot_Data\".\"Current_Theta\"";
    constexpr const char* C_V = "\"Robot_Data\".\"Current_V\"";
    constexpr const char* C_W = "\"Robot_Data\".\"Current_W\"";
    constexpr const char* C_WL = "\"Robot_Data\".\"Current_WL\"";
    constexpr const char* C_WR = "\"Robot_Data\".\"Current_WR\"";
    constexpr const char* BATT = "\"Robot_Data\".\"Battery\"";
}

OpcUaBackend::OpcUaBackend(std::string url) : url_(url), running_(false), connected_(false) {
    client_ = UA_Client_new();
    UA_ClientConfig_setDefault(UA_Client_getConfig(client_));
}

OpcUaBackend::~OpcUaBackend() {
    stop();
}

bool OpcUaBackend::start() {
    running_ = true;
    opc_thread_ = std::thread(&OpcUaBackend::loop, this);
    return true;
}

void OpcUaBackend::stop() {
    if (!running_) return; // Tránh gọi stop 2 lần
    running_ = false;
    if (opc_thread_.joinable()) opc_thread_.join();
    UA_Client_disconnect(client_);
    UA_Client_delete(client_);
}

bool OpcUaBackend::is_connected() {
    return connected_.load();
}

PlcReadData OpcUaBackend::read_data() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    // POINT 1 & 2 FIX: Luôn trả về cache, kệ xác connected_ là gì
    return read_cache_;
}

void OpcUaBackend::write_data(const PlcWriteData& data) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    write_cache_ = data;
}

float OpcUaBackend::r_f(const char* node, float f_val) {
    UA_Variant v; UA_Variant_init(&v);
    UA_NodeId nid = UA_NODEID_STRING(3, const_cast<char*>(node));
    float res = f_val;
    if (UA_Client_readValueAttribute(client_, nid, &v) == UA_STATUSCODE_GOOD && UA_Variant_hasScalarType(&v, &UA_TYPES[UA_TYPES_FLOAT])){
        res = *(UA_Float*)v.data;
    } 
    else {
        RCLCPP_ERROR(rclcpp::get_logger("OpcUa"), "LỖI ĐỌC NODE (Float): %s", node);
    }   
    UA_Variant_clear(&v); return res;
}

uint16_t OpcUaBackend::r_u(const char* node, uint16_t f_val) {
    UA_Variant v; UA_Variant_init(&v);
    UA_NodeId nid = UA_NODEID_STRING(3, const_cast<char*>(node));
    uint16_t res = f_val;
    if (UA_Client_readValueAttribute(client_, nid, &v) == UA_STATUSCODE_GOOD && UA_Variant_hasScalarType(&v, &UA_TYPES[UA_TYPES_UINT16])){
        res = *(UA_UInt16*)v.data;
    }
    else {
        RCLCPP_ERROR(rclcpp::get_logger("OpcUa"), "LỖI ĐỌC NODE (UInt16): %s", node);
    }    
    UA_Variant_clear(&v); return res;
}

void OpcUaBackend::w_f(const char* node, float val) {
    UA_Variant v; UA_Variant_init(&v); UA_Float uv = val;
    UA_Variant_setScalar(&v, &uv, &UA_TYPES[UA_TYPES_FLOAT]);
    UA_StatusCode retval = UA_Client_writeValueAttribute(client_, UA_NODEID_STRING(3, const_cast<char*>(node)), &v);
    
    if (retval != UA_STATUSCODE_GOOD) {
        RCLCPP_ERROR(rclcpp::get_logger("OpcUa"), "LỖI GHI NODE (Float): %s", node);
    }
}

void OpcUaBackend::w_u(const char* node, uint16_t val) {
    UA_Variant v; UA_Variant_init(&v); UA_UInt16 uv = val;
    UA_Variant_setScalar(&v, &uv, &UA_TYPES[UA_TYPES_UINT16]);
    UA_StatusCode retval = UA_Client_writeValueAttribute(client_, UA_NODEID_STRING(3, const_cast<char*>(node)), &v);
    
    if (retval != UA_STATUSCODE_GOOD) {
        RCLCPP_ERROR(rclcpp::get_logger("OpcUa"), "LỖI GHI NODE (UInt16): %s", node);
    }
}

void OpcUaBackend::loop() {
    while (running_) {
        UA_SecureChannelState cs; UA_SessionState ss; UA_StatusCode stat;
        UA_Client_getState(client_, &cs, &ss, &stat);

        if (ss != UA_SESSIONSTATE_ACTIVATED) {
            if (connected_) {
                RCLCPP_WARN(rclcpp::get_logger("OpcUa"), ">>> MẤT KẾT NỐI OPC UA! Đang thử lại... <<<");
            }
            connected_ = false;
            UA_Client_disconnect(client_);
            if (UA_Client_connect(client_, url_.c_str()) != UA_STATUSCODE_GOOD) {
                std::this_thread::sleep_for(1s); continue;
            }
            else {
                RCLCPP_INFO(rclcpp::get_logger("OpcUa"), ">>> KẾT NỐI PLC THÀNH CÔNG! <<<");
            }
        }
        connected_ = true;
        UA_Client_run_iterate(client_, 0);

        // Lấy cache đọc/ghi an toàn
        PlcReadData r_old; PlcWriteData w_curr;
        { std::lock_guard<std::mutex> lock(data_mutex_); r_old = read_cache_; w_curr = write_cache_; }

        // Đọc từ PLC (Sử dụng r_old làm fallback nếu timeout)
        PlcReadData r_new;
        r_new.control_word = r_u(NodeID::CW, r_old.control_word);
        r_new.mode         = r_u(NodeID::MODE, r_old.mode);
        r_new.heartbeat_rx = r_u(NodeID::HB_RX, r_old.heartbeat_rx);
        r_new.target_x     = r_f(NodeID::T_X, r_old.target_x);
        r_new.target_y     = r_f(NodeID::T_Y, r_old.target_y);
        r_new.target_theta = r_f(NodeID::T_TH, r_old.target_theta);
        r_new.manual_v     = r_f(NodeID::M_V, r_old.manual_v);
        r_new.manual_w     = r_f(NodeID::M_W, r_old.manual_w);
        r_new.manual_wl    = r_f(NodeID::M_WL, r_old.manual_wl);
        r_new.manual_wr    = r_f(NodeID::M_WR, r_old.manual_wr);

        { std::lock_guard<std::mutex> lock(data_mutex_); read_cache_ = r_new; }

        // Ghi xuống PLC
        w_u(NodeID::SW, w_curr.status_word);
        w_u(NodeID::BATT, w_curr.battery);
        w_u(NodeID::HB_TX, w_curr.heartbeat_echo);
        w_f(NodeID::C_X, w_curr.current_x);
        w_f(NodeID::C_Y, w_curr.current_y);
        w_f(NodeID::C_TH, w_curr.current_theta);
        w_f(NodeID::C_V, w_curr.current_v);
        w_f(NodeID::C_W, w_curr.current_w);
        w_f(NodeID::C_WL, w_curr.current_wl);
        w_f(NodeID::C_WR, w_curr.current_wr);

        std::this_thread::sleep_for(100ms);
    }
}