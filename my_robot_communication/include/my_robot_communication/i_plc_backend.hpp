#pragma once
#include "my_robot_communication/plc_data_types.hpp"

class IPlcBackend {
public:
    virtual ~IPlcBackend() = default;
    
    virtual bool start() = 0;
    virtual void stop() = 0;
    virtual bool is_connected() = 0;
    
    virtual PlcReadData read_data() = 0;
    virtual void write_data(const PlcWriteData& data) = 0;
};