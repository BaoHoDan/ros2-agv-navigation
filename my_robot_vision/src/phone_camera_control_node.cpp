#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <cstdlib>
#include <thread>
#include <chrono>
#include <fstream>

class PhoneCameraControlNode : public rclcpp::Node
{
public:
    PhoneCameraControlNode() : Node("phone_camera_control_node")
    {
        take_photo_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "phone_camera/take_photo", std::bind(&PhoneCameraControlNode::take_photo_cb, this, std::placeholders::_1, std::placeholders::_2));
            
        start_video_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "phone_camera/start_video", std::bind(&PhoneCameraControlNode::start_video_cb, this, std::placeholders::_1, std::placeholders::_2));
            
        stop_video_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "phone_camera/stop_video", std::bind(&PhoneCameraControlNode::stop_video_cb, this, std::placeholders::_1, std::placeholders::_2));

        // Lệnh đổi camera giờ sẽ đóng vai trò như một nút lật (Toggle)
        switch_cam_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "phone_camera/switch_camera", std::bind(&PhoneCameraControlNode::switch_cam_cb, this, std::placeholders::_1, std::placeholders::_2));
        
        start_stream_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "phone_camera/start_stream", std::bind(&PhoneCameraControlNode::start_stream_cb, this, std::placeholders::_1, std::placeholders::_2));
    
        stop_stream_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "phone_camera/stop_stream", std::bind(&PhoneCameraControlNode::stop_stream_cb, this, std::placeholders::_1, std::placeholders::_2));

        RCLCPP_INFO(this->get_logger(), "Đã khởi động Node điều khiển (Phiên bản tối ưu cho Samsung).");
    }

private:
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr take_photo_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_video_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_video_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr switch_cam_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_stream_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_stream_srv_;

    void take_photo_cb(const std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        RCLCPP_INFO(this->get_logger(), "Đang ép mở chế độ CHỤP ẢNH...");
        std::system("adb shell am force-stop com.sec.android.app.camera");
        
        // Mở app (Mặc định sẽ nằm ở tab Photo)
        std::system("adb shell am start -a android.media.action.STILL_IMAGE_CAMERA");
        std::this_thread::sleep_for(std::chrono::milliseconds(2500));
        
        RCLCPP_INFO(this->get_logger(), "Bấm nút chụp!");
        std::system("adb shell input keyevent 24");
        
        response->success = true;
        response->message = "Đã chụp ảnh!";
    }

    void start_video_cb(const std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        RCLCPP_INFO(this->get_logger(), "Đang ép mở Camera...");
        std::system("adb shell am force-stop com.sec.android.app.camera");
        
        // Mở app (Mặc định nằm ở tab Photo)
        std::system("adb shell am start -a android.media.action.STILL_IMAGE_CAMERA");
        std::this_thread::sleep_for(std::chrono::milliseconds(2000));
        
        RCLCPP_INFO(this->get_logger(), "Vuốt ngang để chuyển sang chế độ QUAY PHIM...");
        // GIẢ LẬP VUỐT TỪ PHẢI SANG TRÁI (Tọa độ X từ 800 kéo về 200) 
        // Thao tác này sẽ gạt giao diện từ tab Photo sang tab Video.
        std::system("adb shell input swipe 800 500 200 500");
        
        // Đợi 1 giây cho hoạt ảnh trượt tab hoàn tất
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        
        RCLCPP_INFO(this->get_logger(), "Bắt đầu ghi hình...");
        // Lúc này đang ở tab Video, bấm nút tăng âm lượng sẽ là Record!
        std::system("adb shell input keyevent 24");
        
        response->success = true;
        response->message = "Đang quay phim...";
    }

    void stop_video_cb(const std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        RCLCPP_INFO(this->get_logger(), "Dừng ghi hình...");
        // Bấm nút tăng âm lượng lần nữa để kết thúc lưu file
        std::system("adb shell input keyevent 24");
        
        response->success = true;
        response->message = "Đã lưu video!";
    }

    // Samsung lật camera bằng thao tác vuốt màn hình
    void switch_cam_cb(const std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        RCLCPP_INFO(this->get_logger(), "Vuốt màn hình để lật Camera...");
        // Giả lập thao tác vuốt từ toạ độ (400, 600) lên (400, 200). 
        // Lệnh này hoạt động tốt cả khi máy để ngang hay dọc.
        std::system("adb shell input swipe 400 600 400 200");
        
        response->success = true;
        response->message = "Đã lật Camera (Trước/Sau)!";
    }

    void start_stream_cb(const std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        RCLCPP_INFO(this->get_logger(), "Đang khởi động luồng Stream Video (Direct Camera)...");
        
        // 1. Dọn dẹp sạch sẽ các tiến trình cũ
        std::system("pkill -9 -f scrcpy 2>/dev/null"); 
        std::system("pkill -9 -f ffmpeg 2>/dev/null");
        std::system("adb shell pkill -f scrcpy 2>/dev/null"); 
        
        std::this_thread::sleep_for(std::chrono::seconds(1));
        
        // 2. Khởi động ADB Server
        std::system("adb start-server >/dev/null 2>&1");
        
        // KHÔNG CẦN GỌI LỆNH MỞ APP CAMERA Ở ĐÂY NỮA

        std::ifstream ip_file("/tmp/pc_ip.txt");
        std::string pc_ip;
        
        if (ip_file >> pc_ip) {
            RCLCPP_INFO(this->get_logger(), "Đã lấy được IP C#: %s. Bắt đầu bắn UDP...", pc_ip.c_str());
            
            // 3. SỬ DỤNG TÍNH NĂNG DIRECT CAMERA CỦA SCRCPY 3.3
            std::string cmd = "export SNAP_LAUNCHER_NOTICE_ENABLED=false; "
                            "/snap/bin/scrcpy --video-source=camera --camera-facing=back --camera-size=1280x720 "
                            "--no-audio --video-codec=h264 -b 2M --max-fps 30 "
                            "--no-clipboard --no-control --record=- --record-format=mkv "
                            "2>scrcpy.log | ffmpeg -y -probesize 32 -analyzeduration 0 -fflags nobuffer "
                            "-flags low_delay -f matroska -i - -vcodec copy -f mpegts -fflags nobuffer "
                            "-flush_packets 1 udp://" + pc_ip + ":5002?pkt_size=1316 >ffmpeg.log 2>&1 &";

            std::system(cmd.c_str());
            
            response->success = true;
            response->message = "Stream opened to UDP: " + pc_ip;
        } else {
            RCLCPP_ERROR(this->get_logger(), "Chưa có kết nối từ App C#!");
            response->success = false;
            response->message = "Lỗi: Không tìm thấy IP C#";
        }
    }

    void stop_stream_cb(const std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        RCLCPP_INFO(this->get_logger(), "Dừng luồng Stream Video...");
        std::system("killall scrcpy ffmpeg 2>/dev/null");
        response->success = true;
        response->message = "Stream stopped";
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PhoneCameraControlNode>());
    rclcpp::shutdown();
    return 0;
}