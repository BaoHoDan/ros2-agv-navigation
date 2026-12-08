#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>

namespace
{

constexpr uint16_t kVideoMagic = 0x5654;
constexpr uint8_t kVideoVersion = 1;

constexpr uint8_t kTypeSubscribe = 1;
constexpr uint8_t kTypeKeepalive = 2;
constexpr uint8_t kTypeUnsubscribe = 3;
constexpr uint8_t kTypeFrame = 4;
constexpr uint8_t kTypeStatus = 5;
constexpr uint8_t kTypeError = 6;

constexpr uint8_t kErrWrongToken = 1;
constexpr uint8_t kErrFull = 2;

#pragma pack(push, 1)
struct VideoPacketHeader
{
  uint16_t magic;
  uint8_t version;
  uint8_t type;
  uint32_t frame_id;
  uint16_t chunk_idx;
  uint16_t chunk_count;
  uint32_t frame_size;
  uint32_t timestamp_ms;
  uint16_t header_crc;
};
#pragma pack(pop)

static_assert(sizeof(VideoPacketHeader) == 22, "VideoPacketHeader must be 22 bytes");

uint16_t crc16Modbus(const uint8_t * data, size_t len)
{
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]);
    for (int bit = 0; bit < 8; ++bit) {
      if (crc & 0x0001) {
        crc = static_cast<uint16_t>((crc >> 1) ^ 0xA001);
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

uint32_t monotonicTimestampMs()
{
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now).count();
  return static_cast<uint32_t>(static_cast<uint64_t>(ms) & 0xFFFFFFFFULL);
}

std::string jsonEscape(const std::string & in)
{
  std::string out;
  out.reserve(in.size() + 8);
  for (char c : in) {
    switch (c) {
      case '"':  out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (static_cast<unsigned char>(c) >= 0x20) {
          out += c;
        }
        break;
    }
  }
  return out;
}

std::string extractJsonStringField(const std::string & json, const std::string & key)
{
  const std::string pattern = "\"" + key + "\"";
  const size_t kpos = json.find(pattern);
  if (kpos == std::string::npos) {
    return "";
  }
  const size_t colon = json.find(':', kpos + pattern.size());
  if (colon == std::string::npos) {
    return "";
  }
  const size_t q1 = json.find('"', colon + 1);
  if (q1 == std::string::npos) {
    return "";
  }
  const size_t q2 = json.find('"', q1 + 1);
  if (q2 == std::string::npos) {
    return "";
  }
  return json.substr(q1 + 1, q2 - q1 - 1);
}

bool sameEndpoint(const sockaddr_in & a, const sockaddr_in & b)
{
  return a.sin_addr.s_addr == b.sin_addr.s_addr && a.sin_port == b.sin_port;
}

std::string endpointToString(const sockaddr_in & ep)
{
  char ip[INET_ADDRSTRLEN]{};
  inet_ntop(AF_INET, &ep.sin_addr, ip, sizeof(ip));
  return std::string(ip) + ":" + std::to_string(ntohs(ep.sin_port));
}

struct Subscriber
{
  sockaddr_in addr{};
  std::chrono::steady_clock::time_point last_seen{};
};

}  // namespace

class TagVideoStreamNode : public rclcpp::Node
{
public:
  TagVideoStreamNode()
  : Node("tag_video_stream")
  {
    declareAndLoadParameters();
    openSocketOrThrow();

    // Publisher /tag/stream_enable (transient_local)
    rclcpp::QoS enable_qos(rclcpp::KeepLast(1));
    enable_qos.transient_local().reliable();
    pub_stream_enable_ = this->create_publisher<std_msgs::msg::Bool>(
      "/tag/stream_enable", enable_qos);

    // Subscriber /tag/image/compressed (SensorDataQoS, depth 1)
    rclcpp::QoS img_qos = rclcpp::SensorDataQoS();
    img_qos.keep_last(1);
    sub_image_ = this->create_subscription<sensor_msgs::msg::CompressedImage>(
      "/tag/image/compressed",
      img_qos,
      std::bind(&TagVideoStreamNode::onImageMsg, this, std::placeholders::_1));

    // Subscriber /tag/detections (SensorDataQoS)
    sub_detections_ = this->create_subscription<vision_msgs::msg::Detection3DArray>(
      "/tag/detections",
      rclcpp::SensorDataQoS(),
      std::bind(&TagVideoStreamNode::onDetectionsMsg, this, std::placeholders::_1));

    // Subscriber /station/status (bỏ qua êm nếu chưa có publisher)
    sub_station_status_ = this->create_subscription<std_msgs::msg::String>(
      "/station/status",
      10,
      std::bind(&TagVideoStreamNode::onStationStatusMsg, this, std::placeholders::_1));

    // Khởi tạo trạng thái stream_enable = false
    publishStreamEnable(false);

    running_.store(true);
    recv_thread_ = std::thread(&TagVideoStreamNode::recvLoop, this);
    send_thread_ = std::thread(&TagVideoStreamNode::sendLoop, this);

    RCLCPP_INFO(
      this->get_logger(),
      "tag_video_stream san sang | UDP %s:%d | max_sub=%d | timeout=%.1fs | grace=%.1fs | "
      "fps_cap=%.1f | chunk=%dB | pacing=%dus | status=%.1fHz | auth=%s",
      bind_address_.c_str(), video_port_, max_subscribers_, subscriber_timeout_, grace_period_,
      stream_fps_cap_, chunk_payload_bytes_, pacing_us_, status_rate_hz_,
      auth_token_.empty() ? "off" : "on");
  }

  ~TagVideoStreamNode() override
  {
    stop();
  }

  void stop()
  {
    bool expected = true;
    if (!running_.compare_exchange_strong(expected, false)) {
      return;
    }

    send_cv_.notify_all();

    if (recv_thread_.joinable()) {
      recv_thread_.join();
    }
    if (send_thread_.joinable()) {
      send_thread_.join();
    }

    if (sock_fd_ >= 0) {
      ::close(sock_fd_);
      sock_fd_ = -1;
    }

    if (stream_enable_state_ && rclcpp::ok()) {
      publishStreamEnable(false);
    }
  }

private:
  void declareAndLoadParameters()
  {
    video_port_ = this->declare_parameter<int>("video_port", 5002);
    bind_address_ = this->declare_parameter<std::string>("bind_address", "0.0.0.0");
    max_subscribers_ = this->declare_parameter<int>("max_subscribers", 2);
    subscriber_timeout_ = this->declare_parameter<double>("subscriber_timeout", 3.0);
    stream_fps_cap_ = this->declare_parameter<double>("stream_fps_cap", 8.0);
    chunk_payload_bytes_ = this->declare_parameter<int>("chunk_payload_bytes", 1200);
    pacing_us_ = this->declare_parameter<int>("pacing_us", 200);
    status_rate_hz_ = this->declare_parameter<double>("status_rate_hz", 3.0);
    auth_token_ = this->declare_parameter<std::string>("auth_token", "");
    grace_period_ = this->declare_parameter<double>("grace_period", 2.0);
    no_signal_timeout_ = this->declare_parameter<double>("no_signal_timeout", 1.5);
    send_buffer_bytes_ = this->declare_parameter<int>("send_buffer_bytes", 262144);

    if (video_port_ == 5001) {
      throw std::runtime_error("video_port khong duoc dung cong 5001 (trung udp_node).");
    }
    max_subscribers_ = std::clamp(max_subscribers_, 1, 16);
    chunk_payload_bytes_ = std::clamp(chunk_payload_bytes_, 256, 1200);
    pacing_us_ = std::max(0, pacing_us_);
    stream_fps_cap_ = std::clamp(stream_fps_cap_, 0.5, 30.0);
    status_rate_hz_ = std::clamp(status_rate_hz_, 0.5, 10.0);
    if (auth_token_.size() > 16) {
      auth_token_.resize(16);
    }
  }

  void openSocketOrThrow()
  {
    sock_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (sock_fd_ < 0) {
      throw std::runtime_error(std::string("socket() that bai: ") + std::strerror(errno));
    }

    // KHONG dat SO_REUSEADDR de chay trung cong bao loi bind ngay
    if (send_buffer_bytes_ > 0) {
      int sndbuf = send_buffer_bytes_;
      if (::setsockopt(sock_fd_, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf)) < 0) {
        RCLCPP_WARN(
          this->get_logger(), "setsockopt(SO_SNDBUF=%d) that bai: %s",
          sndbuf, std::strerror(errno));
      }
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(video_port_));
    if (::inet_pton(AF_INET, bind_address_.c_str(), &addr.sin_addr) != 1) {
      ::close(sock_fd_);
      sock_fd_ = -1;
      throw std::runtime_error("bind_address khong hop le: " + bind_address_);
    }

    if (::bind(sock_fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
      const std::string err = std::strerror(errno);
      ::close(sock_fd_);
      sock_fd_ = -1;
      throw std::runtime_error(
        "bind() UDP " + bind_address_ + ":" + std::to_string(video_port_) +
        " that bai (co the da co instance khac dang chay): " + err);
    }
  }

  void publishStreamEnable(bool enable)
  {
    stream_enable_state_ = enable;
    if (!pub_stream_enable_ || !rclcpp::ok()) {
      return;
    }
    std_msgs::msg::Bool msg;
    msg.data = enable;
    pub_stream_enable_->publish(msg);
    RCLCPP_INFO(
      this->get_logger(),
      "/tag/stream_enable -> %s",
      enable ? "true" : "false");
  }

  void onImageMsg(const sensor_msgs::msg::CompressedImage::ConstSharedPtr msg)
  {
    {
      std::lock_guard<std::mutex> lock(frame_mutex_);
      latest_frame_ = msg;
      latest_frame_seq_++;
      last_frame_rx_time_ = std::chrono::steady_clock::now();
      has_frame_rx_ = true;
    }
    send_cv_.notify_one();
  }

  void onDetectionsMsg(const vision_msgs::msg::Detection3DArray::ConstSharedPtr msg)
  {
    int best_id = -1;
    double best_dist = 0.0;
    bool valid = false;

    if (!msg->detections.empty()) {
      const auto & det = msg->detections.front();
      try {
        best_id = std::stoi(det.id);
      } catch (...) {
        best_id = -1;
      }
      valid = true;
      bool found_dist = false;
      for (const auto & r : det.results) {
        if (r.hypothesis.class_id == "distance_m") {
          best_dist = r.hypothesis.score;
          found_dist = true;
          break;
        }
      }
      if (!found_dist && !det.results.empty()) {
        const auto & p = det.results.front().pose.pose.position;
        best_dist = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
      }
    }

    std::lock_guard<std::mutex> lock(status_mutex_);
    det_tag_id_ = best_id;
    det_distance_m_ = best_dist;
    det_valid_ = valid;
    last_det_time_ = std::chrono::steady_clock::now();
    has_det_rx_ = true;
  }

  void onStationStatusMsg(const std_msgs::msg::String::ConstSharedPtr msg)
  {
    std::string st = extractJsonStringField(msg->data, "state");
    std::string rs = extractJsonStringField(msg->data, "reason");
    if (st.empty()) {
      st = msg->data;
    }

    std::lock_guard<std::mutex> lock(status_mutex_);
    station_state_ = st;
    station_reason_ = rs;
  }

  void sendErrorPacket(const sockaddr_in & dst, uint8_t err_code)
  {
    uint8_t buf[sizeof(VideoPacketHeader) + 1];
    VideoPacketHeader hdr{};
    hdr.magic = kVideoMagic;
    hdr.version = kVideoVersion;
    hdr.type = kTypeError;
    hdr.frame_id = 0;
    hdr.chunk_idx = 0;
    hdr.chunk_count = 1;
    hdr.frame_size = 1;
    hdr.timestamp_ms = monotonicTimestampMs();
    hdr.header_crc = crc16Modbus(reinterpret_cast<const uint8_t *>(&hdr), 20);
    std::memcpy(buf, &hdr, sizeof(hdr));
    buf[sizeof(hdr)] = err_code;

    (void)::sendto(
      sock_fd_, buf, sizeof(buf), MSG_DONTWAIT,
      reinterpret_cast<const sockaddr *>(&dst), sizeof(dst));
  }

  void recvLoop()
  {
    std::vector<uint8_t> rx_buf(2048);

    while (running_.load()) {
      pollfd pfd{};
      pfd.fd = sock_fd_;
      pfd.events = POLLIN;
      const int rc = ::poll(&pfd, 1, 100);  // 100 ms timeout -> tat sach khong treo
      const auto now = std::chrono::steady_clock::now();

      if (rc > 0 && (pfd.revents & POLLIN)) {
        sockaddr_in src{};
        socklen_t src_len = sizeof(src);
        const ssize_t n = ::recvfrom(
          sock_fd_, rx_buf.data(), rx_buf.size(), MSG_DONTWAIT,
          reinterpret_cast<sockaddr *>(&src), &src_len);

        if (n >= static_cast<ssize_t>(sizeof(VideoPacketHeader))) {
          VideoPacketHeader hdr{};
          std::memcpy(&hdr, rx_buf.data(), sizeof(hdr));
          const uint16_t expected_crc = crc16Modbus(rx_buf.data(), 20);
          if (hdr.magic == kVideoMagic &&
            hdr.version == kVideoVersion &&
            hdr.header_crc == expected_crc)
          {
            const size_t payload_len = static_cast<size_t>(n) - sizeof(VideoPacketHeader);
            const uint8_t * payload = rx_buf.data() + sizeof(VideoPacketHeader);
            handleControlPacket(src, hdr.type, payload, payload_len, now);
          }
        }
      }

      pruneSubscribersAndUpdateEnable(now);
    }
  }

  void handleControlPacket(
    const sockaddr_in & src,
    uint8_t type,
    const uint8_t * payload,
    size_t payload_len,
    const std::chrono::steady_clock::time_point & now)
  {
    uint8_t error_to_send = 0;
    bool notify_sender = false;
    bool enable_now = false;

    {
      std::lock_guard<std::mutex> lock(sub_mutex_);
      auto it = std::find_if(
        subscribers_.begin(), subscribers_.end(),
        [&src](const Subscriber & s) { return sameEndpoint(s.addr, src); });

      if (type == kTypeSubscribe) {
        if (payload_len > 16) {
          return;  // goi sai do dai token -> bo qua
        }
        if (!auth_token_.empty()) {
          const std::string token(reinterpret_cast<const char *>(payload), payload_len);
          if (token != auth_token_) {
            error_to_send = kErrWrongToken;
          }
        }

        if (error_to_send == 0) {
          if (it != subscribers_.end()) {
            it->last_seen = now;
            notify_sender = true;
          } else if (static_cast<int>(subscribers_.size()) >= max_subscribers_) {
            error_to_send = kErrFull;
          } else {
            subscribers_.push_back(Subscriber{src, now});
            has_empty_since_ = false;
            notify_sender = true;
            if (!stream_enable_state_) {
              enable_now = true;
            }
            RCLCPP_INFO(
              this->get_logger(),
              "Subscriber dang ky: %s (tong=%zu/%d)",
              endpointToString(src).c_str(), subscribers_.size(), max_subscribers_);
          }
        }
      } else if (type == kTypeKeepalive) {
        if (it != subscribers_.end()) {
          it->last_seen = now;
        }
      } else if (type == kTypeUnsubscribe) {
        if (it != subscribers_.end()) {
          RCLCPP_INFO(
            this->get_logger(),
            "Subscriber huy dang ky: %s",
            endpointToString(src).c_str());
          subscribers_.erase(it);
          if (subscribers_.empty() && !has_empty_since_) {
            empty_since_ = now;
            has_empty_since_ = true;
          }
        }
      }
    }

    if (error_to_send != 0) {
      sendErrorPacket(src, error_to_send);
    }
    if (enable_now) {
      publishStreamEnable(true);
    }
    if (notify_sender) {
      send_cv_.notify_one();
    }
  }

  void pruneSubscribersAndUpdateEnable(const std::chrono::steady_clock::time_point & now)
  {
    bool disable_now = false;
    {
      std::lock_guard<std::mutex> lock(sub_mutex_);
      for (auto it = subscribers_.begin(); it != subscribers_.end(); ) {
        const double age_s = std::chrono::duration<double>(now - it->last_seen).count();
        if (age_s > subscriber_timeout_) {
          RCLCPP_INFO(
            this->get_logger(),
            "Subscriber het han (%.1fs): %s",
            age_s, endpointToString(it->addr).c_str());
          it = subscribers_.erase(it);
        } else {
          ++it;
        }
      }

      if (subscribers_.empty()) {
        if (!has_empty_since_) {
          empty_since_ = now;
          has_empty_since_ = true;
        } else if (stream_enable_state_) {
          const double empty_s = std::chrono::duration<double>(now - empty_since_).count();
          if (empty_s >= grace_period_) {
            disable_now = true;
          }
        }
      } else {
        has_empty_since_ = false;
      }
    }

    if (disable_now) {
      publishStreamEnable(false);
    }
  }

  std::vector<sockaddr_in> snapshotSubscribers()
  {
    std::lock_guard<std::mutex> lock(sub_mutex_);
    std::vector<sockaddr_in> out;
    out.reserve(subscribers_.size());
    for (const auto & s : subscribers_) {
      out.push_back(s.addr);
    }
    return out;
  }

  void sendStatusToAll(
    const std::vector<sockaddr_in> & dsts,
    double current_fps,
    bool no_signal)
  {
    int tag_id = -1;
    double dist_m = 0.0;
    bool valid = false;
    std::string state;
    std::string reason;

    {
      std::lock_guard<std::mutex> lock(status_mutex_);
      const auto now = std::chrono::steady_clock::now();
      const bool det_fresh = has_det_rx_ &&
        (std::chrono::duration<double>(now - last_det_time_).count() <= no_signal_timeout_);
      if (det_fresh) {
        tag_id = det_tag_id_;
        dist_m = det_distance_m_;
        valid = det_valid_;
      }
      state = station_state_;
      reason = station_reason_;
    }

    char json_buf[512];
    const int json_len = std::snprintf(
      json_buf, sizeof(json_buf),
      "{\"tag_id\":%d,\"distance_m\":%.3f,\"valid\":%s,\"state\":\"%s\","
      "\"reason\":\"%s\",\"fps\":%.1f,\"no_signal\":%s}",
      tag_id,
      dist_m,
      valid ? "true" : "false",
      jsonEscape(state).c_str(),
      jsonEscape(reason).c_str(),
      current_fps,
      no_signal ? "true" : "false");
    if (json_len <= 0) {
      return;
    }
    const size_t payload_len = std::min(
      static_cast<size_t>(json_len),
      static_cast<size_t>(chunk_payload_bytes_));

    std::vector<uint8_t> pkt(sizeof(VideoPacketHeader) + payload_len);
    VideoPacketHeader hdr{};
    hdr.magic = kVideoMagic;
    hdr.version = kVideoVersion;
    hdr.type = kTypeStatus;
    hdr.frame_id = 0;
    hdr.chunk_idx = 0;
    hdr.chunk_count = 1;
    hdr.frame_size = static_cast<uint32_t>(payload_len);
    hdr.timestamp_ms = monotonicTimestampMs();
    hdr.header_crc = crc16Modbus(reinterpret_cast<const uint8_t *>(&hdr), 20);

    std::memcpy(pkt.data(), &hdr, sizeof(hdr));
    std::memcpy(pkt.data() + sizeof(hdr), json_buf, payload_len);

    for (const auto & dst : dsts) {
      (void)::sendto(
        sock_fd_, pkt.data(), pkt.size(), MSG_DONTWAIT,
        reinterpret_cast<const sockaddr *>(&dst), sizeof(dst));
    }
  }

  void sendFrameToAll(
    const std::vector<sockaddr_in> & dsts,
    const sensor_msgs::msg::CompressedImage::ConstSharedPtr & frame,
    uint32_t frame_id)
  {
    const size_t frame_size = frame->data.size();
    if (frame_size == 0) {
      return;
    }

    const size_t max_payload = static_cast<size_t>(chunk_payload_bytes_);
    const size_t chunk_count_sz = (frame_size + max_payload - 1) / max_payload;
    if (chunk_count_sz > 65535) {
      return;
    }
    const uint16_t chunk_count = static_cast<uint16_t>(chunk_count_sz);
    const uint32_t ts_ms = monotonicTimestampMs();

    std::vector<uint8_t> pkt(sizeof(VideoPacketHeader) + max_payload);

    for (uint16_t idx = 0; idx < chunk_count && running_.load(); ++idx) {
      const size_t offset = static_cast<size_t>(idx) * max_payload;
      const size_t len = std::min(max_payload, frame_size - offset);

      VideoPacketHeader hdr{};
      hdr.magic = kVideoMagic;
      hdr.version = kVideoVersion;
      hdr.type = kTypeFrame;
      hdr.frame_id = frame_id;
      hdr.chunk_idx = idx;
      hdr.chunk_count = chunk_count;
      hdr.frame_size = static_cast<uint32_t>(frame_size);
      hdr.timestamp_ms = ts_ms;
      hdr.header_crc = crc16Modbus(reinterpret_cast<const uint8_t *>(&hdr), 20);

      std::memcpy(pkt.data(), &hdr, sizeof(hdr));
      std::memcpy(pkt.data() + sizeof(hdr), frame->data.data() + offset, len);

      const size_t pkt_len = sizeof(hdr) + len;
      for (const auto & dst : dsts) {
        (void)::sendto(
          sock_fd_, pkt.data(), pkt_len, MSG_DONTWAIT,
          reinterpret_cast<const sockaddr *>(&dst), sizeof(dst));
      }

      if (pacing_us_ > 0 && idx + 1 < chunk_count) {
        std::this_thread::sleep_for(std::chrono::microseconds(pacing_us_));
      }
    }
  }

  void sendLoop()
  {
    uint64_t last_sent_seq = 0;
    uint32_t frame_id = 0;
    auto last_frame_send_time = std::chrono::steady_clock::now() - std::chrono::seconds(10);
    auto last_status_send_time = std::chrono::steady_clock::now() - std::chrono::seconds(10);
    auto fps_window_start = std::chrono::steady_clock::now();
    int frames_sent_in_window = 0;
    double measured_fps = 0.0;

    const auto min_frame_interval = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / stream_fps_cap_));
    const auto status_interval = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / status_rate_hz_));

    while (running_.load()) {
      const auto dsts = snapshotSubscribers();
      if (dsts.empty()) {
        std::unique_lock<std::mutex> lock(frame_mutex_);
        send_cv_.wait_for(lock, std::chrono::milliseconds(100));
        continue;
      }

      const auto now = std::chrono::steady_clock::now();
      sensor_msgs::msg::CompressedImage::ConstSharedPtr frame_to_send;
      uint64_t seq_to_send = 0;
      bool no_signal = true;

      {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        if (has_frame_rx_) {
          const double age_s = std::chrono::duration<double>(now - last_frame_rx_time_).count();
          no_signal = (age_s > no_signal_timeout_);
        }
        if (latest_frame_ && latest_frame_seq_ != last_sent_seq &&
          (now - last_frame_send_time) >= min_frame_interval)
        {
          frame_to_send = latest_frame_;
          seq_to_send = latest_frame_seq_;
        }
      }

      // Gửi khung JPEG mới (không giữ bất kỳ khóa nào khi gửi)
      if (frame_to_send) {
        ++frame_id;
        sendFrameToAll(dsts, frame_to_send, frame_id);
        last_sent_seq = seq_to_send;
        last_frame_send_time = std::chrono::steady_clock::now();
        frames_sent_in_window++;
      }

      // Cập nhật FPS gửi mỗi 1 giây
      const auto now_after = std::chrono::steady_clock::now();
      const double win_s = std::chrono::duration<double>(now_after - fps_window_start).count();
      if (win_s >= 1.0) {
        measured_fps = static_cast<double>(frames_sent_in_window) / win_s;
        frames_sent_in_window = 0;
        fps_window_start = now_after;
      }

      // Gửi gói STATUS định kỳ
      if ((now_after - last_status_send_time) >= status_interval) {
        sendStatusToAll(dsts, measured_fps, no_signal);
        last_status_send_time = now_after;
      }

      // Chờ khung mới hoặc đến hạn STATUS (không vòng lặp bận)
      if (!frame_to_send) {
        std::unique_lock<std::mutex> lock(frame_mutex_);
        const auto wait_ms = std::chrono::milliseconds(20);
        send_cv_.wait_for(lock, wait_ms, [&]() {
          return !running_.load() || latest_frame_seq_ != last_sent_seq;
        });
      }
    }
  }

  // Parameters
  int video_port_{5002};
  std::string bind_address_{"0.0.0.0"};
  int max_subscribers_{2};
  double subscriber_timeout_{3.0};
  double stream_fps_cap_{8.0};
  int chunk_payload_bytes_{1200};
  int pacing_us_{200};
  double status_rate_hz_{3.0};
  std::string auth_token_;
  double grace_period_{2.0};
  double no_signal_timeout_{1.5};
  int send_buffer_bytes_{262144};

  // Socket & threads
  int sock_fd_{-1};
  std::atomic<bool> running_{false};
  std::thread recv_thread_;
  std::thread send_thread_;

  // Subscribers
  std::mutex sub_mutex_;
  std::vector<Subscriber> subscribers_;
  std::chrono::steady_clock::time_point empty_since_{};
  bool has_empty_since_{false};
  std::atomic<bool> stream_enable_state_{false};

  // Latest JPEG frame (zero-copy shared_ptr)
  std::mutex frame_mutex_;
  std::condition_variable send_cv_;
  sensor_msgs::msg::CompressedImage::ConstSharedPtr latest_frame_;
  uint64_t latest_frame_seq_{0};
  std::chrono::steady_clock::time_point last_frame_rx_time_{};
  bool has_frame_rx_{false};

  // Detection & station status
  std::mutex status_mutex_;
  int det_tag_id_{-1};
  double det_distance_m_{0.0};
  bool det_valid_{false};
  std::chrono::steady_clock::time_point last_det_time_{};
  bool has_det_rx_{false};
  std::string station_state_{"IDLE"};
  std::string station_reason_;

  // ROS 2 interfaces
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_stream_enable_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr sub_image_;
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr sub_detections_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_station_status_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<TagVideoStreamNode>();
    rclcpp::spin(node);
    node->stop();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("tag_video_stream"), "Thoat node: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
