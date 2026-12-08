#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/bool.hpp>
#include <vision_msgs/msg/detection3_d.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>
#include <vision_msgs/msg/object_hypothesis_with_pose.hpp>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <yaml-cpp/yaml.h>

#if __has_include(<apriltag/apriltag.h>)
  #include <apriltag/apriltag.h>
  #include <apriltag/tag36h11.h>
#else
  #include <apriltag.h>
  #include <tag36h11.h>
#endif

namespace
{

struct TagMapEntry
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double yaw{0.0};
};

struct ValidCandidate
{
  int id{-1};
  double reproj_px{0.0};
  double decision_margin{0.0};
  double distance_m{0.0};
  tf2::Transform T_base_tag;
  double sigma_x{0.0};
  double sigma_y{0.0};
  double sigma_theta_rad{0.0};
};

void buildRotatedCalib180(
  const cv::Mat & K,
  const cv::Mat & D,
  int width,
  int height,
  cv::Mat & K_180,
  cv::Mat & D_180)
{
  K.convertTo(K_180, CV_64F);
  K_180.at<double>(0, 2) = (static_cast<double>(width) - 1.0) - K_180.at<double>(0, 2);
  K_180.at<double>(1, 2) = (static_cast<double>(height) - 1.0) - K_180.at<double>(1, 2);

  D.convertTo(D_180, CV_64F);
  cv::Mat flat = D_180.reshape(1, 1);
  if (flat.cols >= 4) {
    flat.at<double>(0, 2) = -flat.at<double>(0, 2);
    flat.at<double>(0, 3) = -flat.at<double>(0, 3);
  }
}

void computeDynamicSigmas(
  double distance_m,
  double reproj_px,
  double & sigma_x,
  double & sigma_y,
  double & sigma_theta_rad)
{
  const double d = std::max(distance_m, 0.1);
  const double e = std::max(reproj_px, 0.0);
  sigma_y = 0.002 + 0.008 * d + 0.004 * e;
  sigma_x = 1.5 * sigma_y;
  sigma_theta_rad = (0.2 + 0.3 * d + 0.4 * e) * (M_PI / 180.0);
}

geometry_msgs::msg::Pose tf2ToPoseMsg(const tf2::Transform & T)
{
  geometry_msgs::msg::Pose p;
  p.position.x = T.getOrigin().x();
  p.position.y = T.getOrigin().y();
  p.position.z = T.getOrigin().z();
  tf2::Quaternion q = T.getRotation();
  q.normalize();
  p.orientation.x = q.x();
  p.orientation.y = q.y();
  p.orientation.z = q.z();
  p.orientation.w = q.w();
  return p;
}

vision_msgs::msg::ObjectHypothesisWithPose makeMetricEntry(
  const std::string & name,
  double value)
{
  vision_msgs::msg::ObjectHypothesisWithPose h;
  h.hypothesis.class_id = name;
  h.hypothesis.score = value;
  h.pose.pose.orientation.w = 1.0;
  return h;
}

}  // namespace

class TagDetectorNode : public rclcpp::Node
{
public:
  TagDetectorNode()
  : Node("tag_detector_node")
  {
    declareAndLoadParameters();
    loadCalibration();
    loadTagsMap();
    initDetector();
    openCameraOrThrow();

    // Precompute obj_points (x phải, y lên, z hướng ra khỏi tường về phía người nhìn)
    const float h = static_cast<float>(tag_size_m_ * 0.5);
    obj_points_ = {
      cv::Point3f(-h,  h, 0.0f),  // top-left
      cv::Point3f( h,  h, 0.0f),  // top-right
      cv::Point3f( h, -h, 0.0f),  // bottom-right
      cv::Point3f(-h, -h, 0.0f)   // bottom-left
    };

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Publishers
    pub_detections_ = this->create_publisher<vision_msgs::msg::Detection3DArray>(
      "/tag/detections", rclcpp::SensorDataQoS());
    pub_robot_pose_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/tag/robot_pose", 10);
    if (publish_debug_image_) {
      pub_debug_image_ = this->create_publisher<sensor_msgs::msg::Image>(
        "/tag/debug_image", rclcpp::SensorDataQoS());
    }

    // [v1.4 AGV] Ảnh xem trước nhỏ, nén JPEG, tốc độ thấp để xem trên RViz qua Wi-Fi (ảnh gốc 1280x720 thô
    // ~2.7 MB/khung, Wi-Fi không chở nổi). Chỉ đọc camera / nén khi có người xem (RViz đang subscribe).
    if (preview_enable_) {
      pub_preview_ = this->create_publisher<sensor_msgs::msg::CompressedImage>(
        "/tag/preview/compressed", rclcpp::SensorDataQoS());
      const auto preview_period = std::chrono::duration<double>(1.0 / std::clamp(preview_rate_hz_, 0.5, 15.0));
      preview_timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(preview_period),
        std::bind(&TagDetectorNode::onPreviewTimer, this));
    }
    // [v1.4 AGV] TF base_link -> tag_<id> cho tag hợp lệ (RViz hiện trục tag ở đúng chỗ trên bản đồ)
    if (publish_tag_tf_) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    // Subscriber /tag/enable với QoS transient_local
    rclcpp::QoS enable_qos(rclcpp::KeepLast(1));
    enable_qos.transient_local().reliable();
    sub_enable_ = this->create_subscription<std_msgs::msg::Bool>(
      "/tag/enable",
      enable_qos,
      std::bind(&TagDetectorNode::onEnableMsg, this, std::placeholders::_1));

    // [T3A] Stream ảnh chú thích / xem trước cho tag_video_stream (chỉ vẽ & nén khi stream_enable=true)
    rclcpp::QoS stream_qos = rclcpp::SensorDataQoS();
    stream_qos.keep_last(1);
    pub_stream_image_ = this->create_publisher<sensor_msgs::msg::CompressedImage>(
      "/tag/image/compressed", stream_qos);
    sub_stream_enable_ = this->create_subscription<std_msgs::msg::Bool>(
      "/tag/stream_enable",
      enable_qos,
      std::bind(&TagDetectorNode::onStreamEnableMsg, this, std::placeholders::_1));
    const auto stream_preview_period = std::chrono::duration<double>(
      1.0 / std::clamp(preview_fps_, 0.5, 15.0));
    stream_preview_timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(stream_preview_period),
      std::bind(&TagDetectorNode::onStreamPreviewTimer, this));

    // Timer xử lý ảnh
    const double rate_hz = std::max(detect_rate_hz_, 1.0);
    const auto detect_period = std::chrono::duration<double>(1.0 / rate_hz);
    detect_timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(detect_period),
      std::bind(&TagDetectorNode::onDetectTimer, this));

    // Timer thống kê hiệu năng mỗi 1 giây
    stats_timer_ = this->create_wall_timer(
      std::chrono::seconds(1),
      std::bind(&TagDetectorNode::onStatsTimer, this));

    RCLCPP_INFO(
      this->get_logger(),
      "tag_detector_node (C++) san sang | Cam %d (%dx%d, rot180=%s) | tag36h11 %.3fm | "
      "enable=%s | debug_img=%s | rate=%.1fHz | decimate=%.2f threads=%d | preview=%s (%.1fHz x%.2f) | tag_tf=%s",
      camera_id_, width_, height_, rotate_180_ ? "true" : "false", tag_size_m_,
      enabled_ ? "true" : "false", publish_debug_image_ ? "true" : "false",
      rate_hz, quad_decimate_, nthreads_, preview_enable_ ? "true" : "false", preview_rate_hz_, preview_scale_,
      publish_tag_tf_ ? "true" : "false");
  }

  ~TagDetectorNode() override
  {
    if (cap_.isOpened()) {
      cap_.release();
    }
    if (td_ != nullptr) {
      apriltag_detector_destroy(td_);
      td_ = nullptr;
    }
    if (tf_ != nullptr) {
      tag36h11_destroy(tf_);
      tf_ = nullptr;
    }
  }

private:
  void declareAndLoadParameters()
  {
    camera_id_ = this->declare_parameter<int>("camera_id", 0);
    width_ = this->declare_parameter<int>("width", 1280);
    height_ = this->declare_parameter<int>("height", 720);
    fps_ = this->declare_parameter<int>("fps", 30);
    rotate_180_ = this->declare_parameter<bool>("rotate_180", true);
    no_mjpg_ = this->declare_parameter<bool>("no_mjpg", false);

    calib_file_ = this->declare_parameter<std::string>("calib_file", "");
    tags_file_ = this->declare_parameter<std::string>("tags_file", "");

    tag_size_m_ = this->declare_parameter<double>("tag_size_m", 0.15);
    auto allowed_vec = this->declare_parameter<std::vector<int64_t>>(
      "allowed_ids", std::vector<int64_t>{1, 2, 3});
    allowed_ids_.clear();
    for (int64_t id : allowed_vec) {
      allowed_ids_.insert(static_cast<int>(id));
    }

    detect_rate_hz_ = this->declare_parameter<double>("detect_rate_hz", 15.0);
    quad_decimate_ = this->declare_parameter<double>("quad_decimate", 1.0);
    nthreads_ = this->declare_parameter<int>("nthreads", 2);
    refine_edges_ = this->declare_parameter<bool>("refine_edges", true);
    decode_sharpening_ = this->declare_parameter<double>("decode_sharpening", 0.25);

    max_hamming_ = this->declare_parameter<int>("max_hamming", 0);
    min_decision_margin_ = this->declare_parameter<double>("min_decision_margin", 25.0);
    max_reproj_px_ = this->declare_parameter<double>("max_reproj_px", 5.0);
    max_distance_m_ = this->declare_parameter<double>("max_distance_m", 2.5);
    max_tilt_deg_ = this->declare_parameter<double>("max_tilt_deg", 60.0);

    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");
    camera_link_frame_ = this->declare_parameter<std::string>("camera_link_frame", "camera_link");
    camera_optical_frame_ = this->declare_parameter<std::string>(
      "camera_optical_frame", "camera_optical_frame");
    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");

    enabled_ = this->declare_parameter<bool>("enabled_on_start", false);
    publish_debug_image_ = this->declare_parameter<bool>("publish_debug_image", false);

    // [v1.4 AGV] xem trên RViz (mặc định TẮT: không đổi hành vi cũ)
    preview_enable_ = this->declare_parameter<bool>("preview_enable", false);
    preview_rate_hz_ = this->declare_parameter<double>("preview_rate_hz", 5.0);
    preview_scale_ = this->declare_parameter<double>("preview_scale", 0.5);          // 1280x720 -> 640x360
    preview_jpeg_quality_ = this->declare_parameter<int>("preview_jpeg_quality", 60);
    publish_tag_tf_ = this->declare_parameter<bool>("publish_tag_tf", false);

    // [T3A] Tham số stream ảnh chú thích / xem trước (/tag/image/compressed)
    stream_fps_ = this->declare_parameter<double>("stream_fps", 8.0);
    stream_width_ = this->declare_parameter<int>("stream_width", 640);
    jpeg_quality_ = this->declare_parameter<int>("jpeg_quality", 60);
    preview_fps_ = this->declare_parameter<double>("preview_fps", 3.0);
  }

  std::string resolveConfigPath(const std::string & param_path, const std::string & default_filename)
  {
    if (!param_path.empty()) {
      return param_path;
    }
    const std::string share_dir = ament_index_cpp::get_package_share_directory("my_robot_vision");
    return share_dir + "/config/" + default_filename;
  }

  void loadCalibration()
  {
    const std::string path = resolveConfigPath(calib_file_, "camera_calibration.yaml");
    YAML::Node root;
    try {
      root = YAML::LoadFile(path);
    } catch (const std::exception & e) {
      RCLCPP_FATAL(this->get_logger(), "Khong mo duoc calib_file '%s': %s", path.c_str(), e.what());
      throw;
    }

    if (!root["image_width"] || !root["image_height"] ||
      !root["camera_matrix"] || !root["distortion_coefficients"])
    {
      RCLCPP_FATAL(this->get_logger(), "File calib '%s' thieu truong bat buoc.", path.c_str());
      throw std::runtime_error("Invalid camera_calibration.yaml");
    }

    calib_width_ = root["image_width"].as<int>();
    calib_height_ = root["image_height"].as<int>();

    if (calib_width_ != width_ || calib_height_ != height_) {
      RCLCPP_FATAL(
        this->get_logger(),
        "FAIL-FAST: Do phan giai tham so (%dx%d) KHONG KHOP file calib '%s' (%dx%d)!",
        width_, height_, path.c_str(), calib_width_, calib_height_);
      throw std::runtime_error("Resolution mismatch between parameters and calibration file");
    }

    auto k_data = root["camera_matrix"]["data"].as<std::vector<double>>();
    auto d_data = root["distortion_coefficients"]["data"].as<std::vector<double>>();
    if (k_data.size() != 9 || d_data.empty()) {
      RCLCPP_FATAL(this->get_logger(), "Kich thuoc camera_matrix/distortion_coefficients khong hop le.");
      throw std::runtime_error("Invalid calibration matrix dimensions");
    }

    camera_matrix_ = cv::Mat(3, 3, CV_64F, k_data.data()).clone();
    dist_coeffs_ = cv::Mat(1, static_cast<int>(d_data.size()), CV_64F, d_data.data()).clone();

    buildRotatedCalib180(camera_matrix_, dist_coeffs_, calib_width_, calib_height_, cam_mtx_180_, dist_180_);

    active_K_ = rotate_180_ ? cam_mtx_180_ : camera_matrix_;
    active_D_ = rotate_180_ ? dist_180_ : dist_coeffs_;

    RCLCPP_INFO(
      this->get_logger(),
      "Da tai calib '%s' (%dx%d) | fx=%.1f fy=%.1f cx=%.1f cy=%.1f",
      path.c_str(), calib_width_, calib_height_,
      active_K_.at<double>(0, 0), active_K_.at<double>(1, 1),
      active_K_.at<double>(0, 2), active_K_.at<double>(1, 2));
  }

  void loadTagsMap()
  {
    const std::string path = resolveConfigPath(tags_file_, "tags.yaml");
    YAML::Node root;
    try {
      root = YAML::LoadFile(path);
    } catch (const std::exception & e) {
      RCLCPP_WARN(
        this->get_logger(),
        "Khong tai duoc tags_file '%s' (%s) -> se khong publish /tag/robot_pose.",
        path.c_str(), e.what());
      return;
    }

    if (!root["tags"] || !root["tags"].IsMap()) {
      RCLCPP_WARN(this->get_logger(), "File '%s' khong co muc 'tags:'.", path.c_str());
      return;
    }

    tags_map_.clear();
    for (const auto & it : root["tags"]) {
      const int id = it.first.as<int>();
      const YAML::Node & n = it.second;
      TagMapEntry entry;
      entry.x = n["x"].as<double>();
      entry.y = n["y"].as<double>();
      entry.z = n["z"].as<double>();
      entry.yaw = n["yaw"].as<double>();
      tags_map_[id] = entry;
    }
    RCLCPP_INFO(this->get_logger(), "Da tai %zu tag tu '%s'.", tags_map_.size(), path.c_str());
  }

  void initDetector()
  {
    tf_ = tag36h11_create();
    td_ = apriltag_detector_create();
    apriltag_detector_add_family(td_, tf_);
    td_->quad_decimate = static_cast<float>(quad_decimate_);
    td_->nthreads = nthreads_;
    td_->refine_edges = refine_edges_ ? 1 : 0;
    td_->decode_sharpening = decode_sharpening_;
  }

  bool tryOpenAndRead(int backend, bool use_mjpg, cv::Mat & test_frame)
  {
    if (backend >= 0) {
      cap_.open(camera_id_, backend);
    } else {
      cap_.open(camera_id_);
    }
    if (!cap_.isOpened()) {
      cap_.release();
      return false;
    }

    if (use_mjpg) {
      cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
    }
    cap_.set(cv::CAP_PROP_FRAME_WIDTH, width_);
    cap_.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
    cap_.set(cv::CAP_PROP_FPS, fps_);
    if (use_mjpg) {
      cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);
    }

    cv::Mat frame;
    if (cap_.read(frame) && !frame.empty()) {
      test_frame = frame;
      return true;
    }
    cap_.release();
    return false;
  }

  void openCameraOrThrow()
  {
    struct Attempt
    {
      int backend;
      bool use_mjpg;
      const char * label;
    };

    std::vector<Attempt> attempts;
    if (!no_mjpg_) {
      attempts.push_back({cv::CAP_V4L2, true, "MJPG + V4L2"});
    }
    attempts.push_back({cv::CAP_V4L2, false, "V4L2 mac dinh (khong ep MJPG)"});
    attempts.push_back({-1, false, "CAP_ANY mac dinh"});

    cv::Mat test_frame;
    bool opened = false;
    for (const auto & a : attempts) {
      RCLCPP_INFO(this->get_logger(), "Dang thu mo Camera ID %d (%s)...", camera_id_, a.label);
      if (tryOpenAndRead(a.backend, a.use_mjpg, test_frame)) {
        RCLCPP_INFO(
          this->get_logger(),
          "Mo Camera ID %d thanh cong (%s) -> frame thuc te %dx%d",
          camera_id_, a.label, test_frame.cols, test_frame.rows);
        opened = true;
        break;
      }
    }

    if (!opened) {
      RCLCPP_FATAL(this->get_logger(), "Khong the mo hoac doc frame tu Camera ID %d!", camera_id_);
      throw std::runtime_error("Failed to open camera");
    }

    if (test_frame.cols != calib_width_ || test_frame.rows != calib_height_) {
      cap_.release();
      RCLCPP_FATAL(
        this->get_logger(),
        "FAIL-FAST: Do phan giai camera thuc te (%dx%d) KHONG KHOP file calib (%dx%d)!",
        test_frame.cols, test_frame.rows, calib_width_, calib_height_);
      throw std::runtime_error("Camera actual resolution does not match calibration resolution");
    }
  }

  void onEnableMsg(const std_msgs::msg::Bool::SharedPtr msg)
  {
    const bool new_state = msg->data;
    if (new_state == enabled_) {
      return;
    }
    enabled_ = new_state;
    if (enabled_) {
      flush_frames_on_enable_ = true;
      RCLCPP_INFO(this->get_logger(), "/tag/enable -> BAT (bat dau detect AprilTag).");
    } else {
      RCLCPP_INFO(this->get_logger(), "/tag/enable -> TAT (dung detect, giai phong CPU).");
    }
  }

  void onStreamEnableMsg(const std_msgs::msg::Bool::SharedPtr msg)
  {
    const bool new_state = msg->data;
    if (new_state == stream_enabled_) {
      return;
    }
    stream_enabled_ = new_state;
    if (stream_enabled_) {
      has_last_stream_pub_ = false;
      RCLCPP_INFO(
        this->get_logger(),
        "/tag/stream_enable -> BAT (stream_fps=%.1f, width=%d, q=%d, preview_fps=%.1f).",
        stream_fps_, stream_width_, jpeg_quality_, preview_fps_);
    } else {
      RCLCPP_INFO(this->get_logger(), "/tag/stream_enable -> TAT (dung ve/nen JPEG).");
    }
  }

  void onStatsTimer()
  {
    const double avg_ms = (frames_in_window_ > 0)
      ? (sum_proc_ms_in_window_ / static_cast<double>(frames_in_window_))
      : 0.0;
    RCLCPP_INFO(
      this->get_logger(),
      "[Perf 1s] enabled=%s | FPS=%.1f | proc_tb=%.2f ms | khung_hop_le=%d/%d",
      enabled_ ? "true" : "false",
      static_cast<double>(frames_in_window_),
      avg_ms,
      valid_frames_in_window_,
      frames_in_window_);

    frames_in_window_ = 0;
    valid_frames_in_window_ = 0;
    sum_proc_ms_in_window_ = 0.0;
  }

  void onDetectTimer()
  {
    if (!enabled_) {
      return;
    }

    if (!cap_.isOpened()) {
      RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Camera da dong.");
      return;
    }

    if (flush_frames_on_enable_) {
      for (int k = 0; k < 3; ++k) {
        cap_.grab();
      }
      flush_frames_on_enable_ = false;
    }

    cv::Mat frame;
    if (!cap_.read(frame) || frame.empty()) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Khong doc duoc frame tu camera.");
      return;
    }

    const rclcpp::Time stamp = this->now();
    const auto t_start = std::chrono::steady_clock::now();

    if (frame.cols != calib_width_ || frame.rows != calib_height_) {
      RCLCPP_FATAL(
        this->get_logger(),
        "FAIL-FAST: Frame thay doi do phan giai (%dx%d != %dx%d)!",
        frame.cols, frame.rows, calib_width_, calib_height_);
      rclcpp::shutdown();
      return;
    }

    if (rotate_180_) {
      cv::rotate(frame, frame, cv::ROTATE_180);
    }

    cv::cvtColor(frame, gray_, cv::COLOR_BGR2GRAY);
    if (!gray_.isContinuous()) {
      gray_ = gray_.clone();
    }

    // Zero-copy wrapper cho apriltag C API
    image_u8_t im{gray_.cols, gray_.rows, static_cast<int32_t>(gray_.step), gray_.data};
    zarray_t * detections = apriltag_detector_detect(td_, &im);
    const int n_raw = zarray_size(detections);

    // Tra cuu static TF base_link -> camera_optical_frame
    tf2::Transform T_base_opt;
    bool has_tf = false;
    try {
      const auto tf_msg = tf_buffer_->lookupTransform(
        base_frame_, camera_optical_frame_, tf2::TimePointZero);
      tf2::fromMsg(tf_msg.transform, T_base_opt);
      has_tf = true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Chua co TF '%s' -> '%s': %s",
        base_frame_.c_str(), camera_optical_frame_.c_str(), ex.what());
    }

    vision_msgs::msg::Detection3DArray det_array_msg;
    det_array_msg.header.stamp = stamp;
    det_array_msg.header.frame_id = base_frame_;

    // [T3A] Chỉ vẽ & nén khi có yêu cầu stream và đã đủ chu kỳ stream_fps_
    bool need_stream_frame = false;
    const auto now_steady = std::chrono::steady_clock::now();
    if (stream_enabled_ && pub_stream_image_) {
      const double min_period_s = 1.0 / std::clamp(stream_fps_, 0.5, 30.0);
      if (!has_last_stream_pub_ ||
        std::chrono::duration<double>(now_steady - last_stream_pub_time_).count() >= min_period_s)
      {
        need_stream_frame = true;
      }
    }

    // Vẽ trực tiếp lên frame (gray_ đã chuyển ở trên, không cần clone thừa)
    cv::Mat & debug_vis = frame;
    const bool annotate = publish_debug_image_ || preview_enable_ || need_stream_frame;

    bool has_best = false;
    ValidCandidate best_cand;

    for (int i = 0; i < n_raw; ++i) {
      apriltag_detection_t * det = nullptr;
      zarray_get(detections, i, &det);
      if (det == nullptr) {
        continue;
      }

      const int tag_id = det->id;
      const int hamming = det->hamming;
      const double margin = static_cast<double>(det->decision_margin);

      // Dao thu tu goc nhu benchmark_markers.py: [p[3], p[2], p[1], p[0]]
      // tuong ung [top-left, top-right, bottom-right, bottom-left] trong obj_points_
      std::vector<cv::Point2f> img_points;
      img_points.reserve(4);
      img_points.emplace_back(static_cast<float>(det->p[3][0]), static_cast<float>(det->p[3][1]));
      img_points.emplace_back(static_cast<float>(det->p[2][0]), static_cast<float>(det->p[2][1]));
      img_points.emplace_back(static_cast<float>(det->p[1][0]), static_cast<float>(det->p[1][1]));
      img_points.emplace_back(static_cast<float>(det->p[0][0]), static_cast<float>(det->p[0][1]));

      cv::Mat rvec, tvec;
      const bool pnp_ok = cv::solvePnP(
        obj_points_, img_points, active_K_, active_D_, rvec, tvec,
        false, cv::SOLVEPNP_IPPE_SQUARE);
      if (!pnp_ok) {
        continue;
      }

      cv::Mat R_cv;
      cv::Rodrigues(rvec, R_cv);

      // Tinh reprojection error
      std::vector<cv::Point2f> proj_pts;
      cv::projectPoints(obj_points_, rvec, tvec, active_K_, active_D_, proj_pts);
      double reproj_sum = 0.0;
      for (size_t k = 0; k < 4; ++k) {
        reproj_sum += cv::norm(img_points[k] - proj_pts[k]);
      }
      const double reproj_px = reproj_sum / 4.0;

      const double tx = tvec.at<double>(0);
      const double ty = tvec.at<double>(1);
      const double tz = tvec.at<double>(2);
      const double distance_m = std::sqrt(tx * tx + ty * ty + tz * tz);

      const double normal_z = std::clamp(std::abs(R_cv.at<double>(2, 2)), 0.0, 1.0);
      const double tilt_deg = std::acos(normal_z) * (180.0 / M_PI);

      // Kiem tra tat ca nguong loc chat luong
      std::string reject_reason;
      if (allowed_ids_.find(tag_id) == allowed_ids_.end()) {
        reject_reason = "id";
      } else if (hamming > max_hamming_) {
        reject_reason = "hamming";
      } else if (margin < min_decision_margin_) {
        reject_reason = "margin";
      } else if (reproj_px > max_reproj_px_) {
        reject_reason = "reproj";
      } else if (distance_m > max_distance_m_) {
        reject_reason = "dist";
      } else if (tilt_deg > max_tilt_deg_) {
        reject_reason = "tilt";
      }

      const bool valid = reject_reason.empty();

      if (annotate) {
        const cv::Scalar box_color = valid ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255);
        for (int e = 0; e < 4; ++e) {
          cv::line(
            debug_vis,
            cv::Point(cvRound(img_points[e].x), cvRound(img_points[e].y)),
            cv::Point(cvRound(img_points[(e + 1) % 4].x), cvRound(img_points[(e + 1) % 4].y)),
            box_color, 2);
        }
        // Ve truc tag: X=Do, Y=Xanh la, Z=Xanh duong (huong ra khoi tuong ve phia camera)
        cv::drawFrameAxes(debug_vis, active_K_, active_D_, rvec, tvec, static_cast<float>(tag_size_m_ * 0.6));

        char buf[160];
        if (valid) {
          std::snprintf(
            buf, sizeof(buf), "ID:%d D:%.2fm T:%.1fd R:%.2fpx M:%.0f [OK]",
            tag_id, distance_m, tilt_deg, reproj_px, margin);
        } else {
          std::snprintf(
            buf, sizeof(buf), "ID:%d D:%.2fm R:%.2fpx [REJ:%s]",
            tag_id, distance_m, reproj_px, reject_reason.c_str());
        }
        cv::putText(
          debug_vis, buf,
          cv::Point(cvRound(img_points[0].x), std::max(20, cvRound(img_points[0].y) - 10)),
          cv::FONT_HERSHEY_SIMPLEX, 0.5, box_color, 2);
      }

      if (!valid || !has_tf) {
        continue;
      }

      // Chuyen pose tag tu camera_optical_frame -> base_link
      tf2::Matrix3x3 R_opt_tag(
        R_cv.at<double>(0, 0), R_cv.at<double>(0, 1), R_cv.at<double>(0, 2),
        R_cv.at<double>(1, 0), R_cv.at<double>(1, 1), R_cv.at<double>(1, 2),
        R_cv.at<double>(2, 0), R_cv.at<double>(2, 1), R_cv.at<double>(2, 2));
      tf2::Quaternion q_opt_tag;
      R_opt_tag.getRotation(q_opt_tag);
      q_opt_tag.normalize();

      tf2::Transform T_opt_tag(q_opt_tag, tf2::Vector3(tx, ty, tz));
      tf2::Transform T_base_tag = T_base_opt * T_opt_tag;

      double sigma_x = 0.0, sigma_y = 0.0, sigma_theta_rad = 0.0;
      computeDynamicSigmas(distance_m, reproj_px, sigma_x, sigma_y, sigma_theta_rad);

      std::array<double, 36> cov_base{};
      cov_base.fill(0.0);
      cov_base[0] = sigma_x * sigma_x;               // do sau doc theo X_base
      cov_base[7] = sigma_y * sigma_y;               // lech ngang doc theo Y_base
      cov_base[14] = sigma_y * sigma_y;              // chieu cao Z_base
      cov_base[21] = 1e-3;                           // roll
      cov_base[28] = 1e-3;                           // pitch
      cov_base[35] = sigma_theta_rad * sigma_theta_rad;  // yaw

      vision_msgs::msg::Detection3D det_msg;
      det_msg.header = det_array_msg.header;
      det_msg.id = std::to_string(tag_id);

      const geometry_msgs::msg::Pose pose_in_base = tf2ToPoseMsg(T_base_tag);

      vision_msgs::msg::ObjectHypothesisWithPose hyp_main;
      hyp_main.hypothesis.class_id = std::to_string(tag_id);
      hyp_main.hypothesis.score = margin;
      hyp_main.pose.pose = pose_in_base;
      hyp_main.pose.covariance = cov_base;
      det_msg.results.push_back(hyp_main);

      // Cac chi so chat luong kem theo
      det_msg.results.push_back(makeMetricEntry("decision_margin", margin));
      det_msg.results.push_back(makeMetricEntry("reproj_px", reproj_px));
      det_msg.results.push_back(makeMetricEntry("hamming", static_cast<double>(hamming)));
      det_msg.results.push_back(makeMetricEntry("distance_m", distance_m));
      det_msg.results.push_back(makeMetricEntry("tilt_deg", tilt_deg));

      det_msg.bbox.center = pose_in_base;
      det_msg.bbox.size.x = tag_size_m_;
      det_msg.bbox.size.y = tag_size_m_;
      det_msg.bbox.size.z = 0.01;

      det_array_msg.detections.push_back(det_msg);

      if (tf_broadcaster_) {   // [v1.4 AGV]
        geometry_msgs::msg::TransformStamped tag_tf;
        tag_tf.header.stamp = stamp;
        tag_tf.header.frame_id = base_frame_;
        tag_tf.child_frame_id = "tag_" + std::to_string(tag_id);
        tag_tf.transform.translation.x = pose_in_base.position.x;
        tag_tf.transform.translation.y = pose_in_base.position.y;
        tag_tf.transform.translation.z = pose_in_base.position.z;
        tag_tf.transform.rotation = pose_in_base.orientation;
        tf_broadcaster_->sendTransform(tag_tf);
      }

      // Chon tag hop le tot nhat co trong tags.yaml de suy ra /tag/robot_pose
      if (tags_map_.find(tag_id) != tags_map_.end()) {
        if (!has_best ||
          (reproj_px < best_cand.reproj_px) ||
          (std::abs(reproj_px - best_cand.reproj_px) < 1e-3 && margin > best_cand.decision_margin))
        {
          has_best = true;
          best_cand.id = tag_id;
          best_cand.reproj_px = reproj_px;
          best_cand.decision_margin = margin;
          best_cand.distance_m = distance_m;
          best_cand.T_base_tag = T_base_tag;
          best_cand.sigma_x = sigma_x;
          best_cand.sigma_y = sigma_y;
          best_cand.sigma_theta_rad = sigma_theta_rad;
        }
      }
    }

    apriltag_detections_destroy(detections);

    // Publish /tag/detections (frame base_link)
    pub_detections_->publish(det_array_msg);

    // Publish /tag/robot_pose (frame map) cho tag tot nhat
    if (has_best) {
      const TagMapEntry & m = tags_map_.at(best_cand.id);
      const double c = std::cos(m.yaw);
      const double s = std::sin(m.yaw);

      // 3 cot lan luot: (-sin(yaw), cos(yaw), 0), (0, 0, 1), (cos(yaw), sin(yaw), 0)
      tf2::Matrix3x3 R_map_tag(
        -s, 0.0, c,
         c, 0.0, s,
         0.0, 1.0, 0.0);
      tf2::Transform T_map_tag(R_map_tag, tf2::Vector3(m.x, m.y, m.z));
      tf2::Transform T_map_base = T_map_tag * best_cand.T_base_tag.inverse();

      double roll = 0.0, pitch = 0.0, robot_yaw = 0.0;
      tf2::Matrix3x3(T_map_base.getRotation()).getRPY(roll, pitch, robot_yaw);

      // Xoay covariance (sigma_x doc theo huong nhin camera, sigma_y vuong goc) vao khung map
      const double cy = std::cos(robot_yaw);
      const double sy = std::sin(robot_yaw);
      const double var_x = best_cand.sigma_x * best_cand.sigma_x;
      const double var_y = best_cand.sigma_y * best_cand.sigma_y;
      const double var_th = best_cand.sigma_theta_rad * best_cand.sigma_theta_rad;

      geometry_msgs::msg::PoseWithCovarianceStamped pose_msg;
      pose_msg.header.stamp = stamp;
      pose_msg.header.frame_id = map_frame_;
      pose_msg.pose.pose = tf2ToPoseMsg(T_map_base);
      pose_msg.pose.covariance.fill(0.0);
      pose_msg.pose.covariance[0] = var_x * cy * cy + var_y * sy * sy;
      pose_msg.pose.covariance[1] = (var_x - var_y) * sy * cy;
      pose_msg.pose.covariance[6] = pose_msg.pose.covariance[1];
      pose_msg.pose.covariance[7] = var_x * sy * sy + var_y * cy * cy;
      pose_msg.pose.covariance[14] = var_y;
      pose_msg.pose.covariance[21] = 1e-3;
      pose_msg.pose.covariance[28] = 1e-3;
      pose_msg.pose.covariance[35] = var_th;

      pub_robot_pose_->publish(pose_msg);
    }

    if (publish_debug_image_ && pub_debug_image_) {
      sensor_msgs::msg::Image img_msg;
      img_msg.header.stamp = stamp;
      img_msg.header.frame_id = camera_optical_frame_;
      img_msg.height = static_cast<uint32_t>(debug_vis.rows);
      img_msg.width = static_cast<uint32_t>(debug_vis.cols);
      img_msg.encoding = "bgr8";
      img_msg.is_bigendian = false;
      img_msg.step = static_cast<uint32_t>(debug_vis.cols * debug_vis.elemSize());
      img_msg.data.assign(debug_vis.data, debug_vis.data + debug_vis.total() * debug_vis.elemSize());
      pub_debug_image_->publish(img_msg);
    }

    if (need_stream_frame) {
      publishCompressedStream(debug_vis, stamp);
      last_stream_pub_time_ = now_steady;
      has_last_stream_pub_ = true;
    }

    if (preview_enable_) {   // [v1.4 AGV] onPreviewTimer dùng lại khung này (không đọc camera lần 2)
      latest_vis_ = debug_vis;
      latest_vis_stamp_ = stamp;
      has_new_vis_ = true;
    }

    const auto t_end = std::chrono::steady_clock::now();
    const double proc_ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();
    frames_in_window_++;
    sum_proc_ms_in_window_ += proc_ms;
    if (!det_array_msg.detections.empty()) {
      valid_frames_in_window_++;
    }
  }

  // [v1.4 AGV] Ảnh xem trước cho RViz: thu nhỏ + nén JPEG.
  // Đang detect (/tag/enable = true): dùng khung onDetectTimer vừa xử lý (đã vẽ khung tag).
  // Không detect: tự đọc 1 khung camera ở preview_rate_hz (không chạy AprilTag -> ít CPU).
  void onPreviewTimer()
  {
    if (!pub_preview_ || pub_preview_->get_subscription_count() == 0) {
      return;   // không ai xem -> không đọc camera, không nén
    }
    cv::Mat src;
    rclcpp::Time stamp = this->now();
    if (enabled_) {
      if (!has_new_vis_ || latest_vis_.empty()) {
        return;
      }
      src = latest_vis_;
      stamp = latest_vis_stamp_;
      has_new_vis_ = false;
    } else {
      if (!cap_.isOpened()) {
        return;
      }
      cv::Mat frame;
      if (!cap_.read(frame) || frame.empty()) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Preview: khong doc duoc frame.");
        return;
      }
      if (rotate_180_) {
        cv::rotate(frame, frame, cv::ROTATE_180);
      }
      src = frame;
    }
    const double scale = std::clamp(preview_scale_, 0.1, 1.0);
    cv::Mat small;
    if (scale < 0.999) {
      cv::resize(src, small, cv::Size(), scale, scale, cv::INTER_AREA);
    } else {
      small = src;
    }
    std::vector<uchar> jpeg;
    const std::vector<int> enc_params{cv::IMWRITE_JPEG_QUALITY, std::clamp(preview_jpeg_quality_, 10, 95)};
    if (!cv::imencode(".jpg", small, jpeg, enc_params)) {
      return;
    }
    sensor_msgs::msg::CompressedImage msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = camera_optical_frame_;
    msg.format = "bgr8; jpeg compressed bgr8";   // giống compressed_image_transport -> RViz giải nén được
    msg.data = std::move(jpeg);
    pub_preview_->publish(msg);
  }

  // [T3A] Thu nhỏ về stream_width_ (nếu cần), nén JPEG và publish /tag/image/compressed (không giữ khóa)
  void publishCompressedStream(const cv::Mat & bgr, const rclcpp::Time & stamp)
  {
    if (!pub_stream_image_ || bgr.empty()) {
      return;
    }
    cv::Mat resized;
    const cv::Mat * src = &bgr;
    if (stream_width_ > 0 && bgr.cols > stream_width_) {
      const int target_h = std::max(
        1, static_cast<int>(std::lround(static_cast<double>(bgr.rows) * stream_width_ / bgr.cols)));
      cv::resize(bgr, resized, cv::Size(stream_width_, target_h), 0.0, 0.0, cv::INTER_AREA);
      src = &resized;
    }

    std::vector<uchar> jpeg;
    const std::vector<int> enc_params{cv::IMWRITE_JPEG_QUALITY, std::clamp(jpeg_quality_, 10, 95)};
    if (!cv::imencode(".jpg", *src, jpeg, enc_params)) {
      return;
    }

    sensor_msgs::msg::CompressedImage msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = camera_optical_frame_;
    msg.format = "bgr8; jpeg compressed bgr8";
    msg.data = std::move(jpeg);
    pub_stream_image_->publish(msg);
  }

  // [T3A] Chế độ xem trước khi stream_enable=true nhưng detect TẮT (/tag/enable=false)
  void onStreamPreviewTimer()
  {
    if (!stream_enabled_ || enabled_ || !pub_stream_image_) {
      return;
    }
    if (!cap_.isOpened()) {
      return;
    }
    cv::Mat frame;
    if (!cap_.read(frame) || frame.empty()) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Stream preview: khong doc duoc frame.");
      return;
    }
    if (rotate_180_) {
      cv::rotate(frame, frame, cv::ROTATE_180);
    }
    publishCompressedStream(frame, this->now());
  }

  // Parameters
  int camera_id_{0};
  int width_{1280};
  int height_{720};
  int fps_{30};
  bool rotate_180_{true};
  bool no_mjpg_{false};
  std::string calib_file_;
  std::string tags_file_;
  double tag_size_m_{0.15};
  std::set<int> allowed_ids_;
  double detect_rate_hz_{15.0};
  double quad_decimate_{1.0};
  int nthreads_{2};
  bool refine_edges_{true};
  double decode_sharpening_{0.25};
  int max_hamming_{0};
  double min_decision_margin_{25.0};
  double max_reproj_px_{5.0};
  double max_distance_m_{2.5};
  double max_tilt_deg_{60.0};
  std::string base_frame_{"base_link"};
  std::string camera_link_frame_{"camera_link"};
  std::string camera_optical_frame_{"camera_optical_frame"};
  std::string map_frame_{"map"};
  bool enabled_{false};
  bool publish_debug_image_{false};
  bool flush_frames_on_enable_{false};
  // [v1.4 AGV] preview + TF tag
  bool preview_enable_{false};
  double preview_rate_hz_{5.0};
  double preview_scale_{0.5};
  int preview_jpeg_quality_{60};
  bool publish_tag_tf_{false};
  cv::Mat latest_vis_;
  rclcpp::Time latest_vis_stamp_;
  bool has_new_vis_{false};

  // [T3A] Stream ảnh chú thích / xem trước
  bool stream_enabled_{false};
  double stream_fps_{8.0};
  int stream_width_{640};
  int jpeg_quality_{60};
  double preview_fps_{3.0};
  std::chrono::steady_clock::time_point last_stream_pub_time_{};
  bool has_last_stream_pub_{false};

  // Calibration & tag map
  int calib_width_{0};
  int calib_height_{0};
  cv::Mat camera_matrix_;
  cv::Mat dist_coeffs_;
  cv::Mat cam_mtx_180_;
  cv::Mat dist_180_;
  cv::Mat active_K_;
  cv::Mat active_D_;
  std::vector<cv::Point3f> obj_points_;
  std::unordered_map<int, TagMapEntry> tags_map_;

  // Camera & AprilTag C detector
  cv::VideoCapture cap_;
  cv::Mat gray_;
  apriltag_family_t * tf_{nullptr};
  apriltag_detector_t * td_{nullptr};

  // ROS 2 interfaces
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<vision_msgs::msg::Detection3DArray>::SharedPtr pub_detections_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pub_robot_pose_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_debug_image_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr pub_preview_;
  rclcpp::TimerBase::SharedPtr preview_timer_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr pub_stream_image_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_stream_enable_;
  rclcpp::TimerBase::SharedPtr stream_preview_timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_enable_;
  rclcpp::TimerBase::SharedPtr detect_timer_;
  rclcpp::TimerBase::SharedPtr stats_timer_;

  // Stats
  int frames_in_window_{0};
  int valid_frames_in_window_{0};
  double sum_proc_ms_in_window_{0.0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<TagDetectorNode>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("tag_detector_node"), "Thoat node: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}