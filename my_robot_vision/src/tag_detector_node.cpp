#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <opencv2/core/version.hpp>

#if __has_include(<apriltag/apriltag.h>)
  #include <apriltag/apriltag.h>
  #include <apriltag/tag36h11.h>
#else
  #include <apriltag.h>
  #include <tag36h11.h>
#endif

class TagDetectorNode : public rclcpp::Node
{
public:
  TagDetectorNode()
  : Node("tag_detector_node")
  {
    tf_ = tag36h11_create();
    td_ = apriltag_detector_create();
    apriltag_detector_add_family(td_, tf_);

    RCLCPP_INFO(
      this->get_logger(),
      "tag_detector_node (C++) da khoi tao (T1 skeleton) | OpenCV %s | apriltag tag36h11 OK",
      CV_VERSION);
  }

  ~TagDetectorNode() override
  {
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
  apriltag_family_t * tf_{nullptr};
  apriltag_detector_t * td_{nullptr};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TagDetectorNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}