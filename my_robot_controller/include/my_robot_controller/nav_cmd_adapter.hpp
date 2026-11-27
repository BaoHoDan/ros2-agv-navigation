// nav_cmd_adapter.hpp - Bước 6: mode 0x07 (NAV2) cho robot_main_controller
//
// Đổi lệnh vận tốc geometry_msgs/Twist của Nav2 (v, w) thành tốc độ 2 bánh (wL, wR, rad/s)
// theo đúng công thức động học của xe (mục 2.3 giáo án):
//     wL = (v - w*L) / R        wR = (v + w*L) / R        R = 0.035 m, L = 0.2625 m
// Kèm theo:
//   - kẹp |v| <= v_max, |w| <= w_max. Kẹp theo cùng một tỉ lệ để giữ nguyên bán kính quay
//     mà Nav2 muốn (kẹp riêng từng thành phần sẽ làm xe đi lệch khỏi đường).
//   - watchdog nav_cmd_timeout: quá hạn không có lệnh mới thì wL = wR = 0.
//   - tuỳ chọn: tốc độ xoay tối thiểu khi xoay tại chỗ (xác nhận bằng thực nghiệm, mặc định tắt),
//     giới hạn tốc độ từng bánh.
//
// Không phụ thuộc ROS (chỉ là phép tính) nên kiểm thử được bằng g++ (test/test_nav_cmd_adapter.cpp)
// và dùng thẳng trong robot_controller.cpp (case 0x07).
#pragma once

#include <algorithm>
#include <cmath>

namespace agv
{

struct WheelCmd
{
  double wl = 0.0;      // rad/s bánh trái
  double wr = 0.0;      // rad/s bánh phải
  double v = 0.0;       // m/s sau khi kẹp
  double w = 0.0;       // rad/s sau khi kẹp
  bool active = false;  // false = không có lệnh còn hiệu lực (watchdog) -> xe phải dừng
};

class Nav2CmdAdapter
{
public:
  struct Params
  {
    double wheel_radius = 0.035;  // R (m)
    double half_track = 0.2625;   // L (m) = nửa khoảng cách tâm 2 bánh chủ động
    double v_max = 0.30;          // m/s
    double w_max = 0.75;          // rad/s
    double timeout = 0.5;         // nav_cmd_timeout (s)
    double wheel_max = 0.0;       // rad/s tối đa mỗi bánh (0 = không giới hạn thêm)
    double w_min_turn = 0.0;      // rad/s xoay tối thiểu khi xoay tại chỗ (0 = tắt)
    double v_turn_eps = 0.01;     // |v| dưới mức này coi là xoay tại chỗ
    double w_deadband = 0.02;     // |w| dưới mức này coi là không xoay
  };

  Nav2CmdAdapter() = default;
  explicit Nav2CmdAdapter(const Params & p)
  : p_(p) {}

  void setParams(const Params & p) {p_ = p;}
  const Params & params() const {return p_;}

  // Gọi trong callback của /nav2/cmd_vel. now = thời gian (giây) cùng đồng hồ với compute().
  // Nên dùng đồng hồ steady để watchdog không bị ảnh hưởng khi giờ hệ thống bị chỉnh.
  void onTwist(double v, double w, double now)
  {
    v_ = std::isfinite(v) ? v : 0.0;
    w_ = std::isfinite(w) ? w : 0.0;
    stamp_ = now;
    has_cmd_ = true;
  }

  // Gọi khi vào hoặc rời mode 0x07: bỏ lệnh cũ, xe đứng yên tới khi Nav2 gửi lệnh mới.
  void reset() {has_cmd_ = false;}

  bool fresh(double now) const
  {
    if (!has_cmd_) {
      return false;
    }
    const double age = now - stamp_;
    return age >= -0.05 && age <= p_.timeout;
  }

  WheelCmd compute(double now) const
  {
    WheelCmd out;
    if (!fresh(now)) {
      return out;  // watchdog: không có lệnh mới -> wL = wR = 0
    }
    double v = v_;
    double w = w_;

    // kẹp theo cùng tỉ lệ: giữ nguyên độ cong quỹ đạo
    double k = 1.0;
    if (p_.v_max > 0.0 && std::fabs(v) > p_.v_max) {
      k = std::min(k, p_.v_max / std::fabs(v));
    }
    if (p_.w_max > 0.0 && std::fabs(w) > p_.w_max) {
      k = std::min(k, p_.w_max / std::fabs(w));
    }
    v *= k;
    w *= k;

    // xoay tại chỗ quá chậm thì bánh không thắng nổi ma sát nghỉ: nâng lên mức tối thiểu (nếu bật)
    if (p_.w_min_turn > 0.0 && std::fabs(v) < p_.v_turn_eps &&
      std::fabs(w) > p_.w_deadband && std::fabs(w) < p_.w_min_turn)
    {
      w = std::copysign(std::min(p_.w_min_turn, p_.w_max), w);
    }

    double wl = (v - w * p_.half_track) / p_.wheel_radius;
    double wr = (v + w * p_.half_track) / p_.wheel_radius;

    // giới hạn từng bánh (nếu bật): thu nhỏ cả 2 bánh cùng tỉ lệ, vẫn giữ độ cong
    if (p_.wheel_max > 0.0) {
      const double m = std::max(std::fabs(wl), std::fabs(wr));
      if (m > p_.wheel_max) {
        const double s = p_.wheel_max / m;
        wl *= s;
        wr *= s;
        v *= s;
        w *= s;
      }
    }

    out.wl = wl;
    out.wr = wr;
    out.v = v;
    out.w = w;
    out.active = true;
    return out;
  }

private:
  Params p_{};
  double v_ = 0.0;
  double w_ = 0.0;
  double stamp_ = 0.0;
  bool has_cmd_ = false;
};

}  // namespace agv
