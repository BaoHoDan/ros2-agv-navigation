// Kiểm thử nav_cmd_adapter.hpp (không cần ROS):
//   build cùng package; chạy: ./build/my_robot_controller/test_nav_cmd_adapter
#include <cmath>
#include <cstdio>

#include "my_robot_controller/nav_cmd_adapter.hpp"

static int fails = 0;

static void check(bool ok, const char * what)
{
  std::printf("%s %s\n", ok ? "  ĐẠT " : "  LỖI ", what);
  if (!ok) {
    ++fails;
  }
}

static bool near(double a, double b, double eps = 1e-6) {return std::fabs(a - b) < eps;}

int main()
{
  const double R = 0.035, L = 0.2625;
  agv::Nav2CmdAdapter::Params p;
  agv::Nav2CmdAdapter a(p);

  auto c = a.compute(0.0);
  check(!c.active && c.wl == 0.0 && c.wr == 0.0, "chưa có lệnh nào: wL = wR = 0");

  a.onTwist(0.2, 0.0, 10.0);
  c = a.compute(10.05);
  check(c.active && near(c.wl, 0.2 / R) && near(c.wr, 0.2 / R), "đi thẳng 0.2 m/s: wL = wR = 5.714 rad/s");

  a.onTwist(0.0, 0.5, 11.0);
  c = a.compute(11.0);
  check(near(c.wl, -0.5 * L / R) && near(c.wr, 0.5 * L / R), "xoay trái 0.5 rad/s: wL = -3.75, wR = +3.75 rad/s");

  a.onTwist(0.15, -0.3, 12.0);
  c = a.compute(12.0);
  const double v_back = R * (c.wr + c.wl) / 2.0;
  const double w_back = R * (c.wr - c.wl) / (2.0 * L);
  check(near(v_back, 0.15) && near(w_back, -0.3), "tính ngược v, w từ wL, wR (mục 2.3) khớp lệnh");

  a.onTwist(0.6, 0.4, 13.0);
  c = a.compute(13.0);
  check(near(c.v, 0.3) && near(c.w, 0.2), "v = 0.6 -> kẹp 0.3 m/s, w giảm cùng tỉ lệ (giữ bán kính quay)");

  a.onTwist(0.1, 2.0, 14.0);
  c = a.compute(14.0);
  check(std::fabs(c.w) <= 0.75 + 1e-9 && near(c.w / c.v, 20.0), "w = 2.0 -> kẹp 0.75 rad/s, giữ độ cong");

  a.onTwist(-0.5, 0.0, 15.0);
  c = a.compute(15.0);
  check(near(c.v, -0.3), "lùi -0.5 m/s -> kẹp -0.3 m/s");

  a.onTwist(0.2, 0.0, 20.0);
  check(a.compute(20.49).active, "lệnh cách đây 0.49 s: còn hiệu lực");
  c = a.compute(20.51);
  check(!c.active && c.wl == 0.0 && c.wr == 0.0, "quá 0.5 s không có lệnh mới: wL = wR = 0 (watchdog)");

  a.onTwist(NAN, 0.1, 30.0);
  c = a.compute(30.0);
  check(std::isfinite(c.wl) && std::isfinite(c.wr) && near(c.v, 0.0), "lệnh NaN bị bỏ qua");

  p.w_min_turn = 0.2;
  a.setParams(p);
  a.onTwist(0.0, -0.1, 40.0);
  c = a.compute(40.0);
  check(near(c.w, -0.2), "xoay tại chỗ -0.1 rad/s -> nâng lên -0.2 rad/s (w_min_turn)");
  a.onTwist(0.0, 0.01, 41.0);
  c = a.compute(41.0);
  check(near(c.w, 0.01), "w rất nhỏ (trong deadband) không bị nâng");
  a.onTwist(0.1, 0.1, 42.0);
  c = a.compute(42.0);
  check(near(c.w, 0.1), "đang chạy tới (v > 0) thì không nâng w");

  p.w_min_turn = 0.0;
  p.wheel_max = 8.0;
  a.setParams(p);
  a.onTwist(0.3, 0.75, 50.0);
  c = a.compute(50.0);
  check(std::fmax(std::fabs(c.wl), std::fabs(c.wr)) <= 8.0 + 1e-9 && near(c.w / c.v, 2.5),
    "giới hạn mỗi bánh 8 rad/s, vẫn giữ độ cong");

  a.reset();
  check(!a.compute(50.0).active, "reset (vào / rời mode 0x07) -> dừng tới khi có lệnh mới");

  std::printf("\n%s: %d lỗi\n", fails ? "CÓ LỖI" : "TẤT CẢ ĐẠT", fails);
  return fails ? 1 : 0;
}
