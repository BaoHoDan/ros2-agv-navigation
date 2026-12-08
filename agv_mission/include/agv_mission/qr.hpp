// qr.hpp - hình học cho việc "chốt điểm bằng QR + bản đồ" (agv_mission v3).
//
// Ý tưởng: khi ghi một điểm, ngoài vị trí trên bản đồ còn lưu luôn những gì xe NHÌN THẤY ở đúng chỗ đó:
//   - mã QR (AprilTag) trên tường: toạ độ của tag trong khung xe (qr_x = phía trước, qr_y = sang trái), đo bằng camera;
//   - bức tường mang tag: góc của đường tường trong khung xe (goc_tuong), đo bằng LiDAR.
// Lần sau tới điểm đó, đo lại hai thứ này là biết xe đang lệch bao nhiêu so với lúc ghi (xa/gần, trái/phải, xoay),
// không phụ thuộc AMCL đang sai bao nhiêu. Bản đồ chỉ dùng để đi tới gần; QR + tường dùng để chốt chính xác.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

#include "agv_mission/diem.hpp"

namespace agv
{

struct Pt2
{
  double x{0.0}, y{0.0};
};

// Góc của một ĐƯỜNG thẳng (không có chiều) về [0, π)
inline double norm_line(double a)
{
  a = std::fmod(a, M_PI);
  if (a < 0.0) {a += M_PI;}
  return a;
}

// Hiệu hai góc đường thẳng (a - b) về (-π/2, π/2]
inline double diff_line(double a, double b)
{
  double d = std::fmod(a - b, M_PI);
  if (d <= -M_PI / 2.0) {d += M_PI;} else if (d > M_PI / 2.0) {d -= M_PI;}
  return d;
}

// Trung bình các góc đường thẳng (mod π); trả (trung bình, độ lệch chuẩn) rad
inline std::pair<double, double> mean_line(const std::vector<double> & a)
{
  if (a.empty()) {return {NAN, NAN};}
  double c = 0.0, s = 0.0;
  for (double v : a) {c += std::cos(2.0 * v); s += std::sin(2.0 * v);}
  const double m = norm_line(0.5 * std::atan2(s, c));
  double ss = 0.0;
  for (double v : a) {const double d = diff_line(v, m); ss += d * d;}
  return {m, std::sqrt(ss / a.size())};
}

struct LineFit
{
  bool ok{false};
  double ang{NAN};      // góc đường [0, π)
  double cx{0.0}, cy{0.0};
  double rms{1e9}, span{0.0};
  int n{0}, inliers{0};
  std::string why;
  double dist_to(double x, double y) const
  {
    return std::fabs((x - cx) * -std::sin(ang) + (y - cy) * std::cos(ang));
  }
};

// Tìm đường thẳng chính (bức tường) trong các điểm cách (cx, cy) không quá r: RANSAC rồi PCA trên các điểm khớp.
//  thr: điểm cách đường < thr thì tính là khớp; rms_max: độ nhám tối đa; span_min: đoạn tường tối thiểu (m)
//  through: đường phải đi qua (cx, cy) trong khoảng pass_tol (tag nằm TRÊN tường -> loại đường của đồ vật gần đó)
//  pred, win: chỉ nhận đường có góc trong [pred - win, pred + win] (góc dự đoán từ lúc ghi điểm + AMCL)
inline LineFit fit_line_near(
  const std::vector<Pt2> & pts, double cx, double cy, double r, double thr = 0.03, double rms_max = 0.025,
  double span_min = 0.25, bool through = false, double pass_tol = 0.08, double pred = NAN, double win = NAN)
{
  LineFit f;
  std::vector<Pt2> P;
  for (const auto & p : pts) {if (std::hypot(p.x - cx, p.y - cy) <= r) {P.push_back(p);}}
  f.n = static_cast<int>(P.size());
  if (P.size() < 8) {f.why = "ít điểm tường"; return f;}
  const size_t N = P.size();
  size_t best = 0;
  double bnx = 0.0, bny = 0.0, bc = 0.0;
  const bool use_win = std::isfinite(pred) && std::isfinite(win);
  for (size_t k = 0; k < 400; ++k) {
    const size_t i = (k * 7919u) % N, j = (k * 104729u + N / 2 + 1 + k / 7) % N;
    if (i == j) {continue;}
    const double dx = P[j].x - P[i].x, dy = P[j].y - P[i].y, L = std::hypot(dx, dy);
    if (L < 0.08) {continue;}
    const double nx = -dy / L, ny = dx / L, c = nx * P[i].x + ny * P[i].y;
    if (through && std::fabs(nx * cx + ny * cy - c) > pass_tol) {continue;}
    if (use_win && std::fabs(diff_line(std::atan2(dy, dx), pred)) > win) {continue;}
    size_t cnt = 0;
    for (const auto & p : P) {if (std::fabs(nx * p.x + ny * p.y - c) < thr) {++cnt;}}
    if (cnt > best) {best = cnt; bnx = nx; bny = ny; bc = c;}
  }
  if (best < 8) {f.why = (through || use_win) ? "không thấy bức tường đi qua QR" : "không thấy đoạn thẳng"; return f;}
  std::vector<Pt2> I;
  for (const auto & p : P) {if (std::fabs(bnx * p.x + bny * p.y - bc) < thr) {I.push_back(p);}}
  double mx = 0.0, my = 0.0;
  for (const auto & p : I) {mx += p.x; my += p.y;}
  mx /= I.size();
  my /= I.size();
  double sxx = 0.0, syy = 0.0, sxy = 0.0;
  for (const auto & p : I) {
    const double dx = p.x - mx, dy = p.y - my;
    sxx += dx * dx;
    syy += dy * dy;
    sxy += dx * dy;
  }
  const double ang = 0.5 * std::atan2(2.0 * sxy, sxx - syy);
  const double tx = std::cos(ang), ty = std::sin(ang), nx = -ty, ny = tx;
  double ss = 0.0, tmin = 1e9, tmax = -1e9;
  for (const auto & p : I) {
    const double d = (p.x - mx) * nx + (p.y - my) * ny, t = (p.x - mx) * tx + (p.y - my) * ty;
    ss += d * d;
    tmin = std::min(tmin, t);
    tmax = std::max(tmax, t);
  }
  f.inliers = static_cast<int>(I.size());
  f.rms = std::sqrt(ss / I.size());
  f.span = tmax - tmin;
  f.ang = norm_line(ang);
  f.cx = mx;
  f.cy = my;
  if (through && f.dist_to(cx, cy) > pass_tol) {f.why = "QR không nằm trên bức tường laser thấy"; return f;}
  if (use_win && std::fabs(diff_line(f.ang, pred)) > win) {f.why = "góc tường khác xa dự đoán"; return f;}
  if (!through && f.inliers * 2 < f.n) {f.why = "tường lổn nhổn (đồ vật?)"; return f;}
  if (f.rms > rms_max) {f.why = "tường không phẳng"; return f;}
  if (f.span < span_min) {f.why = "đoạn tường quá ngắn"; return f;}
  f.ok = true;
  return f;
}

// Điểm tag (bx, by) trong khung xe; vị trí xe tính từ toạ độ tag trên bản đồ (tx, ty) và hướng xe th
inline void pose_from_tag(double tx, double ty, double bx, double by, double th, double & x, double & y)
{
  x = tx - (std::cos(th) * bx - std::sin(th) * by);
  y = ty - (std::sin(th) * bx + std::cos(th) * by);
}

// ---------------------------------------------------------------- bản đồ ảnh (cho lệnh agv diem, không cần ROS)
struct GridMap
{
  int w{0}, h{0};
  double res{0.05}, ox{0.0}, oy{0.0};
  std::vector<uint8_t> px;      // hàng 0 = đáy bản đồ (y nhỏ nhất)
  bool inside(int ix, int iy) const {return ix >= 0 && iy >= 0 && ix < w && iy < h;}
  uint8_t at(int ix, int iy) const {return px[static_cast<size_t>(iy) * w + ix];}
  bool occ(int ix, int iy) const {return inside(ix, iy) && at(ix, iy) < 100;}
  bool free(int ix, int iy) const {return inside(ix, iy) && at(ix, iy) > 250;}
  int cx(double x) const {return static_cast<int>(std::floor((x - ox) / res));}
  int cy(double y) const {return static_cast<int>(std::floor((y - oy) / res));}
  bool free_at(double x, double y) const {return free(cx(x), cy(y));}
  std::vector<Pt2> occupied_near(double x, double y, double r) const
  {
    std::vector<Pt2> out;
    const int R = static_cast<int>(std::ceil(r / res)), X = cx(x), Y = cy(y);
    for (int iy = Y - R; iy <= Y + R; ++iy) {
      for (int ix = X - R; ix <= X + R; ++ix) {
        if (!occ(ix, iy)) {continue;}
        out.push_back({ox + (ix + 0.5) * res, oy + (iy + 0.5) * res});
      }
    }
    return out;
  }
  // khe hở nhỏ nhất từ thân xe (hình chữ nhật trong khung xe) tại (x, y, th) tới ô có vật, tìm trong 1,5 m
  double body_clearance(double x, double y, double th, double x0, double x1, double hy) const
  {
    double best = 1.5;
    for (const auto & p : occupied_near(x, y, 1.5)) {
      const double dx = p.x - x, dy = p.y - y;
      const double bx = std::cos(th) * dx + std::sin(th) * dy, by = -std::sin(th) * dx + std::cos(th) * dy;
      const double ex = std::max({x0 - bx, 0.0, bx - x1}), ey = std::max({-hy - by, 0.0, by - hy});
      best = std::min(best, std::hypot(ex, ey));
    }
    return best;
  }
};

inline bool load_grid(const std::string & yaml, GridMap & g, std::string & err)
{
  const MapInfo mi = read_map_info(yaml);
  if (!mi.ok) {err = mi.err; return false;}
  std::string img = mi.image;
  if (img[0] != '/') {
    const auto s = yaml.rfind('/');
    img = (s == std::string::npos ? std::string(".") : yaml.substr(0, s)) + "/" + img;
  }
  std::ifstream f(img, std::ios::binary);
  if (!f) {err = "không mở được " + img; return false;}
  std::string magic;
  f >> magic;
  if (magic != "P5" && magic != "P2") {err = "ảnh bản đồ không phải PGM: " + img; return false;}
  int vals[3] = {0, 0, 0};
  for (int k = 0; k < 3; ) {
    f >> std::ws;
    if (f.peek() == '#') {std::string c; std::getline(f, c); continue;}
    if (!(f >> vals[k])) {err = "đầu ảnh PGM hỏng: " + img; return false;}
    ++k;
  }
  g.w = vals[0];
  g.h = vals[1];
  g.res = mi.res;
  g.ox = mi.ox;
  g.oy = mi.oy;
  std::vector<uint8_t> raw(static_cast<size_t>(g.w) * g.h);
  if (magic == "P5") {
    f.get();      // đúng 1 ký tự trắng sau maxval
    f.read(reinterpret_cast<char *>(raw.data()), static_cast<std::streamsize>(raw.size()));
    if (f.gcount() != static_cast<std::streamsize>(raw.size())) {err = "ảnh bản đồ thiếu dữ liệu: " + img; return false;}
  } else {
    for (auto & v : raw) {int t; if (!(f >> t)) {err = "ảnh bản đồ thiếu dữ liệu: " + img; return false;} v = static_cast<uint8_t>(t);}
  }
  g.px.assign(raw.size(), 205);
  for (int row = 0; row < g.h; ++row) {      // PGM: hàng đầu = phía trên bản đồ
    std::copy_n(raw.begin() + static_cast<long>(row) * g.w, g.w, g.px.begin() + static_cast<long>(g.h - 1 - row) * g.w);
  }
  return true;
}

}  // namespace agv
