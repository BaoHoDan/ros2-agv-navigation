// File điểm (A, B, ...) cho từng bản đồ, và đọc thông tin file bản đồ (.yaml + .pgm).
//
// ~/agv_maps/<ban_do>_diem.yaml, mỗi điểm một dòng (YAML hợp lệ):
//   A: {x: 0.1234, y: -0.4560, yaw: 1.5708, ghi_luc: "2026-11-30 09:12:03"}
//   B: {x: 2.8678, y: 1.1991, yaw: 1.1592, tag: 3, qr_x: 1.7400, qr_y: 0.0310, goc_tuong: 92.40, ghi_luc: "..."}
// x, y (m), yaw (rad) trong khung map, đo tại tâm trục bánh sau (base_link).
// v3: tag, qr_x, qr_y = mã QR (AprilTag) nhìn thấy khi xe đứng đúng điểm: toạ độ tag trong khung xe (m, x phía trước,
// y sang trái); goc_tuong = góc bức tường mang tag trong khung xe (độ, đo bằng LiDAR). Dùng để chốt điểm khi tới nơi.
#pragma once

#include <sys/stat.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <optional>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

#include "agv_mission/common.hpp"

namespace agv
{

struct NamedPose
{
  std::string name;
  double x{0.0}, y{0.0}, yaw{0.0};
  std::string when;
  int tag{-1};                       // QR nhìn thấy ở điểm này (-1 = chưa có)
  double qx{NAN}, qy{NAN};           // toạ độ tag trong khung xe (m)
  double psi{NAN};                   // góc bức tường trong khung xe (rad, [0, π)), NAN = chưa đo được
  bool has_qr() const {return tag >= 0 && std::isfinite(qx) && std::isfinite(qy);}
};

inline bool file_exists(const std::string & p)
{
  struct stat st {};
  return ::stat(p.c_str(), &st) == 0;
}

class PointsFile
{
public:
  explicit PointsFile(std::string path)
  : path_(std::move(path)) {}

  const std::string & path() const {return path_;}

  bool load(std::string & err)
  {
    pts_.clear();
    std::ifstream f(path_);
    if (!f) {err = "chưa có file " + path_; return false;}
    static const std::regex re(
      R"(^\s*([A-Za-z0-9_]+)\s*:\s*\{\s*x\s*:\s*([-+0-9.eE]+)\s*,\s*y\s*:\s*([-+0-9.eE]+)\s*,\s*yaw\s*:\s*([-+0-9.eE]+)(.*)\}\s*$)");
    static const std::regex re_when(R"(ghi_luc\s*:\s*\"([^\"]*)\")");
    std::string line;
    while (std::getline(f, line)) {
      std::smatch m;
      if (!std::regex_match(line, m, re)) {continue;}
      NamedPose p;
      p.name = m[1];
      p.x = std::stod(m[2]);
      p.y = std::stod(m[3]);
      p.yaw = std::stod(m[4]);
      const std::string rest = m[5];
      std::smatch w;
      if (std::regex_search(rest, w, re_when)) {p.when = w[1];}
      static const std::regex re_tag(R"(\btag\s*:\s*(-?[0-9]+))");
      static const std::regex re_qx(R"(\bqr_x\s*:\s*([-+0-9.eE]+))");
      static const std::regex re_qy(R"(\bqr_y\s*:\s*([-+0-9.eE]+))");
      static const std::regex re_psi(R"(\bgoc_tuong\s*:\s*([-+0-9.eE]+))");
      if (std::regex_search(rest, w, re_tag)) {p.tag = std::stoi(w[1]);}
      if (std::regex_search(rest, w, re_qx)) {p.qx = std::stod(w[1]);}
      if (std::regex_search(rest, w, re_qy)) {p.qy = std::stod(w[1]);}
      if (std::regex_search(rest, w, re_psi)) {p.psi = std::stod(w[1]) * M_PI / 180.0;}
      pts_.push_back(p);
    }
    return true;
  }

  std::optional<NamedPose> get(const std::string & name) const
  {
    for (const auto & p : pts_) {if (p.name == name) {return p;}}
    return std::nullopt;
  }

  void set(const NamedPose & np)
  {
    for (auto & p : pts_) {if (p.name == np.name) {p = np; return;}}
    pts_.push_back(np);
  }

  const std::vector<NamedPose> & all() const {return pts_;}

  bool save(const std::string & map_yaml, std::string & err)
  {
    if (file_exists(path_) && !backed_up_) {   // giữ bản trước khi sửa lần đầu
      std::ifstream src(path_, std::ios::binary);
      std::ofstream dst(path_ + ".bak", std::ios::binary);
      dst << src.rdbuf();
      backed_up_ = true;
    }
    const std::string tmp = path_ + ".tmp";
    {
      std::ofstream f(tmp);
      if (!f) {err = "không ghi được " + tmp; return false;}
      f << "# Diem cho ban do " << map_yaml << " (agv_mission). x, y (m), yaw (rad) trong khung map, "
        "do tai tam truc banh sau (base_link).\n";
      for (const auto & p : pts_) {
        f << p.name << ": {x: " << fmt("%.4f", p.x) << ", y: " << fmt("%.4f", p.y) << ", yaw: "
          << fmt("%.4f", p.yaw);
        if (p.has_qr()) {
          f << ", tag: " << p.tag << ", qr_x: " << fmt("%.4f", p.qx) << ", qr_y: " << fmt("%.4f", p.qy);
          if (std::isfinite(p.psi)) {f << ", goc_tuong: " << fmt("%.2f", p.psi * 180.0 / M_PI);}
        }
        f << ", ghi_luc: \"" << p.when << "\"}\n";
      }
    }
    if (std::rename(tmp.c_str(), path_.c_str()) != 0) {err = "không đổi tên được " + tmp; return false;}
    return true;
  }

private:
  std::string path_;
  std::vector<NamedPose> pts_;
  bool backed_up_{false};
};

// Thông tin file bản đồ: độ phân giải, gốc, kích thước ảnh (đọc đầu file .pgm).
struct MapInfo
{
  bool ok{false};
  std::string err;
  double res{0.05}, ox{0.0}, oy{0.0};
  int w{0}, h{0};
  std::string image;
};

inline MapInfo read_map_info(const std::string & yaml_path)
{
  MapInfo mi;
  std::ifstream f(yaml_path);
  if (!f) {mi.err = "không mở được " + yaml_path; return mi;}
  std::string line;
  static const std::regex re_img(R"(^\s*image\s*:\s*\"?([^\"#]+?)\"?\s*(#.*)?$)");
  static const std::regex re_res(R"(^\s*resolution\s*:\s*([-+0-9.eE]+))");
  static const std::regex re_org(R"(^\s*origin\s*:\s*\[\s*([-+0-9.eE]+)\s*,\s*([-+0-9.eE]+))");
  while (std::getline(f, line)) {
    std::smatch m;
    if (std::regex_search(line, m, re_img)) {mi.image = m[1];}
    if (std::regex_search(line, m, re_res)) {mi.res = std::stod(m[1]);}
    if (std::regex_search(line, m, re_org)) {mi.ox = std::stod(m[1]); mi.oy = std::stod(m[2]);}
  }
  if (mi.image.empty()) {mi.err = "file bản đồ không có dòng image:"; return mi;}
  std::string img = mi.image;
  if (img[0] != '/') {
    const auto s = yaml_path.rfind('/');
    img = (s == std::string::npos ? std::string(".") : yaml_path.substr(0, s)) + "/" + img;
  }
  std::ifstream p(img, std::ios::binary);
  if (!p) {mi.err = "không mở được ảnh bản đồ " + img; return mi;}
  // P5 / P2: magic, (chú thích #), rộng, cao
  std::string tok;
  std::vector<int> nums;
  while (p >> tok && nums.size() < 3) {
    if (tok[0] == '#') {std::getline(p, tok); continue;}
    if (tok == "P5" || tok == "P2") {continue;}
    try {nums.push_back(std::stoi(tok));} catch (...) {break;}
  }
  if (nums.size() < 2) {mi.err = "đọc không được kích thước ảnh " + img; return mi;}
  mi.w = nums[0];
  mi.h = nums[1];
  mi.ok = true;
  return mi;
}

}  // namespace agv
