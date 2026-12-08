// Tiện ích chung cho agv_mission.
#pragma once

#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <mutex>
#include <string>
#include <thread>

#include "geometry_msgs/msg/quaternion.hpp"

namespace agv
{

inline double now_s()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline void sleep_s(double s) {std::this_thread::sleep_for(std::chrono::duration<double>(s));}

inline std::string expand(const std::string & p)
{
  if (!p.empty() && p[0] == '~') {
    const char * h = std::getenv("HOME");
    return std::string(h ? h : "") + p.substr(1);
  }
  return p;
}

inline std::string stamp_str(const char * f = "%Y%m%d_%H%M%S")
{
  std::time_t t = std::time(nullptr);
  char buf[64];
  std::strftime(buf, sizeof(buf), f, std::localtime(&t));
  return buf;
}

inline std::string fmt(const char * f, ...)
{
  char buf[512];
  va_list ap;
  va_start(ap, f);
  std::vsnprintf(buf, sizeof(buf), f, ap);
  va_end(ap);
  return buf;
}

inline double wrap(double a)
{
  while (a > M_PI) {a -= 2.0 * M_PI;}
  while (a < -M_PI) {a += 2.0 * M_PI;}
  return a;
}

inline double deg(double r) {return r * 180.0 / M_PI;}

inline double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

struct Pose2
{
  double x{0.0}, y{0.0}, yaw{0.0};
};

// In ra màn hình từ nhiều luồng mà không bị xen chữ.
inline std::mutex & out_mutex()
{
  static std::mutex m;
  return m;
}

inline void say(const std::string & s)
{
  std::lock_guard<std::mutex> lk(out_mutex());
  std::fputs((s + "\n").c_str(), stdout);
  std::fflush(stdout);
}

}  // namespace agv
