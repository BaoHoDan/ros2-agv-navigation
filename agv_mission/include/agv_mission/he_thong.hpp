// Đọc thông số máy (Raspberry Pi / Linux): CPU tổng và từng lõi, nhiệt độ, RAM, tần số, tải, throttling,
// và các tiến trình ăn CPU nhiều nhất. Chỉ đọc /proc và /sys, không cần quyền root.
#pragma once

#include <dirent.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "agv_mission/common.hpp"

namespace agv
{

struct SysSample
{
  double cpu{0.0};                 // % toàn máy
  std::vector<double> cores;       // % từng lõi
  double temp_c{-1.0};             // °C, -1 = không đọc được
  double ram_used_mb{0.0}, ram_total_mb{0.0};
  double freq_mhz{-1.0};
  double load1{0.0};
  std::string throttled;           // "0x0" ... rỗng = không hỗ trợ
};

struct ProcUse
{
  std::string name;
  double cpu{0.0};                 // % của MỘT lõi (giống lệnh top)
};

class SysMonitor
{
public:
  SysMonitor()
  {
    hz_ = static_cast<double>(::sysconf(_SC_CLK_TCK));
    if (hz_ <= 0) {hz_ = 100.0;}
    // throttling: chỉ có khi máy có vcgencmd (gói libraspberrypi-bin)
    std::string out = run_cmd("vcgencmd get_throttled 2>/dev/null");
    has_vcgencmd_ = out.find("throttled=") != std::string::npos;
  }

  bool read(SysSample & s)
  {
    std::ifstream f("/proc/stat");
    if (!f) {return false;}
    std::string line;
    std::vector<std::array<unsigned long long, 2>> cur;   // (idle, total)
    while (std::getline(f, line)) {
      if (line.rfind("cpu", 0) != 0) {break;}
      std::istringstream is(line);
      std::string tag;
      is >> tag;
      unsigned long long v[8] = {0, 0, 0, 0, 0, 0, 0, 0};
      for (int i = 0; i < 8 && is >> v[i]; ++i) {}
      const unsigned long long idle = v[3] + v[4];
      unsigned long long total = 0;
      for (int i = 0; i < 8; ++i) {total += v[i];}
      cur.push_back({idle, total});
    }
    if (cur.empty()) {return false;}
    s.cores.clear();
    if (prev_.size() == cur.size()) {
      for (size_t i = 0; i < cur.size(); ++i) {
        const double di = static_cast<double>(cur[i][0] - prev_[i][0]);
        const double dt = static_cast<double>(cur[i][1] - prev_[i][1]);
        const double u = dt > 0 ? 100.0 * (1.0 - di / dt) : 0.0;
        if (i == 0) {s.cpu = u;} else {s.cores.push_back(u);}
      }
    }
    prev_ = cur;
    s.temp_c = read_num("/sys/class/thermal/thermal_zone0/temp", -1000.0) / 1000.0;
    if (s.temp_c < -0.5) {s.temp_c = -1.0;}
    s.freq_mhz = read_num("/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq", -1000.0) / 1000.0;
    if (s.freq_mhz < 0) {s.freq_mhz = -1.0;}
    {
      std::ifstream m("/proc/meminfo");
      std::string k;
      double v = 0, total = 0, avail = -1;
      std::string unit;
      while (m >> k >> v >> unit) {
        if (k == "MemTotal:") {total = v;}
        if (k == "MemAvailable:") {avail = v;}
      }
      s.ram_total_mb = total / 1024.0;
      s.ram_used_mb = avail >= 0 ? (total - avail) / 1024.0 : 0.0;
    }
    {
      std::ifstream la("/proc/loadavg");
      la >> s.load1;
    }
    if (has_vcgencmd_ && now_s() - last_throttle_t_ > 10.0) {
      last_throttle_t_ = now_s();
      std::string out = run_cmd("vcgencmd get_throttled 2>/dev/null");
      const auto p = out.find('=');
      throttled_ = p == std::string::npos ? "" : out.substr(p + 1);
      while (!throttled_.empty() && (throttled_.back() == '\n' || throttled_.back() == ' ')) {throttled_.pop_back();}
    }
    s.throttled = throttled_;
    return true;
  }

  // Tiến trình ăn CPU nhiều nhất kể từ lần gọi trước.
  std::vector<ProcUse> top_procs(size_t n)
  {
    std::vector<ProcUse> out;
    const double t = now_s();
    std::map<int, unsigned long long> cur;
    DIR * d = ::opendir("/proc");
    if (!d) {return out;}
    while (dirent * e = ::readdir(d)) {
      const std::string name = e->d_name;
      if (name.empty() || !std::all_of(name.begin(), name.end(), ::isdigit)) {continue;}
      const int pid = std::stoi(name);
      std::ifstream f("/proc/" + name + "/stat");
      std::string line;
      if (!std::getline(f, line)) {continue;}
      const auto rp = line.rfind(')');
      if (rp == std::string::npos) {continue;}
      std::istringstream is(line.substr(rp + 2));
      std::vector<std::string> fl;
      std::string tok;
      while (is >> tok && fl.size() < 13) {fl.push_back(tok);}
      if (fl.size() < 13) {continue;}
      cur[pid] = std::stoull(fl[11]) + std::stoull(fl[12]);
    }
    ::closedir(d);
    const double dt = t - prev_proc_t_;
    if (prev_proc_t_ > 0 && dt > 0.2) {
      std::vector<std::pair<double, int>> use;
      for (const auto & [pid, ticks] : cur) {
        const auto it = prev_proc_.find(pid);
        if (it == prev_proc_.end() || ticks < it->second) {continue;}
        const double pct = 100.0 * static_cast<double>(ticks - it->second) / (hz_ * dt);
        if (pct >= 1.0) {use.push_back({pct, pid});}
      }
      std::sort(use.rbegin(), use.rend());
      for (size_t i = 0; i < use.size() && i < n; ++i) {
        out.push_back({proc_name(use[i].second), use[i].first});
      }
    }
    prev_proc_ = cur;
    prev_proc_t_ = t;
    return out;
  }

  bool has_throttle_info() const {return has_vcgencmd_;}

private:
  static double read_num(const char * path, double fallback)
  {
    std::ifstream f(path);
    double v = fallback;
    if (f) {f >> v;}
    return f ? v : fallback;
  }

  static std::string run_cmd(const char * cmd)
  {
    std::string out;
    FILE * p = ::popen(cmd, "r");
    if (!p) {return out;}
    char buf[256];
    while (std::fgets(buf, sizeof(buf), p)) {out += buf;}
    ::pclose(p);
    return out;
  }

  // Tên dễ hiểu: node ROS (__node:=...), "ros2 launch ...", tên chương trình.
  static std::string proc_name(int pid)
  {
    std::ifstream f("/proc/" + std::to_string(pid) + "/cmdline", std::ios::binary);
    std::string raw((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    std::vector<std::string> args;
    std::string cur;
    for (char c : raw) {
      if (c == '\0') {args.push_back(cur); cur.clear();} else {cur += c;}
    }
    if (!cur.empty()) {args.push_back(cur);}
    auto base = [](const std::string & p) {
        const auto s = p.rfind('/');
        return s == std::string::npos ? p : p.substr(s + 1);
      };
    std::string name;
    for (const auto & a : args) {
      if (a.rfind("__node:=", 0) == 0) {name = a.substr(8); break;}
    }
    if (name.empty() && !args.empty()) {
      name = base(args[0]);
      if (name.rfind("python", 0) == 0 && args.size() > 1) {
        name = base(args[1]);
        if (name == "ros2" && args.size() > 3) {name += " " + args[2] + " " + base(args[3]);}
      }
      if (name == "component_container_isolated" || name == "component_container") {name = "nav2 (" + name + ")";}
    }
    if (name.empty()) {
      std::ifstream c("/proc/" + std::to_string(pid) + "/comm");
      std::getline(c, name);
    }
    if (name.size() > 28) {name = name.substr(0, 28);}
    return name;
  }

  std::vector<std::array<unsigned long long, 2>> prev_;
  std::map<int, unsigned long long> prev_proc_;
  double prev_proc_t_{0.0}, hz_{100.0}, last_throttle_t_{-100.0};
  bool has_vcgencmd_{false};
  std::string throttled_;
};

}  // namespace agv
