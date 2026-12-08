// Chạy các lệnh con (ros2 launch ...) ở nền, ghi log ra file; dừng gọn khi xong hoặc khi chương trình chết.
#pragma once

#include <fcntl.h>
#include <signal.h>
#include <sys/prctl.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <deque>
#include <fstream>
#include <string>
#include <vector>

#include "agv_mission/common.hpp"

namespace agv
{

struct Child
{
  std::string name;
  std::string log;          // rỗng = dùng chung terminal (chạy tiền cảnh)
  std::vector<std::string> args;
  pid_t pid{-1};
  bool exited{false};
  int status{0};
};

// Nền: tiến trình mới có nhóm riêng (Ctrl+C ở terminal không đến thẳng nó), stdout/stderr -> file log.
// Tiền cảnh (log rỗng): dùng chung terminal để người vận hành gõ được (vd. explorer hỏi OK).
// Cả hai: nếu chương trình này chết bất ngờ, tiến trình con nhận SIGINT và tự tắt.
inline bool spawn(Child & c)
{
  if (c.args.empty()) {return false;}
  std::vector<char *> av;
  for (auto & a : c.args) {av.push_back(const_cast<char *>(a.c_str()));}
  av.push_back(nullptr);
  const bool bg = !c.log.empty();
  const pid_t parent = ::getpid();
  const pid_t pid = ::fork();
  if (pid < 0) {return false;}
  if (pid == 0) {
    if (bg) {::setsid();}
    ::prctl(PR_SET_PDEATHSIG, SIGINT);
    if (::getppid() != parent) {::_exit(126);}
    ::signal(SIGINT, SIG_DFL);
    ::signal(SIGTERM, SIG_DFL);
    if (bg) {
      const int fd = ::open(c.log.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0644);
      const int nul = ::open("/dev/null", O_RDONLY);
      if (nul >= 0) {::dup2(nul, 0);}
      if (fd >= 0) {::dup2(fd, 1); ::dup2(fd, 2);}
    }
    ::execvp(av[0], av.data());
    ::_exit(127);
  }
  c.pid = pid;
  c.exited = false;
  return true;
}

inline bool alive(Child & c)
{
  if (c.pid <= 0 || c.exited) {return false;}
  int st = 0;
  const pid_t r = ::waitpid(c.pid, &st, WNOHANG);
  if (r == c.pid) {c.exited = true; c.status = st; return false;}
  return true;
}

// Dừng như bấm Ctrl+C (SIGINT cả nhóm), chờ; quá giờ thì SIGTERM rồi SIGKILL.
inline void stop(Child & c, double timeout = 15.0)
{
  if (!alive(c)) {return;}
  const bool bg = !c.log.empty();
  auto sig = [&](int s) {
      if (bg) {::kill(-c.pid, s);} else {::kill(c.pid, s);}
    };
  sig(SIGINT);
  double t_end = now_s() + timeout;
  while (alive(c) && now_s() < t_end) {sleep_s(0.1);}
  if (!alive(c)) {return;}
  sig(SIGTERM);
  t_end = now_s() + 4.0;
  while (alive(c) && now_s() < t_end) {sleep_s(0.1);}
  if (!alive(c)) {return;}
  sig(SIGKILL);
  int st = 0;
  ::waitpid(c.pid, &st, 0);
  c.exited = true;
  c.status = st;
}

inline std::string tail_file(const std::string & path, size_t n)
{
  std::ifstream f(path);
  std::deque<std::string> q;
  std::string line;
  while (std::getline(f, line)) {
    q.push_back(line);
    if (q.size() > n) {q.pop_front();}
  }
  std::string out;
  for (const auto & l : q) {out += "    " + l + "\n";}
  return out;
}

inline std::string join(const std::vector<std::string> & v)
{
  std::string s;
  for (const auto & a : v) {s += (s.empty() ? "" : " ") + a;}
  return s;
}

}  // namespace agv
