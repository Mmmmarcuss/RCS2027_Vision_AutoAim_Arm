#include "io/rm27/protocol.hpp"
#include <cerrno>
#include <ctime>
#include <cstdio>
#include <csignal>
#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>

static volatile sig_atomic_t stopped = 0;
static void stop(int) { stopped = 1; }

static bool configure(int fd, termios &saved) {
  if (tcgetattr(fd, &saved)) return false;
  auto cfg = saved;
  cfmakeraw(&cfg);
  cfg.c_cflag &= ~(CSTOPB | CRTSCTS);
  cfg.c_cflag |= CLOCAL | CREAD;
  cfsetspeed(&cfg, B460800);
  return tcsetattr(fd, TCSANOW, &cfg) == 0;
}

int main(int argc, char **argv) {
  const char *port = argc > 1 ? argv[1] : "/dev/gimbal";
  const bool shared = std::strcmp(port, "--stdin") == 0;
  int fd = shared ? STDIN_FILENO : open(port, O_RDONLY | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) { perror(port); return 1; }
  if (flock(fd, LOCK_EX | LOCK_NB)) { perror("串口占用"); return 1; }
  termios saved{};
  for (int sig : {SIGINT, SIGHUP, SIGTERM}) signal(sig, stop);
  if (!shared && !configure(fd,saved)) { perror("tcsetattr"); return 1; }

  rm27::Parser parser;
  pollfd input{fd, POLLIN, 0};
  signal(SIGPIPE, SIG_IGN);
  while (!stopped && !ferror(stdout)) {
    int ready = poll(&input, 1, 100);
    if (ready < 0 && errno == EINTR) continue;
    if (ready < 0 || (input.revents & (POLLHUP | POLLERR | POLLNVAL))) break;
    if (!ready) continue;
    rm27::Byte bytes[4096];
    auto n = read(fd, bytes, sizeof bytes);
    if (n < 0 && (errno == EAGAIN || errno == EINTR)) continue;
    if (n <= 0) break;
    parser.feed_raw(bytes, n, [&](const rm27::Feedback &f, const rm27::Byte *p, size_t len) {
      timespec t{};
      clock_gettime(CLOCK_REALTIME, &t);
      printf("%lld.%06ld,%02X%02X,%u,%u,%u,%u,%u,%.9g,%.9g,%.9g,%.9g,%u,%u,%u,%u,%04X,%d,",
             (long long)t.tv_sec,t.tv_nsec/1000,p[0],p[1],p[2],p[3],f.seq,rm27::u16(p+6),
             f.stamp,f.yaw,-f.pitch,f.roll,f.speed,f.mode,f.color,p[30],p[31],
             rm27::u16(p+len-2),f.pose_ok());
      for (size_t i=0; i<len; ++i) printf("%02X",p[i]);
      putchar('\n');
    });
    printf("#%llu,%llu\n",(unsigned long long)parser.bad_crc,(unsigned long long)parser.malformed);
    fflush(stdout);
  }
  if (!shared) tcsetattr(fd, TCSANOW, &saved);
  close(fd);
  return stopped ? 0 : 1;
}
