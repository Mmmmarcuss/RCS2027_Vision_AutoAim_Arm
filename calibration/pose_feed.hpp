#pragma once
#include <cerrno>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

// One optional viewer. Never wait for it on the capture path.
class PoseFeed {
  sockaddr_un addr{AF_UNIX, "build/handeye.sock"};
  int server = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  int viewer = -1;
 public:
  PoseFeed() {
    if (server < 0) return;
    unlink(addr.sun_path);
    if (bind(server, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) ||
        chmod(addr.sun_path, 0600) || listen(server, 1)) {
      close(server);
      server = -1;
    }
  }
  void publish(const void* bytes, size_t n) {
    if (server < 0) return;
    int next = accept4(server, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
    if (next >= 0) {
      if (viewer >= 0) close(viewer);
      viewer = next;
    }
    if (viewer >= 0 && send(viewer, bytes, n, MSG_NOSIGNAL) < 0) {
      close(viewer);
      viewer = -1;
    }
  }
  ~PoseFeed() {
    if (viewer >= 0) close(viewer);
    if (server >= 0) { close(server); unlink(addr.sun_path); }
  }
};
