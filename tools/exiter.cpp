#include "exiter.hpp"

#include <atomic>
#include <csignal>
#include <stdexcept>

namespace tools
{
volatile std::sig_atomic_t exit_ = 0;
std::atomic<bool> requested_{false};
bool exiter_inited_ = false;

Exiter::Exiter()
{
  if (exiter_inited_) throw std::runtime_error("Multiple Exiter instances!");
  auto handler = [](int) { exit_ = true; };
  std::signal(SIGINT, handler);
  std::signal(SIGTERM, handler);
  exiter_inited_ = true;
}

bool Exiter::exit() const { return exit_ || requested_.load(); }
void Exiter::request_exit() { requested_.store(true); }

}  // namespace tools