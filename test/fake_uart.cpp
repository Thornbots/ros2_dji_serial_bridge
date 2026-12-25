// Copyright 2026 Thornbots
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// LD_PRELOAD shim: makes FAKE_UART_DEVICE's first FAKE_UART_DEAD_OPENS opens act
// like #58's ttyTHS1. Writes queue up to 4095 bytes, never drain, then return
// EAGAIN; RX is untouched. FAKE_UART_EAGAIN_AT=N fails only the Nth write.
// Closing with output still queued (a 30 s wait in the kernel) is reported.
#include <dlfcn.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace
{
std::atomic<int> uart_fd{-1};
std::atomic<int> opens{0};
std::atomic<int> queued{0};
std::atomic<int> writes{0};
std::atomic<bool> dead{false};

int setting(const char * name)
{
  const char * value = std::getenv(name);
  return value ? std::atoi(value) : 0;
}

template<typename Function>
Function real(const char * name)
{
  return reinterpret_cast<Function>(dlsym(RTLD_NEXT, name));
}

int open_uart(const char * symbol, const char * path, int flags, mode_t mode)
{
  const int fd = real<int (*)(const char *, int, ...)>(symbol)(path, flags, mode);
  const char * device = std::getenv("FAKE_UART_DEVICE");
  if (fd >= 0 && device && std::strcmp(path, device) == 0) {
    dead = ++opens <= setting("FAKE_UART_DEAD_OPENS");
    queued = 0;
    uart_fd = fd;
  }
  return fd;
}
}  // namespace

extern "C" int open(const char * path, int flags, ...)
{
  va_list args;
  va_start(args, flags);
  const mode_t mode = (flags & O_CREAT) ? va_arg(args, mode_t) : 0;
  va_end(args);
  return open_uart("open", path, flags, mode);
}

extern "C" int open64(const char * path, int flags, ...)
{
  va_list args;
  va_start(args, flags);
  const mode_t mode = (flags & O_CREAT) ? va_arg(args, mode_t) : 0;
  va_end(args);
  return open_uart("open64", path, flags, mode);
}

extern "C" ssize_t write(int fd, const void * data, size_t size)
{
  if (fd >= 0 && fd == uart_fd) {
    if (++writes == setting("FAKE_UART_EAGAIN_AT")) {
      errno = EAGAIN;
      return -1;
    }
    if (dead) {
      const int took = std::min(static_cast<int>(size), 4095 - queued.load());
      if (took == 0) {
        errno = EAGAIN;
        return -1;
      }
      queued += took;
      return took;
    }
  }
  return real<ssize_t (*)(int, const void *, size_t)>("write")(fd, data, size);
}

extern "C" int ioctl(int fd, unsigned long request, ...) noexcept  // NOLINT(runtime/int)
{
  va_list args;
  va_start(args, request);
  void * argument = va_arg(args, void *);
  va_end(args);
  if (fd >= 0 && fd == uart_fd && dead && request == TIOCOUTQ) {
    *static_cast<int *>(argument) = queued;
    return 0;
  }
  return real<int (*)(int, unsigned long, ...)>("ioctl")(fd, request, argument);  // NOLINT
}

extern "C" int tcflush(int fd, int queue) noexcept
{
  if (fd == uart_fd && queue != TCIFLUSH) {queued = 0;}
  return real<int (*)(int, int)>("tcflush")(fd, queue);
}

extern "C" int close(int fd)
{
  if (fd >= 0 && fd == uart_fd) {
    if (queued > 0) {std::fputs("FAKE_UART: close would block\n", stderr);}
    uart_fd = -1;
  }
  return real<int (*)(int)>("close")(fd);
}
