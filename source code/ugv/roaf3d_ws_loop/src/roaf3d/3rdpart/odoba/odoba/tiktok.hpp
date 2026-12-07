#pragma once

#ifdef DEBUG_INFO
#include <chrono>
struct tiktok
{
  void tik() { st = std::chrono::steady_clock::now(); }

  void tok() { et = std::chrono::steady_clock::now(); }

  int64_t time() {
    return std::chrono::nanoseconds(et - st).count();
  }

private:
  std::chrono::time_point<std::chrono::steady_clock> st;
  std::chrono::time_point<std::chrono::steady_clock> et;
};
#else
struct tiktok {
  void tik() {}
  void tok() {}
  int time() {return 0;}
};
#endif