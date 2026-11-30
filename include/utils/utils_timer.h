#ifndef UTILS_TIMER_H
#define UTILS_TIMER_H

#include <chrono>
#include <thread>

/**
 * @brief 睡眠至目标时间附近，再短暂自旋以对齐目标时间
 * @param _target_time 目标单调时钟时间
 * @param _spin_window 目标时间前预留的自旋窗口
 */
inline void WaitUntilWithSpin(
    const std::chrono::steady_clock::time_point& _target_time,
    const std::chrono::microseconds _spin_window) {
  auto now = std::chrono::steady_clock::now();
  if (_target_time <= now) {
    return;
  }

  if (_target_time > now + _spin_window) {
    std::this_thread::sleep_until(_target_time - _spin_window);
  }
  while (std::chrono::steady_clock::now() < _target_time) {
    // busy-wait for sub-millisecond alignment
  }
}

#endif
