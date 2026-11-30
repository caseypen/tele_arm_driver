#include "utils/motor_feedback.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <tele_arm_msgs/msg/driver_status.hpp>

namespace tele_arm_driver {
namespace {
/// @brief 运控协议固定的五路电机名称，顺序与反馈数组一致。
const std::array<std::string, 5> kNames{"motor1", "motor2", "extension_motor",
                                        "motor5", "gripper_motor"};

/**
 * @brief 将 ROS 时间戳转换为纳秒。
 * @param _value 原始 ROS 时间戳。
 * @return 非负纳秒值；秒为负或纳秒字段越界时返回 -1。
 */
std::int64_t Stamp(const builtin_interfaces::msg::Time& _value) {
  if (_value.sec < 0 || _value.nanosec >= 1000000000u) return -1;
  return static_cast<std::int64_t>(_value.sec) * 1000000000LL + _value.nanosec;
}
}  // namespace

MotorFeedback::MotorFeedback(const std::string& _arm_group,
                             double _feedback_timeout_s, std::uint8_t _arm_mode)
    : feedback_timeout_s_(_feedback_timeout_s), arm_mode_(_arm_mode) {
  if (arm_mode_ != 2 && arm_mode_ != 4)
    throw std::invalid_argument("Native arm mode must be velocity or MIT");
  if (_arm_group != "head_arm" && _arm_group != "tail_arm")
    throw std::invalid_argument("arm group must be head_arm or tail_arm");
  if (!std::isfinite(feedback_timeout_s_) || feedback_timeout_s_ <= 0)
    throw std::invalid_argument("Invalid motor feedback timeout");
  const std::array<std::string, 5> suffixes{"_j1", "_j2", "_j3", "_j4",
                                            "_gripper"};
  for (std::size_t i = 0; i < motor_ids_.size(); ++i)
    motor_ids_[i] = _arm_group + suffixes[i];
}

const std::array<std::string, 5>& MotorFeedback::motor_names() {
  return kNames;
}

void MotorFeedback::Record(std::size_t _index, const State& _state,
                           Clock::time_point _receipt) {
  std::lock_guard<std::mutex> lock(mutex_);
  auto& sample = samples_.at(_index);
  sample.state = _state;
  sample.receipt = _receipt;
  ++sample.sequence;
}

std::optional<tele_arm_msgs::msg::MotorState> MotorFeedback::Feedback(
    Clock::time_point _now) {
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& sample : samples_)
    if (sample.sequence) _now = std::max(_now, sample.receipt);
  tele_arm_msgs::msg::MotorState result;
  result.motor_names.assign(kNames.begin(), kNames.end());
  bool complete = true, healthy = true, advanced = true, fault = false;
  auto oldest_stamp = std::numeric_limits<std::int64_t>::max();
  for (std::size_t i = 0; i < samples_.size(); ++i) {
    const auto& sample = samples_[i];
    const auto& state = sample.state;
    complete &= sample.sequence != 0;
    advanced &= sample.sequence > published_[i];
    const double age =
        std::chrono::duration<double>(_now - sample.receipt).count();
    const auto stamp = Stamp(state.header.stamp);
    const bool finite = std::isfinite(state.position) &&
                        std::isfinite(state.velocity) &&
                        std::isfinite(state.torque);
    const bool identity = state.motor_id == motor_ids_[i];
    // Gripper uses the already validated torque-position mode (5).
    const bool mode = state.work_mode == (i == 4 ? 5 : arm_mode_);
    healthy &= finite && identity && mode && state.is_connected &&
               state.is_enabled && state.error_code == 0 && stamp > 0 &&
               age >= 0 && age < feedback_timeout_s_;
    if (sample.sequence)
      fault |= !finite || !identity || state.error_code != 0 || stamp <= 0;
    oldest_stamp = std::min(oldest_stamp, stamp);
    result.positions.push_back(state.position);
    result.velocities.push_back(state.velocity);
    result.efforts.push_back(state.torque);
  }
  if (fault || (ready_ && (!complete || !healthy))) {
    // 首次就绪后的失联或模式异常必须显式报告给上层控制器。
    result.valid = false;
    result.driver_state = tele_arm_msgs::msg::DriverStatus::FAULT;
    result.error_code = tele_arm_msgs::msg::DriverStatus::PHYSICS_FAULT;
    result.sample_id = sequence_;
    result.header.stamp.sec =
        static_cast<std::int32_t>(stamp_ns_ / 1000000000LL);
    result.header.stamp.nanosec = stamp_ns_ % 1000000000LL;
    return result;
  }
  if (!complete || !healthy || !advanced || oldest_stamp <= stamp_ns_)
    return std::nullopt;
  // 五路样本都推进后才递增 sample_id，重复发布不伪造新采样。
  ready_ = true;
  stamp_ns_ = oldest_stamp;
  result.header.stamp.sec = static_cast<std::int32_t>(stamp_ns_ / 1000000000LL);
  result.header.stamp.nanosec = stamp_ns_ % 1000000000LL;
  result.sample_id = ++sequence_;
  result.valid = true;
  result.driver_state = tele_arm_msgs::msg::DriverStatus::HOLDING;
  for (std::size_t i = 0; i < samples_.size(); ++i)
    published_[i] = samples_[i].sequence;
  return result;
}

}  // namespace tele_arm_driver
