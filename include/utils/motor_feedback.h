#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

#include <tele_arm_msgs/msg/actuator_state.hpp>
#include <tele_arm_msgs/msg/motor_state.hpp>

namespace tele_arm_driver {

/**
 * @brief 聚合真实 CAN 反馈，保留输出轴弧度、弧度每秒和牛米单位
 */
class MotorFeedback {
 public:
  /// @brief 反馈采样使用的单调时钟类型
  using Clock = std::chrono::steady_clock;
  /// @brief 单电机反馈消息类型
  using State = tele_arm_msgs::msg::ActuatorState;

 private:
  /**
   * @brief 单路反馈及其接收时间和序号
   */
  struct Sample {
    /// @brief 最近一次电机状态
    State state{};
    /// @brief 最近一次接收时间
    Clock::time_point receipt{};
    /// @brief 当前通道的采样序号
    std::uint64_t sequence{};
  };

 public:
  /**
   * @brief 创建指定机械臂的五路反馈聚合器
   * @param _arm_group 机械臂分组名称
   * @param _feedback_timeout_s 反馈超时阈值，单位秒
   * @param _arm_mode 聚合反馈使用的机械臂模式
   * @throws std::invalid_argument 分组、超时阈值或机械臂模式无效。
   */
  explicit MotorFeedback(const std::string& _arm_group,
                         double _feedback_timeout_s = 0.05,
                         std::uint8_t _arm_mode = 2);

  /**
   * @brief 获取运控接口使用的五个电机名称
   * @return 五个电机名称的固定数组
   */
  static const std::array<std::string, 5>& motor_names();

  /**
   * @brief 获取当前机械臂的五个电机 ID
   * @return 五个电机 ID 的固定数组
   */
  const std::array<std::string, 5>& motor_ids() const { return motor_ids_; }

  /**
   * @brief 记录一帧解码后的真实 CAN 反馈
   * @param _index 电机在五路反馈中的索引
   * @param _state 解码后的电机状态
   * @param _receipt 反馈接收时间
   * @details 内部持有 mutex_，可以与反馈生成并发调用。
   * @throws std::out_of_range 索引不在五路反馈范围内。
   */
  void Record(std::size_t _index, const State& _state,
              Clock::time_point _receipt);

  /**
   * @brief 五路采样均更新后生成聚合状态，并报告就绪后的故障或过期反馈
   * @param _now 当前时间
   * @return 可发布的聚合反馈；无故障且尚未就绪或样本未推进时返回空值。
   * @details 内部持有 mutex_；读取不会刷新真实 CAN 采样时间。
   */
  std::optional<tele_arm_msgs::msg::MotorState> Feedback(
      Clock::time_point _now);

 private:
  /// @brief 当前机械臂的五个电机 ID
  std::array<std::string, 5> motor_ids_;
  /// @brief 反馈超时阈值，单位秒
  double feedback_timeout_s_;
  /// @brief 聚合反馈使用的机械臂模式
  std::uint8_t arm_mode_;
  /// @brief 保护反馈采样和发布状态
  std::mutex mutex_;
  /// @brief 五路最近一次反馈
  std::array<Sample, 5> samples_{};
  /// @brief 五路最近一次已发布的采样序号
  std::array<std::uint64_t, 5> published_{};
  /// @brief 全局反馈采样序号
  std::uint64_t sequence_{};
  /// @brief 聚合反馈的时间戳，单位纳秒
  std::int64_t stamp_ns_{};
  /// @brief 五路反馈是否已经全部就绪
  bool ready_{};
};
}  // namespace tele_arm_driver
