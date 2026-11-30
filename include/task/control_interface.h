#ifndef CONTROL_INTERFACE_H
#define CONTROL_INTERFACE_H

#include <array>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <tele_arm_msgs/msg/gripper_position_command.hpp>
#include <tele_arm_msgs/msg/motor_state.hpp>
#include <tele_arm_msgs/msg/motor_velocity_command.hpp>

#include "params/motion_param.h"
#include "utils/config_definition.h"
#include "utils/motor_feedback.h"

namespace tele_arm_driver {

/**
 * @brief 提供电机访问与命令发送的驱动任务。
 */
class ArmDriverTask;

/**
 * @brief 将驱动电机接入运控命令和反馈话题
 */
class ControlInterface {
 public:
  /**
   * @brief 创建运控接口
   * @param _driver 提供电机访问和命令缓存的驱动任务
   * @param _config 已加载并校验的运控配置
   * @details 借用 _driver；驱动必须覆盖本接口及其 ROS 回调的生命周期。
   */
  ControlInterface(ArmDriverTask& _driver, MotionInterfaceConfig _config);

  /**
   * @brief 校验所选电机并注册运控话题
   * @throws std::invalid_argument 电机缺失、设备为空或初始模式不匹配。
   */
  void Initialize();

  /**
   * @brief 获取当前适配的机械臂分组
   * @return head_arm 或 tail_arm
   */
  const std::string& arm_group() const { return config_.arm_group; }

  /**
   * @brief 查询所选机械臂是否使用 MIT 模式
   * @return MIT 模式时返回 true
   */
  bool mit_mode() const { return mit_mode_; }

  /**
   * @brief 查询电机是否属于运控反馈的五电机集合
   * @param _motor_id 电机 ID
   * @return 属于所选机械臂或夹爪时返回 true
   */
  bool ContainsMotor(const std::string& _motor_id) const;

  /**
   * @brief 接收驱动统一 CAN 回调中的真实电机状态。
   * @param _motor_id 电机 ID。
   * @param _state 真实 CAN 反馈转换得到的状态。
   * @param _receipt CAN 反馈的单调时钟接收时刻。
   * @details Initialize 成功后使用；采样写入由 MotorFeedback 内部加锁。
   */
  void RecordFeedback(const std::string& _motor_id,
                      const tele_arm_msgs::msg::ActuatorState& _state,
                      MotorFeedback::Clock::time_point _receipt);

  /**
   * @brief 发布新的聚合反馈或故障状态
   */
  void PublishFeedback();

 private:
  /**
   * @brief 检查四个关节和夹爪的设备与初始模式
   * @return 按 j1 至 j4、夹爪顺序排列的电机配置
   * @throws std::invalid_argument 电机缺失、设备为空或初始模式不匹配。
   */
  std::array<MotorInfo*, 5> ValidateMotors();

  /**
   * @brief 注册聚合状态发布器和两路命令订阅器
   * @param _topic_prefix 以斜杠结尾的运控话题前缀
   */
  void RegisterTopics(const std::string& _topic_prefix);

  /**
   * @brief 校验四路速度命令并更新驱动命令缓存
   * @param _input 运控速度命令
   * @return 命令完整且入队成功时返回 true
   */
  bool QueueMotorVelocities(
      const tele_arm_msgs::msg::MotorVelocityCommand& _input);

  /**
   * @brief 转换夹爪位置命令并更新驱动命令缓存
   * @param _input 夹爪位置命令
   * @return 位置有效时返回 true
   */
  bool QueueGripperPosition(
      const tele_arm_msgs::msg::GripperPositionCommand& _input);

 private:
  /// @brief 借用的驱动任务，生命周期必须覆盖本接口及其回调。
  ArmDriverTask& driver_;
  /// @brief 运控参数副本
  MotionInterfaceConfig config_;
  /// @brief 所选机械臂的启动模式
  bool mit_mode_ = false;
  /// @brief 五电机 CAN 反馈聚合器
  std::unique_ptr<MotorFeedback> feedback_;
  /// @brief 聚合反馈发布器
  rclcpp::Publisher<tele_arm_msgs::msg::MotorState>::SharedPtr state_pub_;
  /// @brief 四关节速度命令订阅器
  rclcpp::Subscription<tele_arm_msgs::msg::MotorVelocityCommand>::SharedPtr
      velocity_sub_;
  /// @brief 夹爪位置命令订阅器
  rclcpp::Subscription<tele_arm_msgs::msg::GripperPositionCommand>::SharedPtr
      gripper_sub_;
};

}  // namespace tele_arm_driver

#endif
