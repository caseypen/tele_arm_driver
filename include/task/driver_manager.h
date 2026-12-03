#ifndef DRIVER_MANAGER_H
#define DRIVER_MANAGER_H

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <unordered_map>

#include "task/arm_driver_task.h"

namespace tele_arm_driver {

/**
 * @brief 管理 CAN 总线与驱动任务生命周期
 */
class DriverManager {
 public:
  /**
   * @brief 创建驱动管理器
   */
  DriverManager();

  /**
   * @brief 停止并销毁驱动任务
   */
  ~DriverManager();

  /**
   * @brief 设置 ROS 节点
   * @param _node 驱动使用的 ROS 节点
   */
  void SetNode(rclcpp::Node::SharedPtr _node) { node_ = _node; }

  /**
   * @brief 初始化 CAN 总线和驱动任务
   * @throws std::runtime_error CAN 总线初始化失败。
   */
  void Initialize();

  /**
   * @brief 启动驱动任务
   */
  void StartAllTasks();

  /**
   * @brief 停止驱动任务
   */
  void StopAllTasks();

 private:
  /**
   * @brief 根据配置创建并初始化 CAN 总线
   * @return 全部总线初始化成功时返回 true
   */
  bool InitializeCanBuses();

 private:
  /// @brief 驱动使用的 ROS 节点
  rclcpp::Node::SharedPtr node_;

  /// @brief 驱动主任务
  std::shared_ptr<ArmDriverTask> arm_task_;
  /// @brief 管理器持有的 CAN 总线实例
  std::unordered_map<std::string, std::unique_ptr<damiao_canbus::CANBus>>
      manager_can_buses_;
};
}  // namespace tele_arm_driver

#endif
