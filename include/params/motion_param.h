#ifndef MOTION_PARAM_H
#define MOTION_PARAM_H

#include <memory>
#include <string>
#include <vector>

namespace tele_arm_driver {

/**
 * @brief 单臂运控话题适配与反馈聚合配置
 */
struct MotionInterfaceConfig {
  /// @brief 是否启用运控接口
  bool enabled = false;
  /// @brief 运控话题的绝对 ROS 命名空间
  std::string namespace_name;
  /// @brief 适配的机械臂分组，head_arm 或 tail_arm
  std::string arm_group;
  /// @brief 五电机反馈判定超时，单位秒；由共享配置填充
  double feedback_timeout_s = 0.0;
  /// @brief 夹爪力位命令的速度上限
  double gripper_velocity_limit = 0.0;
  /// @brief 夹爪力位命令的归一化电流上限，范围 (0, 1]
  double gripper_current_limit = 0.0;
};

/**
 * @brief 双臂运控适配配置，含共享参数与各启用臂的配置
 */
struct MotionInterfaceConfigs {
  /// @brief 反馈判定超时，单位秒；原生 MIT 与位置保持同样使用该值
  double feedback_timeout_s = 0.05;
  /// @brief 已启用的机械臂配置，按 head_arm 在前、tail_arm 在后排列
  std::vector<MotionInterfaceConfig> arms;
};

/**
 * @brief 加载并校验运控参数文件
 */
class MotionParam {
 public:
  /// @brief 运控参数加载器智能指针类型
  using Ptr = std::shared_ptr<MotionParam>;

  /**
   * @brief 加载配置文件中的 motion_interface 节点
   * @param _file_path 运控参数文件路径
   * @return 加载且校验成功时返回 true
   */
  bool LoadParams(const std::string& _file_path);

  /**
   * @brief 获取已加载的运控配置
   * @return 运控配置的只读引用
   */
  const MotionInterfaceConfigs& GetConfig() const { return config_; }

 private:
  /// @brief 已加载的运控配置
  MotionInterfaceConfigs config_;
};

}  // namespace tele_arm_driver

#endif
