#ifndef ARM_PARAM_H
#define ARM_PARAM_H

#include <string>

#include "utils/config_definition.h"

namespace tele_arm_driver {
/**
 * @brief 机械臂和电机配置加载器
 */
class ArmParam {
 public:
  /// @brief 智能指针类型定义
  typedef std::shared_ptr<ArmParam> Ptr;

  /**
   * @brief 创建机械臂配置加载器
   */
  ArmParam() = default;

  /**
   * @brief 获取机械臂基础参数
   * @return 机械臂基础配置的引用
   */
  const ArmBasicConfig& GetArmBasicParam() { return arm_config_; }

  /**
   * @brief 获取电机参数
   * @return 电机 ID 到电机配置的映射
   */
  const std::unordered_map<std::string, MotorInfo>& GetMotorsInfo() {
    return motors_;
  }

  /**
   * @brief 加载基本参数
   * @param _param_path 配置文件路径
   * @return 加载成功时返回 true
   */
  bool LoadBasicParams(const std::string& _param_path);

  /**
   * @brief 加载电机参数
   * @param _param_path 配置文件路径
   * @return 加载成功时返回 true
   */
  bool LoadMotorParams(const std::string& _param_path);

  /**
   * @brief 合并 CAN 总线配置（从 can_params 注入
   * frequency、inter_frame_delay_us 等）
   * @param _can_bus_param CAN 总线名称到配置的映射
   */
  void MergeCanBusConfig(
      const std::unordered_map<std::string, CanBusConfig>& _can_bus_param);

  /**
   * @brief 设置命令有效期（从 can_params 注入）
   * @param _max_command_age_ms 命令有效期，单位毫秒
   */
  void SetMaxCommandAgeMs(int _max_command_age_ms);

  /**
   * @brief 设置保持状态所需的真实 CAN 反馈最大年龄（从 can_params 注入）
   * @param _timeout_s 反馈最大年龄，单位秒
   */
  void SetHoldFeedbackTimeoutS(double _timeout_s);

 private:
  /// @brief 机械臂参数
  ArmBasicConfig arm_config_;
  /// @brief 电机参数集合
  std::unordered_map<std::string, MotorInfo> motors_;
};
}  // namespace tele_arm_driver

#endif
