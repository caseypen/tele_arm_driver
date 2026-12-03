#ifndef CAN_PARAM_H
#define CAN_PARAM_H

#include "utils/config_definition.h"

namespace tele_arm_driver {

/**
 * @brief CAN 总线与安全参数加载器
 */
class CanParam {
 public:
  /// @brief 智能指针类型定义
  typedef std::shared_ptr<CanParam> Ptr;

  /**
   * @brief 创建 CAN 参数加载器
   */
  CanParam() = default;

  /**
   * @brief 获取 CAN 总线参数
   * @return CAN 总线名称到配置的映射
   */
  const std::unordered_map<std::string, CanBusConfig>& GetCanBusParam() const {
    return can_params_map_;
  }

  /**
   * @brief 获取超时后自动失能开关
   * @return 启用自动失能时返回 true
   */
  bool GetAutoDisableOnTimeout() const { return auto_disable_on_timeout_flag_; }

  /**
   * @brief 获取命令最大有效时间
   * @return 命令有效期，单位毫秒
   */
  int GetMaxCommandAgeMs() const { return max_command_age_ms_; }

  /**
   * @brief 获取保持状态所需的真实 CAN 反馈最大年龄
   * @return 反馈超时，单位秒
   */
  double GetHoldFeedbackTimeoutS() const { return hold_feedback_timeout_s_; }

  /**
   * @brief 从配置文件加载 CAN 和安全参数
   * @param _param_path 配置文件路径
   * @return 加载成功时返回 true
   */
  bool LoadParams(const std::string _param_path);

 private:
  /// @brief CAN 总线名称到硬件配置的映射
  std::unordered_map<std::string, tele_arm_driver::CanBusConfig>
      can_params_map_;
  /// @brief 超时后是否自动失能
  bool auto_disable_on_timeout_flag_ = false;
  /// @brief 命令最大有效时间，单位毫秒
  int max_command_age_ms_ = 100;
  /// @brief 保持状态所需的真实 CAN 反馈最大年龄，单位秒
  double hold_feedback_timeout_s_ = 0.05;
};
}  // namespace tele_arm_driver

#endif
