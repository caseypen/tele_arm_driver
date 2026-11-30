#ifndef PARAMS_FACTORY
#define PARAMS_FACTORY

#include <string>

#include "params/arm_param.h"
#include "params/can_param.h"
#include "params/motion_param.h"

namespace tele_arm_driver {

/**
 * @brief 统一管理机械臂与 CAN 配置的单例
 */
class ParamsFactory {
 public:
  /**
   * @brief 获取配置工厂单例
   * @return 配置工厂单例的引用
   */
  static ParamsFactory& GetInstance();

  /**
   * @brief 禁止复制配置工厂
   * @param _other 复制来源
   */
  ParamsFactory(const ParamsFactory& _other) = delete;

  /**
   * @brief 禁止赋值配置工厂
   * @param _other 赋值来源
   * @return 当前配置工厂的引用
   */
  ParamsFactory& operator=(const ParamsFactory& _other) = delete;

  /**
   * @brief 设置配置目录
   * @param _config_path 配置目录路径
   */
  void Init(const std::string& _config_path);

  /**
   * @brief 加载电机、CAN 与运控参数
   * @return 加载成功时返回 true
   */
  bool LoadParams();

  /**
   * @brief 获取机械臂参数对象
   * @return 机械臂参数对象的智能指针引用
   */
  const ArmParam::Ptr& GetArmParamPtr() const { return arm_param_; }

  /**
   * @brief 获取 CAN 参数对象
   * @return CAN 参数对象的智能指针引用
   */
  const CanParam::Ptr& GetCanParamPtr() const { return can_param_; }

  /**
   * @brief 获取运控参数对象。
   * @return 运控参数对象的智能指针引用。
   */
  const MotionParam::Ptr& GetMotionParamPtr() const { return motion_param_; }

 private:
  /**
   * @brief 创建配置工厂单例
   */
  ParamsFactory() = default;

  /// @brief CAN 和电机共用的配置文件路径。
  std::string motor_config_file_;
  /// @brief 运控接口配置文件路径。
  std::string motion_config_file_;

  /// @brief 机械臂参数对象
  ArmParam::Ptr arm_param_;
  /// @brief CAN 参数对象
  CanParam::Ptr can_param_;
  /// @brief 运控参数对象。
  MotionParam::Ptr motion_param_;
};

/**
 * @brief 获取全局机械臂参数
 * @return 机械臂参数对象的引用
 */
inline ArmParam& GetArmParams() {
  return *ParamsFactory::GetInstance().GetArmParamPtr();
}

/**
 * @brief 获取全局 CAN 参数
 * @return CAN 参数对象的引用
 */
inline CanParam& GetCanParams() {
  return *ParamsFactory::GetInstance().GetCanParamPtr();
}

/**
 * @brief 获取已加载的全局运控配置。
 * @return 运控配置的只读引用，重新加载参数后需重新获取。
 * @details 调用前须由 ParamsFactory::LoadParams 成功加载参数。
 */
inline const MotionInterfaceConfigs& GetMotionParams() {
  return ParamsFactory::GetInstance().GetMotionParamPtr()->GetConfig();
}

}  // namespace tele_arm_driver

#endif
