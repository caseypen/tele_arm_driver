#include "params/params_factory.h"

#include <memory>
#include <utility>

#include "utils/logger.h"

namespace tele_arm_driver {

ParamsFactory& ParamsFactory::GetInstance() {
  static ParamsFactory instance;
  return instance;
}

void ParamsFactory::Init(const std::string& _config_path) {
  motor_config_file_ = _config_path + "/telearm_params.yaml";
  motion_config_file_ = _config_path + "/motion_interface_params.yaml";
}

bool ParamsFactory::LoadParams() {
  if (motor_config_file_.empty()) {
    LOG_ERROR("[ParamsFactory] Params file is empty");
    return false;
  }
  auto can_param = std::make_shared<CanParam>();
  if (!can_param->LoadParams(motor_config_file_)) {
    LOG_ERROR("[ParamsFactory] Failed to load CAN params from {}",
              motor_config_file_);
    return false;
  }
  LOG_INFO("[ParamsFactory] CAN params loaded from {}", motor_config_file_);

  auto arm_param = std::make_shared<ArmParam>();
  if (!arm_param->LoadBasicParams(motor_config_file_)) {
    LOG_ERROR("[ParamsFactory] Failed to load Arm basic params from {}",
              motor_config_file_);
    return false;
  }
  // 电机加载依赖已启用的 CAN 总线及其同名臂分组。
  arm_param->MergeCanBusConfig(can_param->GetCanBusParam());
  arm_param->SetMaxCommandAgeMs(can_param->GetMaxCommandAgeMs());
  if (!arm_param->LoadMotorParams(motor_config_file_)) {
    LOG_ERROR("[ParamsFactory] Failed to load Arm motor params from {}",
              motor_config_file_);
    return false;
  }
  LOG_INFO("[ParamsFactory] Arm params loaded from {}", motor_config_file_);

  auto motion_param = std::make_shared<MotionParam>();
  if (!motion_param->LoadParams(motion_config_file_)) return false;

  can_param_ = std::move(can_param);
  arm_param_ = std::move(arm_param);
  motion_param_ = std::move(motion_param);
  LOG_INFO("[ParamsFactory] 参数工厂初始化完成");
  return true;
}

}  // namespace tele_arm_driver
