#include "params/arm_param.h"

#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>

#include "utils/logger.h"
#include "utils/utils_yaml.h"

namespace tele_arm_driver {

bool ArmParam::LoadBasicParams(const std::string& _param_path) {
  LOG_INFO("[Arm Param] Loading parameters from {}", _param_path);

  try {
    YAML::Node config = YAML::LoadFile(_param_path);
    if (config.IsNull()) {
      LOG_ERROR("YAML文件加载失败，请检查路径！");
      return false;
    }
    // 加载ROS配置
    // 检查根节点是否存在
    if (!config["ros"]) {
      LOG_ERROR("YAML Error: Missing root key 'ros'");
      return false;
    }
    YAML::Node ros_node = config["ros"];
    if (!ros_node["topics"]) {
      LOG_ERROR("YAML Error: Missing key 'ros/topics'");
      return false;
    }
    YAML::Node topics_node = ros_node["topics"];
    // 电机控制话题
    utils::YamlRead<std::string>(topics_node, "motor_command",
                                 arm_config_.motor_command_topic,
                                 "/telearm/motor_cmd");
    utils::YamlRead<std::string>(topics_node, "head_arm_cmd",
                                 arm_config_.head_arm_cmd_topic,
                                 "/telearm/head_arm/motor_cmd");
    utils::YamlRead<std::string>(topics_node, "tail_arm_cmd",
                                 arm_config_.tail_arm_cmd_topic,
                                 "/telearm/tail_arm/motor_cmd");
    utils::YamlRead<std::string>(topics_node, "head_gripper_cmd",
                                 arm_config_.head_gripper_cmd_topic,
                                 "/head_gripper/motor_cmd");
    utils::YamlRead<std::string>(topics_node, "tail_gripper_cmd",
                                 arm_config_.tail_gripper_cmd_topic,
                                 "/tail_gripper/motor_cmd");

    // 电机状态话题
    utils::YamlRead<std::string>(topics_node, "head_arm_state",
                                 arm_config_.head_arm_state_topic,
                                 "/telearm/head_arm/motor_state");
    utils::YamlRead<std::string>(topics_node, "tail_arm_state",
                                 arm_config_.tail_arm_state_topic,
                                 "/telearm/tail_arm/motor_state");
    utils::YamlRead<std::string>(topics_node, "head_gripper_state",
                                 arm_config_.head_gripper_state_topic,
                                 "/head_gripper/motor_state");
    utils::YamlRead<std::string>(topics_node, "tail_gripper_state",
                                 arm_config_.tail_gripper_state_topic,
                                 "/tail_gripper/motor_state");

    YAML::Node services_node = ros_node["services"];
    utils::YamlRead<std::string>(services_node, "enable_motor",
                                 arm_config_.enable_motor_service,
                                 "/telearm/enable_motor");
    utils::YamlRead<std::string>(services_node, "set_motor_mode",
                                 arm_config_.set_motor_mode_service,
                                 "/telearm/set_motor_mode");
    utils::YamlRead<std::string>(services_node, "set_motor_zero",
                                 arm_config_.set_motor_zero_service,
                                 "/telearm/set_motor_zero");

    utils::YamlRead<int>(ros_node, "state_publish_rate",
                         arm_config_.state_publish_rate, 100);
    return true;
  } catch (const std::exception& e) {
    LOG_ERROR("[Arm Param] Load basic param failed: {}", e.what());
    return false;
  }
}

bool ArmParam::LoadMotorParams(const std::string& _param_path) {
  motors_.clear();
  try {
    const auto root = YAML::LoadFile(_param_path);
    if (arm_config_.can_buses.empty())
      throw std::runtime_error("load enabled CAN groups before motors");
    // 发送 ID 和反馈 ID 分别检查，并在加载结束后检查两组是否重叠。
    std::set<std::pair<std::string, int>> command_ids, feedback_ids;
    const std::set<std::string> models = {
        "damiao_4310", "damiao_4340", "damiao_4340p", "damiao_3507",
        "damiao_6006", "damiao_8006", "damiao_8009",  "damiao_8009p"};
    // 只为已启用总线加载电机，禁用的后臂模板不会进入驱动任务。
    for (const auto& [group_name, bus] : arm_config_.can_buses) {
      if (group_name != "head_arm" && group_name != "tail_arm")
        throw std::runtime_error("expected head_arm/tail_arm bus name");
      const auto group = root[group_name];
      if (!group.IsMap() || group.size() == 0)
        throw std::runtime_error("enabled motor group missing or empty: " +
                                 group_name);
      for (const auto& entry : group) {
        const auto name = entry.first.as<std::string>();
        if (name != "gripper" && !(name.size() == 2 && name[0] == 'j' &&
                                   name[1] >= '0' && name[1] <= '6'))
          throw std::runtime_error("motor name must be j0..j6 or gripper");
        const auto node = entry.second;
        MotorInfo info{};
        info.motor_id = group_name + "_" + name;
        info.bus_name = group_name;
        const int id = node["can_id"].as<int>();
        const int master = node["master_id"].as<int>();
        if (id < 1 || id > 15 || master < 1 || master > 255 || id == master)
          throw std::runtime_error("invalid CAN command/feedback ID");
        if (!command_ids.emplace(group_name, id).second ||
            !feedback_ids.emplace(group_name, master).second)
          throw std::runtime_error("duplicate CAN ID in motor group");
        info.can_id = id;
        info.master_id = master;
        info.motor_type = node["motor_type"].as<std::string>();
        if (!models.count(info.motor_type))
          throw std::runtime_error("unsupported Damiao motor type");
        if (const auto codec = node["protocol_limits"]) {
          if (!codec.IsMap() || codec.size() != 5)
            throw std::runtime_error(
                "protocol_limits requires p_max/v_max/t_max/kp_max/kd_max");
          damiao_canbus::DamiaoParams limits;
          limits.p_max = codec["p_max"].as<double>();
          limits.v_max = codec["v_max"].as<double>();
          limits.t_max = codec["t_max"].as<double>();
          limits.kp_max = codec["kp_max"].as<double>();
          limits.kd_max = codec["kd_max"].as<double>();
          for (double value : {limits.p_max, limits.v_max, limits.t_max,
                               limits.kp_max, limits.kd_max})
            if (!std::isfinite(value) || value <= 0.)
              throw std::runtime_error(
                  "protocol_limits must be finite positive values");
          info.protocol_limits = limits;
        }
        info.direction = node["direction"].as<int>(1);
        if (info.direction != 1 && info.direction != -1)
          throw std::runtime_error("direction must be +1 or -1");
        info.initial_mode = node["initial_mode"].as<std::string>("mit");
        info.auto_zero = node["auto_zero"].as<bool>(false);
        if (info.initial_mode != "auto" && info.initial_mode != "mit" &&
            info.initial_mode != "velocity" &&
            info.initial_mode != "position_velocity" &&
            info.initial_mode != "torque_position")
          throw std::runtime_error("unsupported initial_mode");
        const auto lower = node["min_pos"], upper = node["max_pos"];
        if (!lower.IsDefined() || !upper.IsDefined() ||
            lower.IsNull() != upper.IsNull())
          throw std::runtime_error(
              "min_pos/max_pos must both be numbers or null");
        // Explicit nulls mean the raw motor range has not been calibrated.
        if (lower.IsNull()) {
          info.min_pos = -std::numeric_limits<double>::infinity();
          info.max_pos = std::numeric_limits<double>::infinity();
        } else {
          info.min_pos = lower.as<double>();
          info.max_pos = upper.as<double>();
          if (!std::isfinite(info.min_pos) || !std::isfinite(info.max_pos) ||
              info.min_pos >= info.max_pos)
            throw std::runtime_error("invalid motor position range");
        }
        info.torque_threshold = node["torque_threshold"].as<double>(0.0);
        if (!std::isfinite(info.torque_threshold) || info.torque_threshold < 0)
          throw std::runtime_error("invalid motor torque threshold");
        if (!motors_.emplace(info.motor_id, info).second)
          throw std::runtime_error("duplicate motor name");
      }
    }
    for (const auto& id : command_ids)
      if (feedback_ids.count(id))
        throw std::runtime_error("command/feedback CAN ID overlap");
    return !motors_.empty();
  } catch (const std::exception& e) {
    motors_.clear();
    LOG_ERROR("[Arm Param] Load motors param failed: {}", e.what());
    return false;
  }
}

void ArmParam::MergeCanBusConfig(
    const std::unordered_map<std::string, CanBusConfig>& _can_bus_param) {
  for (const auto& [bus_name, cfg] : _can_bus_param) {
    arm_config_.can_buses[bus_name] = cfg;
  }
  LOG_INFO("[Arm Param] Merged {} CAN bus config(s) from can_params",
           arm_config_.can_buses.size());
}

void ArmParam::SetMaxCommandAgeMs(int _max_command_age_ms) {
  arm_config_.max_command_age_ms = _max_command_age_ms;
}

}  // namespace tele_arm_driver
