#include "params/can_param.h"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <set>
#include <stdexcept>

#include "utils/logger.h"

namespace tele_arm_driver {
bool CanParam::LoadParams(const std::string _param_path) {
  can_params_map_.clear();
  try {
    const auto root = YAML::LoadFile(_param_path);
    if (!root["enabled_buses"].IsMap() || !root["can_buses"].IsMap())
      throw std::runtime_error("CAN mappings missing");
    std::set<std::string> interfaces;
    // 未启用的总线只保留在 YAML 模板中，不参与初始化。
    for (const auto& enabled : root["enabled_buses"]) {
      if (!enabled.second.as<bool>()) continue;
      const auto name = enabled.first.as<std::string>();
      const auto node = root["can_buses"][name];
      CanBusConfig c{};
      c.interface = node["interface"].as<std::string>();
      c.enable_fd = node["enable_fd"].as<bool>();
      c.frequency = node["frequency"].as<int>();
      c.timeout_ms = node["timeout_ms"].as<int>();
      c.inter_frame_delay_us = node["inter_frame_delay_us"].as<int>();
      if (c.interface.empty() || !interfaces.insert(c.interface).second ||
          c.frequency <= 0 || c.frequency > 1000 || c.timeout_ms <= 0 ||
          c.inter_frame_delay_us < 0 || c.inter_frame_delay_us > 1000)
        throw std::runtime_error("invalid/duplicate CAN bus configuration");
      can_params_map_.emplace(name, c);
    }
    if (can_params_map_.empty()) throw std::runtime_error("no enabled CAN bus");
    const auto safety = root["safety"];
    auto_disable_on_timeout_flag_ =
        safety["auto_disable_on_timeout"].as<bool>();
    max_command_age_ms_ = safety["max_command_age_ms"].as<int>();
    if (max_command_age_ms_ <= 0)
      throw std::runtime_error("command timeout must be positive");
    if (const auto hold_timeout = safety["hold_feedback_timeout_s"]) {
      hold_feedback_timeout_s_ = hold_timeout.as<double>();
      if (!std::isfinite(hold_feedback_timeout_s_) ||
          hold_feedback_timeout_s_ <= 0.0)
        throw std::runtime_error("hold_feedback_timeout_s must be positive");
    } else {
      hold_feedback_timeout_s_ = 0.05;
    }
    return true;
  } catch (const std::exception& e) {
    can_params_map_.clear();
    LOG_ERROR("Invalid CAN parameters: {}", e.what());
    return false;
  }
}
}  // namespace tele_arm_driver
