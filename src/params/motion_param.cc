#include "params/motion_param.h"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <set>
#include <stdexcept>
#include <string>

#include "utils/logger.h"

namespace tele_arm_driver {
namespace {

/// @brief motion_interface 节点允许的键，出现其他键视为配置错误。
const std::set<std::string> kRootKeys{"motion_feedback_timeout_s", "arms"};
/// @brief 每个臂配置允许的键。
const std::set<std::string> kArmKeys{"enabled", "namespace",
                                     "gripper_velocity_limit",
                                     "gripper_current_limit"};
/// @brief 允许适配的机械臂分组，顺序决定启用臂的排列顺序。
constexpr std::array<const char*, 2> kArmGroups{"head_arm", "tail_arm"};

/**
 * @brief 去除绝对命名空间末尾的多余斜杠，用于互异性比较。
 * @param _name 已检查过首字符的绝对命名空间。
 * @return 规范化后的命名空间。
 */
std::string Normalize(std::string _name) {
  while (_name.size() > 1 && _name.back() == '/') _name.pop_back();
  return _name;
}

/**
 * @brief 检查映射节点只包含允许的键。
 * @param _node 待检查的映射节点。
 * @param _allowed 允许出现的键集合。
 * @param _where 错误信息中标识位置的名称。
 * @throws std::invalid_argument 出现允许集合之外的键。
 */
void RejectUnknownKeys(const YAML::Node& _node,
                       const std::set<std::string>& _allowed,
                       const std::string& _where) {
  for (const auto& entry : _node) {
    const auto key = entry.first.as<std::string>();
    if (!_allowed.count(key))
      throw std::invalid_argument("unexpected key '" + key + "' in " + _where +
                                  "; the single-arm schema is no longer "
                                  "supported, see motion_interface_params.yaml");
  }
}

}  // namespace

bool MotionParam::LoadParams(const std::string& _file_path) {
  try {
    const auto root = YAML::LoadFile(_file_path);
    const auto parameters = root["motion_interface"];
    if (!parameters || !parameters.IsMap())
      throw std::invalid_argument("missing motion_interface mapping");
    // 旧版扁平 schema 的残留键必须报错，避免半迁移的文件静默生效。
    RejectUnknownKeys(parameters, kRootKeys, "motion_interface");

    MotionInterfaceConfigs configs;
    const auto timeout = parameters["motion_feedback_timeout_s"];
    if (!timeout) throw std::invalid_argument("missing motion_feedback_timeout_s");
    configs.feedback_timeout_s = timeout.as<double>();
    if (!std::isfinite(configs.feedback_timeout_s) ||
        configs.feedback_timeout_s <= 0.0)
      throw std::invalid_argument("motion_feedback_timeout_s must be positive");

    const auto arms = parameters["arms"];
    if (!arms || !arms.IsMap())
      throw std::invalid_argument("missing motion_interface arms mapping");
    const std::set<std::string> allowed_groups(kArmGroups.begin(),
                                               kArmGroups.end());
    RejectUnknownKeys(arms, allowed_groups, "motion_interface arms");

    // 按固定顺序遍历，使启用臂的排列与配置文件书写顺序无关。
    std::set<std::string> namespaces;
    for (const char* group : kArmGroups) {
      const auto node = arms[group];
      if (!node) continue;
      if (!node.IsMap())
        throw std::invalid_argument(std::string(group) +
                                    " must be a mapping of arm settings");
      RejectUnknownKeys(node, kArmKeys, std::string("arms ") + group);

      MotionInterfaceConfig config;
      config.arm_group = group;
      config.feedback_timeout_s = configs.feedback_timeout_s;
      config.enabled = node["enabled"].as<bool>();
      config.namespace_name = node["namespace"].as<std::string>();
      config.gripper_velocity_limit =
          node["gripper_velocity_limit"].as<double>();
      config.gripper_current_limit = node["gripper_current_limit"].as<double>();

      if (config.namespace_name.empty() || config.namespace_name.front() != '/')
        throw std::invalid_argument(std::string(group) +
                                    " namespace must be absolute");
      if (!std::isfinite(config.gripper_velocity_limit) ||
          config.gripper_velocity_limit <= 0.0)
        throw std::invalid_argument(std::string(group) +
                                    " gripper_velocity_limit must be positive");
      if (!std::isfinite(config.gripper_current_limit) ||
          config.gripper_current_limit <= 0.0 ||
          config.gripper_current_limit > 1.0)
        throw std::invalid_argument(std::string(group) +
                                    " gripper_current_limit must be in (0, 1]");
      // 命名空间只对已启用的臂检查互异性，两臂各自独立发布聚合反馈。
      if (config.enabled &&
          !namespaces.insert(Normalize(config.namespace_name)).second)
        throw std::invalid_argument(
            "enabled arms must use different namespaces");

      if (config.enabled) configs.arms.push_back(std::move(config));
    }

    config_ = std::move(configs);
    LOG_INFO("[Motion Param] Loaded from {}: {} enabled arm(s), timeout {}s",
             _file_path, config_.arms.size(), config_.feedback_timeout_s);
    return true;
  } catch (const std::exception& e) {
    LOG_ERROR("[Motion Param] Failed to load {}: {}", _file_path, e.what());
    return false;
  }
}

}  // namespace tele_arm_driver
