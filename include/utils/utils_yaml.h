#ifndef TELE_ARM_DRIVER_UTILS_YAML_H
#define TELE_ARM_DRIVER_UTILS_YAML_H

#include <string>
#include <yaml-cpp/yaml.h>

namespace tele_arm_driver {

namespace utils {

/**
 * @brief 读取YAML数据，若不存在，则使用默认值
 *
 * @tparam T YAML 值类型
 * @param yaml 待读取的 YAML 节点
 * @param key 字段名称
 * @param out_val 接收字段值或默认值
 * @param default_val 字段缺失时使用的默认值
 * @return 字段存在且非空时返回 true
 * @throws YAML::Exception 节点访问或类型转换失败。
 */
template <typename T>
inline bool YamlRead(const YAML::Node& _yaml, const std::string& _key,
                     T& _out_val, const T& _default_val) {
  if (!_yaml[_key] || _yaml[_key].Type() == YAML::NodeType::Null) {
    _out_val = _default_val;
    return false;
  } else {
    _out_val = _yaml[_key].as<T>();
    return true;
  }
}

}  // namespace utils

}  // namespace tele_arm_driver

#endif
