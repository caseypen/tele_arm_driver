#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <atomic>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cctype>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <set>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "params/params_factory.h"
#include "utils/version.h"
#include "zero_calibration_file.h"

namespace tele_arm_driver {
namespace {

/**
 * @brief 单个电机的碰撞归零步骤与运动限制。
 */
struct Step {
  /// @brief 标定步骤对应的电机配置名称，例如 head_arm_j1。
  std::string motor_id;
  /// @brief single_side 单侧碰撞；double_side 从两侧确定机械中点。
  std::string mode;
  /// @brief 首次碰撞方向，取值为 1 或 -1；双侧模式第二次方向取反。
  int direction{0};
  /// @brief 碰撞搜索速度绝对值，单位弧度每秒。
  double velocity{0.1};
  /// @brief 碰撞判定的力矩绝对值阈值，单位牛米。
  double torque_threshold{1.0};
  /// @brief 单侧碰撞位置到零位的逻辑坐标偏移，单位弧度。
  double offset_rad{0.0};
  /// @brief 单次碰撞搜索超时，单位秒。
  double timeout_s{10.0};
  /// @brief 移动到零位的速度上限，单位弧度每秒。
  double center_velocity{0.1};
  /// @brief 到达零位的位置容差，单位弧度。
  double position_tolerance_rad{0.02};
  /// @brief 移动到零位的超时，单位秒。
  double center_timeout_s{5.0};
};

/**
 * @brief 标零期间使用的电机配置与 CAN 设备。
 * @details bus 为借用指针，所属总线必须覆盖设备访问及接收回调的生命周期。
 */
struct RuntimeMotor {
  /// @brief 电机静态配置。
  MotorInfo info;
  /// @brief 借用的 CAN 总线，在电机操作完成前必须保持有效。
  damiao_canbus::CANBus* bus{nullptr};
  /// @brief 标零过程中使用的电机设备。
  std::shared_ptr<damiao_canbus::JointDevice> device;
  /// @brief 真实 CAN 反馈回调累计帧数。
  std::shared_ptr<std::atomic<std::uint64_t>> sample_count{
      std::make_shared<std::atomic<std::uint64_t>>(0)};
};

/**
 * @brief 读取标零配置中的必填字段。
 * @tparam T 字段的目标类型。
 * @param _node 步骤 YAML 节点。
 * @param _key 字段名称。
 * @param _motor_id 错误信息使用的电机 ID。
 * @return 转换后的字段值。
 * @throws std::runtime_error 字段缺失、为空或无法转换。
 */
template <typename T>
T Required(const YAML::Node& _node, const char* _key,
           const std::string& _motor_id) {
  if (!_node[_key] || _node[_key].IsNull())
    throw std::runtime_error(_motor_id + ": " + _key + " is not filled in");
  try {
    return _node[_key].as<T>();
  } catch (const YAML::Exception&) {
    throw std::runtime_error(_motor_id + ": invalid " + _key);
  }
}

/**
 * @brief 读取可选标零字段，缺失或空值时使用默认值。
 * @tparam T 字段的目标类型。
 * @param _node 步骤 YAML 节点。
 * @param _key 字段名称。
 * @param _fallback 默认值。
 * @param _motor_id 错误信息使用的电机 ID。
 * @return 字段值或默认值。
 * @throws std::runtime_error 非空字段无法转换。
 */
template <typename T>
T Optional(const YAML::Node& _node, const char* _key, T _fallback,
           const std::string& _motor_id) {
  if (!_node[_key] || _node[_key].IsNull()) return _fallback;
  return Required<T>(_node, _key, _motor_id);
}

/**
 * @brief 校验配置值为有限正数。
 * @param _value 待校验值。
 * @param _key 字段名称。
 * @param _motor_id 错误信息使用的电机 ID。
 * @throws std::runtime_error 值非有限或不大于零。
 */
void Positive(double _value, const char* _key, const std::string& _motor_id) {
  if (!std::isfinite(_value) || _value <= 0)
    throw std::runtime_error(_motor_id + ": " + _key +
                             " must be finite and > 0");
}

/**
 * @brief 根据型号创建标零使用的达妙电机对象。
 * @param _info 电机配置。
 * @param _bus 借用的所属总线，须比电机操作存活更久。
 * @return 电机对象；型号不支持时返回空指针。
 */
std::shared_ptr<damiao_canbus::JointDevice> CreateMotor(
    const MotorInfo& _info, damiao_canbus::CANBus& _bus) {
  if (_info.motor_type.rfind("damiao_", 0) != 0) return nullptr;

  const std::map<std::string, damiao_canbus::DamiaoMotorType> types = {
      {"damiao_4310", damiao_canbus::DamiaoMotorType::DM_J4310},
      {"damiao_4340", damiao_canbus::DamiaoMotorType::DM_J4340},
      {"damiao_4340p", damiao_canbus::DamiaoMotorType::DM_J4340P},
      {"damiao_3507", damiao_canbus::DamiaoMotorType::DM_J3507},
      {"damiao_6006", damiao_canbus::DamiaoMotorType::DM_J6006},
      {"damiao_8006", damiao_canbus::DamiaoMotorType::DM_J8006},
      {"damiao_8009", damiao_canbus::DamiaoMotorType::DM_J8009},
      {"damiao_8009p", damiao_canbus::DamiaoMotorType::DM_J8009P},
  };
  auto it = types.find(_info.motor_type);
  if (it == types.end()) return nullptr;
  auto motor = std::make_shared<damiao_canbus::DamiaoJoint>(
      _info.can_id, _info.master_id, it->second, _bus);
  // 与主驱动一致，按 YAML protocol_limits 同步编解码范围，保证力矩与位置读数一致。
  if (_info.protocol_limits) motor->SetParams(*_info.protocol_limits);
  return motor;
}

/**
 * @brief 解析并校验待执行的归零步骤。
 * @param _path 步骤 YAML 路径。
 * @param _selected_motor 可选的目标电机 ID。
 * @param _steps 追加已解析的步骤；失败时可能保留已追加内容。
 * @return 所选步骤非空且全部解析成功时返回 true。
 */
bool ParseSteps(const std::string& _path,
                const std::optional<std::string>& _selected_motor,
                std::vector<Step>& _steps) {
  // 统一读取并校验 YAML，避免标定运行到一半才发现参数错误。
  try {
    const YAML::Node root = YAML::LoadFile(_path);
    const auto node = root["zero_calibration"];
    if (!node || !node["steps"] || !node["steps"].IsSequence()) {
      std::cerr << "zero_calibration.steps must be a sequence\n";
      return false;
    }
    std::set<std::string> seen;
    for (const auto& item : node["steps"]) {
      Step step;
      step.motor_id = Required<std::string>(item, "motor_id", "step");
      if (step.motor_id.empty() || !seen.insert(step.motor_id).second)
        throw std::runtime_error("empty or duplicate motor_id: " +
                                 step.motor_id);
      if (_selected_motor && step.motor_id != *_selected_motor) continue;
      step.mode = Required<std::string>(item, "homing_mode", step.motor_id);
      std::transform(
          step.mode.begin(), step.mode.end(), step.mode.begin(),
          [](unsigned char _c) { return static_cast<char>(std::tolower(_c)); });
      if (step.mode != "single_side" && step.mode != "double_side") {
        std::cerr << "Invalid homing_mode for " << step.motor_id << "\n";
        return false;
      }
      step.direction = Required<int>(item, "direction", step.motor_id);
      step.velocity = Required<double>(item, "velocity", step.motor_id);
      step.torque_threshold =
          Required<double>(item, "torque_threshold", step.motor_id);
      if (step.mode == "single_side")
        step.offset_rad = Required<double>(item, "offset_rad", step.motor_id);
      step.center_velocity =
          Required<double>(item, "center_velocity", step.motor_id);
      step.timeout_s = Optional<double>(item, "timeout_s", 10.0, step.motor_id);
      step.position_tolerance_rad =
          Optional<double>(item, "position_tolerance_rad", 0.02, step.motor_id);
      step.center_timeout_s =
          Optional<double>(item, "center_timeout_s", 5.0, step.motor_id);
      if (step.direction != 1 && step.direction != -1) {
        std::cerr << "direction must be -1 or 1 for " << step.motor_id << "\n";
        return false;
      }
      Positive(step.velocity, "velocity", step.motor_id);
      Positive(step.torque_threshold, "torque_threshold", step.motor_id);
      Positive(step.center_velocity, "center_velocity", step.motor_id);
      Positive(step.timeout_s, "timeout_s", step.motor_id);
      Positive(step.center_timeout_s, "center_timeout_s", step.motor_id);
      Positive(step.position_tolerance_rad, "position_tolerance_rad",
               step.motor_id);
      if (step.mode == "single_side" && !std::isfinite(step.offset_rad))
        throw std::runtime_error(step.motor_id + ": offset_rad must be finite");
      _steps.push_back(step);
    }
    if (_steps.empty())
      throw std::runtime_error(
          _selected_motor ? "motor id not found in zero_calibration.yaml: " +
                                *_selected_motor
                          : "zero_calibration.steps is empty");
    return true;
  } catch (const std::exception& e) {
    std::cerr << "Failed to parse " << _path << ": " << e.what() << "\n";
    return false;
  }
}

/**
 * @brief 切换到速度模式，并同步本地命令帧编码。
 * @param _motor 已初始化的电机，设备及借用总线须保持有效。
 * @return 模式切换命令发送成功时返回 true。
 */
bool SwitchVelocityMode(RuntimeMotor& _motor) {
  if (_motor.info.motor_type.rfind("damiao_", 0) == 0) {
    auto d =
        std::dynamic_pointer_cast<damiao_canbus::DamiaoJoint>(_motor.device);
    if (!d || !d->SwitchWorkMode(*_motor.bus,
                                 damiao_canbus::DamiaoWorkMode::VELOCITY)) {
      return false;
    }
    // Keep command-frame encoding in sync until the motor feedback confirms it.
    d->SetWorkMode_Internal(damiao_canbus::DamiaoWorkMode::VELOCITY);
    return true;
  }
  return false;
}

/**
 * @brief 恢复配置中的启动模式。
 * @param _motor 已初始化的电机，设备及借用总线须保持有效。
 * @return 模式切换命令发送成功时返回 true。
 */
bool RestoreMode(RuntimeMotor& _motor) {
  if (_motor.info.motor_type.rfind("damiao_", 0) == 0) {
    auto d =
        std::dynamic_pointer_cast<damiao_canbus::DamiaoJoint>(_motor.device);
    if (!d) return false;
    damiao_canbus::DamiaoWorkMode mode;
    if (_motor.info.initial_mode == "mit")
      mode = damiao_canbus::DamiaoWorkMode::MIT;
    else if (_motor.info.initial_mode == "velocity")
      mode = damiao_canbus::DamiaoWorkMode::VELOCITY;
    else if (_motor.info.initial_mode == "torque_position")
      mode = damiao_canbus::DamiaoWorkMode::TORQUE_POSITION;
    else
      mode = damiao_canbus::DamiaoWorkMode::POSITION_VELOCITY;
    return d->SwitchWorkMode(*_motor.bus, mode);
  }
  return false;
}

/**
 * @brief 发送电机使能或失能命令。
 * @param _motor 已初始化的电机及有效总线。
 * @param _enable 为 true 时使能，为 false 时失能。
 * @return 命令发送成功时返回 true，不代表反馈已确认。
 */
bool Enable(RuntimeMotor& _motor, bool _enable) {
  return _enable ? _motor.device->Enable(*_motor.bus)
                 : _motor.device->Disable(*_motor.bus);
}

/**
 * @brief 读取按配置方向转换的逻辑力矩。
 * @param _motor 已初始化的电机，设备及借用总线须保持有效。
 * @return 输出轴逻辑力矩，单位牛米。
 */
double LogicalTorque(const RuntimeMotor& _motor) {
  return _motor.device->GetState().torque * _motor.info.direction;
}

/**
 * @brief 发送达妙专用状态查询命令。
 * @param _motor 已初始化的电机，设备及借用总线须保持有效。
 * @return 支持该设备且查询命令发送成功时返回 true。
 */
bool RequestFeedback(RuntimeMotor& _motor) {
  if (_motor.info.motor_type.rfind("damiao_", 0) == 0) {
    auto damiao =
        std::dynamic_pointer_cast<damiao_canbus::DamiaoJoint>(_motor.device);
    return damiao && damiao->ReadState(*_motor.bus);
  }
  return false;
}

/**
 * @brief 主动查询一次电机状态并等待新 CAN 反馈帧到达。
 * @param _motor 已初始化并注册状态回调的电机。
 * @param _timeout 等待新反馈的最长时间。
 * @return 在超时前收到至少一帧新反馈时返回 true。
 */
bool WaitForFreshFeedback(
    RuntimeMotor& _motor,
    std::chrono::milliseconds _timeout = std::chrono::milliseconds(100)) {
  const auto before = _motor.sample_count->load();
  if (!RequestFeedback(_motor)) return false;
  const auto deadline = std::chrono::steady_clock::now() + _timeout;
  while (rclcpp::ok() && _motor.sample_count->load() == before &&
         std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  return _motor.sample_count->load() > before;
}

/**
 * @brief 重复发送使能和查询命令，等待反馈确认。
 * @param _motor 已初始化的电机，设备及借用总线须保持有效。
 * @return 两秒内收到无错误且已使能的反馈时返回 true。
 */
bool WaitForEnabledFeedback(RuntimeMotor& _motor) {
  const auto start = std::chrono::steady_clock::now();
  auto next_enable = start;
  while (rclcpp::ok() &&
         std::chrono::steady_clock::now() - start < std::chrono::seconds(2)) {
    const auto now = std::chrono::steady_clock::now();
    if (now >= next_enable) {
      if (!Enable(_motor, true)) {
        std::cerr << "[zero_calibration] enable command failed: "
                  << _motor.info.motor_id << '\n';
        return false;
      }
      next_enable = now + std::chrono::milliseconds(200);
    }
    if (!RequestFeedback(_motor)) {
      std::cerr << "[zero_calibration] enable feedback request failed: "
                << _motor.info.motor_id << '\n';
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    const auto state = _motor.device->GetState();
    if (state.error_code != 0) {
      std::cerr << "[zero_calibration] enable aborted: motor="
                << _motor.info.motor_id
                << " error=" << static_cast<int>(state.error_code) << '\n';
      return false;
    }
    if (state.is_enabled) {
      std::cout << "[zero_calibration] enabled feedback confirmed: "
                << _motor.info.motor_id << '\n';
      return true;
    }
  }
  std::cerr << "[zero_calibration] enable feedback timed out: "
            << _motor.info.motor_id << '\n';
  return false;
}

/**
 * @brief 沿指定逻辑方向搜索力矩阈值对应的机械限位。
 * @param _motor 已初始化且已使能的电机。
 * @param _direction 搜索方向，取值为 1 或 -1。
 * @param _step 速度、力矩阈值及超时配置。
 * @param _collision_position 成功时接收碰撞逻辑位置，单位弧度。
 * @param _previous_collision_position 上一侧限位位置；第二侧须先离开该位置。
 * @return 在超时前检测到有效碰撞时返回 true。
 * @details 失败、超时或中断时发送零速度；第二侧须先满足离开距离和力矩回落条件。
 */
bool DetectCollision(
    RuntimeMotor& _motor, int _direction, const Step& _step,
    double& _collision_position,
    std::optional<double> _previous_collision_position = std::nullopt) {
  // 第二侧先离开第一侧，再等待连续多帧力矩越阈值，避免启动冲击或重复识别同一限位。
  constexpr double kMinSideSeparationRad = 0.1;
  constexpr int kCollisionConfirmSamples = 3;
  const auto start = std::chrono::steady_clock::now();
  bool armed = !_previous_collision_position;
  int confirm_count = 0;
  if (_previous_collision_position)
    std::cout << "[zero_calibration] reversing toward second limit: motor="
              << _step.motor_id << " command_velocity="
              << _step.velocity * _direction * _motor.info.direction
              << " rad/s\n";
  while (rclcpp::ok() &&
         std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
                 .count() < _step.timeout_s) {
    if (!_motor.device->ControlVelocity(
            *_motor.bus, _step.velocity * _direction * _motor.info.direction)) {
      _motor.device->ControlVelocity(*_motor.bus, 0.0);
      std::cerr << "[zero_calibration] velocity command failed: "
                << _step.motor_id << " direction=" << _direction << '\n';
      return false;
    }
    // Damiao requires its dedicated 0xCC ReadState command; wait for the fresh reply.
    if (!WaitForFreshFeedback(_motor)) {
      _motor.device->ControlVelocity(*_motor.bus, 0.0);
      std::cerr << "[zero_calibration] fresh feedback timed out: "
                << _step.motor_id << '\n';
      return false;
    }
    const auto state = _motor.device->GetState();
    const double position = state.position * _motor.info.direction;
    const double torque = state.torque * _motor.info.direction;
    const double absolute_torque = std::abs(torque);
    if (!state.is_enabled || state.error_code != 0 ||
        !std::isfinite(position) || !std::isfinite(torque)) {
      _motor.device->ControlVelocity(*_motor.bus, 0.0);
      std::cerr << "[zero_calibration] search aborted: motor=" << _step.motor_id
                << " enabled=" << state.is_enabled
                << " error=" << static_cast<int>(state.error_code) << '\n';
      return false;
    }
    std::cout << "[zero_calibration] motor=" << _step.motor_id
              << " position=" << position << " rad"
              << " torque=" << torque << " Nm"
              << " abs_torque=" << absolute_torque << " Nm"
              << " threshold=" << _step.torque_threshold << " Nm\n";
    if (!armed) {
      const double travel =
          (position - *_previous_collision_position) * _direction;
      if (travel >= kMinSideSeparationRad &&
          absolute_torque < _step.torque_threshold) {
        armed = true;
        confirm_count = 0;
        std::cout << "[zero_calibration] second-limit search armed: motor="
                  << _step.motor_id << " travel=" << travel << " rad\n";
      }
    } else if (absolute_torque >= _step.torque_threshold) {
      if (++confirm_count >= kCollisionConfirmSamples) {
        _motor.device->ControlVelocity(*_motor.bus, 0.0);
        _collision_position = position;
        std::cout << "[zero_calibration] collision motor=" << _step.motor_id
                  << " position=" << _collision_position << " rad\n";
        return true;
      }
    } else {
      confirm_count = 0;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  _motor.device->ControlVelocity(*_motor.bus, 0.0);
  std::cerr << "[zero_calibration] collision search "
            << (rclcpp::ok() ? "timed out" : "interrupted")
            << ": motor=" << _step.motor_id << " direction=" << _direction
            << " second_side_armed=" << armed
            << " last_abs_torque=" << std::abs(LogicalTorque(_motor))
            << " Nm threshold=" << _step.torque_threshold << " Nm\n";
  return false;
}

/**
 * @brief 切换到位置速度模式并等待设备处理。
 * @param _motor 已初始化的电机，设备及借用总线须保持有效。
 * @return 模式切换命令发送成功时返回 true。
 */
bool SwitchPositionMode(RuntimeMotor& _motor) {
  if (_motor.info.motor_type.rfind("damiao_", 0) == 0) {
    auto damiao =
        std::dynamic_pointer_cast<damiao_canbus::DamiaoJoint>(_motor.device);
    if (!damiao ||
        !damiao->SwitchWorkMode(
            *_motor.bus, damiao_canbus::DamiaoWorkMode::POSITION_VELOCITY)) {
      return false;
    }
    damiao->SetWorkMode_Internal(
        damiao_canbus::DamiaoWorkMode::POSITION_VELOCITY);
  } else {
    return false;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  return true;
}

/**
 * @brief 在逻辑坐标系中移动到指定位置。
 * @param _motor 已初始化的电机及有效总线。
 * @param _target 目标逻辑位置，单位弧度。
 * @param _velocity 速度上限，单位弧度每秒。
 * @param _tolerance 到达位置的容差，单位弧度。
 * @param _timeout_s 等待到达的超时，单位秒。
 * @return 在超时前检测到位置进入容差时返回 true。
 */
bool MoveTo(RuntimeMotor& _motor, double _target, double _velocity,
            double _tolerance, double _timeout_s) {
  // 使用逻辑坐标移动；位置速度模式下持续保持目标，连续多帧位置与速度均稳定后才返回。
  constexpr int kSettleConfirmSamples = 3;
  constexpr double kSettledVelocityRadS = 0.05;
  if (!SwitchPositionMode(_motor)) return false;
  const auto start = std::chrono::steady_clock::now();
  int settled_count = 0;
  while (rclcpp::ok() &&
         std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
                 .count() < _timeout_s) {
    if (!_motor.device->ControlPosition(
            *_motor.bus, _target * _motor.info.direction, _velocity))
      return false;
    if (!WaitForFreshFeedback(_motor)) return false;
    const auto state = _motor.device->GetState();
    const double position = state.position * _motor.info.direction;
    if (!state.is_enabled || state.error_code != 0 ||
        !std::isfinite(position) || !std::isfinite(state.velocity))
      return false;
    if (std::abs(position - _target) <= _tolerance &&
        std::abs(state.velocity) <= kSettledVelocityRadS) {
      if (++settled_count >= kSettleConfirmSamples) return true;
    } else {
      settled_count = 0;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  return false;
}

/**
 * @brief 将当前位置写零、发送保存命令，并回读新鲜反馈确认零位已生效。
 * @param _motor 已初始化的电机，设备及借用总线须保持有效。
 * @return 写零、保存与反馈归零确认均成功时返回 true。
 */
bool SaveZero(RuntimeMotor& _motor) {
  if (!_motor.device->SetZero(*_motor.bus)) return false;
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  if (auto d =
          std::dynamic_pointer_cast<damiao_canbus::DamiaoJoint>(_motor.device)) {
    if (!d->SaveZero(*_motor.bus)) return false;
  }
  const auto start = std::chrono::steady_clock::now();
  while (rclcpp::ok() &&
         std::chrono::steady_clock::now() - start < std::chrono::seconds(2)) {
    if (WaitForFreshFeedback(_motor, std::chrono::milliseconds(100))) {
      const auto feedback = _motor.device->GetState();
      if (feedback.error_code == 0 && std::isfinite(feedback.position) &&
          std::abs(feedback.position) <= 0.05) {
        std::cout << "[zero_calibration] zero/save confirmed: "
                  << _motor.info.motor_id << " position=" << feedback.position
                  << " rad\n";
        return true;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  std::cerr << "[zero_calibration] zero/save commands sent but zero feedback "
               "not confirmed: "
            << _motor.info.motor_id << '\n';
  return false;
}

/**
 * @brief 交互确认后将静止电机当前位置保存为零点。
 * @param _motor 已初始化的电机，设备及借用总线须保持有效。
 * @return 状态检查、用户确认、写零和反馈确认全部成功时返回 true。
 */
bool SaveCurrentPositionAsZero(RuntimeMotor& _motor) {
  auto damiao =
      std::dynamic_pointer_cast<damiao_canbus::DamiaoJoint>(_motor.device);
  if (!damiao) return false;
  auto samples = _motor.sample_count;
  const auto feedback_start = std::chrono::steady_clock::now();
  while (rclcpp::ok() && samples->load() == 0 &&
         std::chrono::steady_clock::now() - feedback_start <
             std::chrono::seconds(2)) {
    if (!RequestFeedback(_motor)) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  if (samples->load() == 0) {
    std::cerr << "[zero_calibration] no motor feedback: "
              << _motor.info.motor_id << '\n';
    return false;
  }
  const auto state = _motor.device->GetState();
  if (!std::isfinite(state.position) || !std::isfinite(state.velocity) ||
      state.error_code != 0 || std::abs(state.velocity) > 0.1) {
    std::cerr << "[zero_calibration] manual zero requires a stationary, "
                 "healthy motor: "
              << _motor.info.motor_id << " velocity=" << state.velocity
              << " rad/s error=" << static_cast<int>(state.error_code) << '\n';
    return false;
  }

  damiao_canbus::DamiaoWorkMode expected;
  if (_motor.info.initial_mode == "velocity")
    expected = damiao_canbus::DamiaoWorkMode::VELOCITY;
  else if (_motor.info.initial_mode == "torque_position")
    expected = damiao_canbus::DamiaoWorkMode::TORQUE_POSITION;
  else if (_motor.info.initial_mode == "position_velocity")
    expected = damiao_canbus::DamiaoWorkMode::POSITION_VELOCITY;
  else
    expected = damiao_canbus::DamiaoWorkMode::MIT;
  // Some deployed firmware does not answer mode queries. Query briefly, then
  // use the configured startup mode only for local CAN command-ID encoding.
  if (damiao->QueryWorkMode(*_motor.bus))
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  const auto reported_mode = damiao->GetWorkMode();
  if (reported_mode != damiao_canbus::DamiaoWorkMode::MIT &&
      reported_mode != expected) {
    std::cerr
        << "[zero_calibration] reported mode differs from configured mode: "
        << _motor.info.motor_id << '\n';
    return false;
  }
  if (reported_mode != expected)
    std::cout << "[zero_calibration] mode reply unavailable; using configured "
                 "mode for "
              << _motor.info.motor_id << '\n';
  damiao->SetWorkMode_Internal(expected);

  std::cout << "当前电机=" << _motor.info.motor_id
            << " 位置=" << state.position * _motor.info.direction
            << " rad；不会发送运动命令。\n"
               "确认已在物理零位，输入完整电机 ID 以写入零点："
            << std::flush;
  std::string confirm;
  if (!std::getline(std::cin, confirm) || confirm != _motor.info.motor_id) {
    std::cout << "已取消，未写入零点。\n";
    return false;
  }
  const auto previous_samples = samples->load();
  if (!RequestFeedback(_motor)) return false;
  const auto verify_start = std::chrono::steady_clock::now();
  while (rclcpp::ok() && samples->load() == previous_samples &&
         std::chrono::steady_clock::now() - verify_start <
             std::chrono::seconds(1))
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  if (samples->load() == previous_samples) {
    std::cerr << "[zero_calibration] no fresh feedback before zero write: "
              << _motor.info.motor_id << '\n';
    return false;
  }
  const auto current = _motor.device->GetState();
  if (current.error_code != 0 || !std::isfinite(current.position) ||
      !std::isfinite(current.velocity) || std::abs(current.velocity) > 0.1 ||
      std::abs(current.position - state.position) > 0.02) {
    std::cerr << "[zero_calibration] motor moved or faulted before zero write: "
              << _motor.info.motor_id << '\n';
    return false;
  }
  return SaveZero(_motor);
}

/**
 * @brief 恢复启动模式并重复发送失能帧。
 * @param _motor 已初始化的电机，设备及借用总线须保持有效。
 */
void StopAndDisable(RuntimeMotor& _motor) {
  RestoreMode(_motor);
  // A single disable frame can be lost on a busy CAN-FD bus. Repeat it as the
  // existing arm driver does so every calibration exit leaves the motor off.
  for (int attempt = 0; attempt < 4; ++attempt) {
    Enable(_motor, false);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
}

/**
 * @brief 执行单台电机的碰撞归零步骤并完成退出清理。
 * @param _motor 已初始化的目标电机。
 * @param _step 已校验的归零步骤。
 * @return 碰撞、零位移动及写零命令均成功时返回 true。
 */
bool RunStep(RuntimeMotor& _motor, const Step& _step) {
  // 先切换速度模式，确保后续使能帧使用正确的模式 CAN ID。
  if (!SwitchVelocityMode(_motor)) {
    StopAndDisable(_motor);
    return false;
  }
  // Mode switch and enable feedback are asynchronous; do not move until ready.
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  if (!WaitForEnabledFeedback(_motor)) {
    StopAndDisable(_motor);
    return false;
  }
  bool success = false;
  if (_step.mode == "single_side") {
    double limit = 0.0;
    if (!DetectCollision(_motor, _step.direction, _step, limit)) {
      std::cerr << "[zero_calibration] failed at single-side collision: "
                << _step.motor_id << '\n';
    } else if (!MoveTo(_motor, limit + _step.offset_rad, _step.center_velocity,
                       _step.position_tolerance_rad, _step.center_timeout_s)) {
      std::cerr << "[zero_calibration] failed to move to single-side zero: "
                << _step.motor_id << '\n';
    } else {
      success = SaveZero(_motor);
      if (!success)
        std::cerr << "[zero_calibration] failed to save zero: "
                  << _step.motor_id << '\n';
    }
  } else {
    double first = 0.0, second = 0.0;
    // 第二次碰撞使用相反方向，两个碰撞位置的中点作为零位。
    if (!DetectCollision(_motor, _step.direction, _step, first)) {
      std::cerr << "[zero_calibration] failed at first collision: "
                << _step.motor_id << '\n';
    } else if (!DetectCollision(_motor, -_step.direction, _step, second,
                                first)) {
      std::cerr << "[zero_calibration] failed at second collision: "
                << _step.motor_id << '\n';
    } else if (!(std::abs(second - first) >= 0.1)) {
      std::cerr << "[zero_calibration] limits too close: motor="
                << _step.motor_id << " first=" << first << " second=" << second
                << " rad\n";
    } else {
      const double center = 0.5 * (first + second);
      std::cout << "[zero_calibration] moving to center: motor="
                << _step.motor_id << " first=" << first << " second=" << second
                << " target=" << center << " rad\n";
      if (!MoveTo(_motor, center, _step.center_velocity,
                  _step.position_tolerance_rad, _step.center_timeout_s)) {
        std::cerr << "[zero_calibration] failed to move to center: "
                  << _step.motor_id << '\n';
      } else {
        success = SaveZero(_motor);
        if (!success)
          std::cerr << "[zero_calibration] failed to save zero: "
                    << _step.motor_id << '\n';
      }
    }
  }
  StopAndDisable(_motor);
  return success;
}

/**
 * @brief 独立标零工具的命令行选项。
 */
struct Options {
  /// @brief 选择单台电机；空值表示尚未指定。
  std::optional<std::string> motor_id;
  /// @brief 驱动配置目录，缺省使用安装目录。
  std::optional<std::string> config_dir;
  /// @brief 归零步骤 YAML 路径，缺省优先使用源码目录。
  std::optional<std::string> steps_file;
  /// @brief 是否只校验配置而不打开 CAN。
  bool check{false};
  /// @brief 是否跳过自动归零前的交互确认。
  bool assume_yes{false};
  /// @brief 是否输出使用说明。
  bool help{false};
};

/**
 * @brief 解析标零工具选项，保留 ROS 专用参数给 rclcpp。
 * @param _argc 命令行参数数量。
 * @param _argv 命令行参数数组。
 * @return 解析后的选项。
 * @throws std::runtime_error 存在未知选项或必需的选项值缺失。
 */
Options ParseOptions(int _argc, char** _argv) {
  Options options;
  for (int i = 1; i < _argc; ++i) {
    const std::string arg = _argv[i];
    // Leave ROS-specific arguments to rclcpp.
    if (arg == "--ros-args") break;
    if (arg == "--help" || arg == "-h") {
      options.help = true;
      return options;
    }
    if (arg == "--check") {
      options.check = true;
      continue;
    }
    if (arg == "--yes") {
      options.assume_yes = true;
      continue;
    }
    if (arg == "--config-dir") {
      if (i + 1 >= _argc || std::string(_argv[i + 1]).empty())
        throw std::runtime_error("--config-dir requires a directory");
      options.config_dir = _argv[++i];
      continue;
    }
    if (arg == "--steps-file") {
      if (i + 1 >= _argc || std::string(_argv[i + 1]).empty())
        throw std::runtime_error("--steps-file requires a YAML path");
      options.steps_file = _argv[++i];
      continue;
    }
    if (arg == "--motor-id" || arg == "-m") {
      if (i + 1 >= _argc || std::string(_argv[i + 1]).empty()) {
        throw std::runtime_error("--motor-id requires a motor id");
      }
      options.motor_id = _argv[++i];
      continue;
    }
    throw std::runtime_error("unknown argument: " + arg);
  }
  return options;
}

/**
 * @brief 交互选择自动归零范围或手动写零电机。
 * @param _infos 可用电机配置。
 * @param _manual_zero 选择单台时输出是否执行手动写零。
 * @return 选中的电机 ID；选择全部自动归零时返回空值。
 * @throws std::runtime_error 输入中断、选项无效或电机不存在。
 */
std::optional<std::string> ChooseMotors(
    const std::unordered_map<std::string, MotorInfo>& _infos,
    bool& _manual_zero) {
  std::cout << "归零范围：\n"
               "  1. 所有已配置电机依次归零\n"
               "  2. 指定单个电机归零\n"
               "  3. 手动将单个电机当前位置保存为零点（不运动）\n"
               "请输入 1、2 或 3："
            << std::flush;
  std::string choice;
  if (!std::getline(std::cin, choice))
    throw std::runtime_error("未选择归零范围");
  if (choice == "1") return std::nullopt;
  if (choice != "2" && choice != "3")
    throw std::runtime_error("无效选项，请输入 1、2 或 3");
  _manual_zero = choice == "3";

  std::vector<std::string> ids;
  for (const auto& [id, info] : _infos) {
    (void)info;
    ids.push_back(id);
  }
  std::sort(ids.begin(), ids.end());
  std::cout << "可选电机 ID：\n";
  for (const auto& id : ids) std::cout << "  " << id << '\n';
  std::cout << "请输入完整电机 ID：" << std::flush;
  std::string id;
  if (!std::getline(std::cin, id) || _infos.find(id) == _infos.end())
    throw std::runtime_error("无效电机 ID，请输入列表中的完整 ID");
  return id;
}

}  // namespace
}  // namespace tele_arm_driver

/**
 * @brief 执行独立 CAN 标零或仅校验归零配置。
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return 成功或取消返回 0；配置、初始化或标零失败返回 1。
 */
int main(int argc, char** argv) {
  using namespace tele_arm_driver;
  rclcpp::init(argc, argv);
  try {
    const auto options = ParseOptions(argc, argv);
    if (options.help) {
      std::cout
          << "Usage: zero_calibration_node [--config-dir DIR] "
             "[--steps-file YAML] "
             "[--motor-id MOTOR_ID] [--check] [--yes]\n"
             "  --check validates configuration without opening CAN.\n"
             "  Without --motor-id, menu offers all, one, or manual zero.\n"
             "  Default steps file: config/zero_calibration.yaml.\n";
      rclcpp::shutdown();
      return 0;
    }
    const auto share =
        ament_index_cpp::get_package_share_directory("tele_arm_driver");
    const auto config_dir = options.config_dir.value_or(share + "/config");
    const auto steps_file =
        options.steps_file
            ? *options.steps_file
            : DefaultZeroCalibrationFile(options.config_dir.value_or(""));
    ParamsFactory::GetInstance().Init(config_dir);
    if (!ParamsFactory::GetInstance().LoadParams())
      throw std::runtime_error("parameter loading failed");

    const auto& infos = GetArmParams().GetMotorsInfo();
    std::optional<std::string> selected_motor = options.motor_id;
    bool manual_zero = false;
    if (!options.check && !selected_motor)
      selected_motor = ChooseMotors(infos, manual_zero);

    std::vector<Step> steps;
    if (!manual_zero && !ParseSteps(steps_file, selected_motor, steps))
      throw std::runtime_error("invalid zero calibration configuration");
    for (const auto& step : steps)
      if (infos.find(step.motor_id) == infos.end())
        throw std::runtime_error("motor not enabled in driver config: " +
                                 step.motor_id);
    if (options.check) {
      // 检查模式到此结束，下面才创建 CAN 总线并可能驱动电机。
      for (const auto& step : steps)
        std::cout << step.motor_id << " " << step.mode
                  << " direction=" << step.direction
                  << " velocity=" << step.velocity << " rad/s"
                  << " torque_threshold=" << step.torque_threshold << " Nm\n";
      std::cout << "ZERO_CONFIG_OK; no CAN opened\n";
      rclcpp::shutdown();
      return 0;
    }
    std::cout << "Independent CAN zero calibration. Ensure tele_arm_driver is "
                 "stopped.\n";
    if (!manual_zero) {
      for (size_t i = 0; i < steps.size(); ++i)
        std::cout << i + 1 << ". " << steps[i].motor_id << " (" << steps[i].mode
                  << ")\n";
      if (!options.assume_yes) {
        std::cout << "Type 'yes' to continue: " << std::flush;
        std::string confirm;
        if (!std::getline(std::cin, confirm) || confirm != "yes") return 0;
      }
    }

    // 标零进程独立持有总线，执行时主驱动应已停止。
    const auto& can_cfg = GetCanParams().GetCanBusParam();
    std::map<std::string, std::unique_ptr<damiao_canbus::CANBus>> buses;
    for (const auto& [name, cfg] : can_cfg) {
      auto bus =
          std::make_unique<damiao_canbus::CANBus>(cfg.interface, cfg.enable_fd);
      if (!bus->IsInitialized())
        throw std::runtime_error("CAN init failed: " + name);
      bus->EnableAutoTimeoutProtection(false);
      buses[name] = std::move(bus);
    }
    std::map<std::string, RuntimeMotor> motors;
    std::vector<std::string> motor_ids;
    if (manual_zero)
      motor_ids.push_back(*selected_motor);
    else
      for (const auto& step : steps) motor_ids.push_back(step.motor_id);
    for (const auto& motor_id : motor_ids) {
      if (motors.count(motor_id)) continue;
      auto info_it = infos.find(motor_id);
      if (info_it == infos.end())
        throw std::runtime_error("motor not found: " + motor_id);
      auto bus_it = buses.find(info_it->second.bus_name);
      if (bus_it == buses.end())
        throw std::runtime_error("CAN bus not found: " +
                                 info_it->second.bus_name);
      RuntimeMotor runtime{info_it->second, bus_it->second.get(), nullptr};
      runtime.device = CreateMotor(runtime.info, *runtime.bus);
      if (!runtime.device || !runtime.bus->RegisterDevice(runtime.device))
        throw std::runtime_error("motor init failed: " + motor_id);
      auto counter = runtime.sample_count;
      runtime.device->SetStateCallback(
          [counter](std::uint8_t, const damiao_canbus::JointState&) {
            ++*counter;
          });
      motors.emplace(motor_id, std::move(runtime));
    }
    for (auto& [name, bus] : buses) {
      (void)name;
      bus->StartReceiveThread();
    }
    if (manual_zero) {
      const bool ok = SaveCurrentPositionAsZero(motors.at(*selected_motor));
      for (auto& [name, bus] : buses) {
        (void)name;
        bus->StopReceiveThread();
      }
      rclcpp::shutdown();
      return ok ? 0 : 1;
    }
    int failures = 0;
    for (const auto& step : steps) {
      auto& motor = motors.at(step.motor_id);
      const bool ok = RunStep(motor, step);
      std::cout << (ok ? "OK   " : "FAIL ") << step.motor_id << "\n";
      if (!ok) ++failures;
    }
    for (auto& [id, motor] : motors) {
      (void)id;
      Enable(motor, false);
    }
    for (auto& [name, bus] : buses) {
      (void)name;
      bus->StopReceiveThread();
    }
    rclcpp::shutdown();
    return failures == 0 ? 0 : 1;
  } catch (const std::exception& e) {
    std::cerr << "Zero calibration failed: " << e.what() << "\n";
    rclcpp::shutdown();
    return 1;
  }
}
