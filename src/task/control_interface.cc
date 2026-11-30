#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <utility>
#include <vector>

#include "task/control_interface.h"
#include "task/arm_driver_task.h"
#include "utils/logger.h"

namespace tele_arm_driver {
namespace {

/// @brief 臂分组中的关节数量。
constexpr std::size_t kArmJointCount = 4;
/// @brief 夹爪在五路反馈数组中的索引。
constexpr std::size_t kGripperIndex = kArmJointCount;
/// @brief 四关节与夹爪的总数量。
constexpr std::size_t kMotorCount = kArmJointCount + 1;

/**
 * @brief 将已校验的绝对命名空间整理为单个斜杠结尾的话题前缀。
 * @param _name 绝对 ROS 命名空间副本。
 * @return 用于拼接话题名称的前缀。
 */
std::string TopicPrefix(std::string _name) {
  while (_name.size() > 1 && _name.back() == '/') {
    _name.pop_back();
  }
  if (_name != "/") {
    _name += '/';
  }
  return _name;
}

}  // namespace

ControlInterface::ControlInterface(ArmDriverTask& _driver,
                                   MotionInterfaceConfig _config)
    : driver_(_driver), config_(std::move(_config)) {}

void ControlInterface::Initialize() {
  const auto* first_motor = driver_.GetMotorInfo(config_.arm_group + "_j1");
  if (!first_motor)
    throw std::invalid_argument(
        "Motion interface enabled for " + config_.arm_group +
        " but its motors are absent; enable " + config_.arm_group +
        " in enabled_buses or disable it in motion_interface_params.yaml");
  mit_mode_ = first_motor->initial_mode == "mit";
  feedback_ = std::make_unique<MotorFeedback>(config_.arm_group,
                                              config_.feedback_timeout_s,
                                              mit_mode_ ? WM_MIT : WM_VELOCITY);

  ValidateMotors();
  const auto topic_prefix = TopicPrefix(config_.namespace_name);
  RegisterTopics(topic_prefix);

  LOG_INFO("Native control interface enabled for {} at {}", config_.arm_group,
           topic_prefix);
}

std::array<MotorInfo*, 5> ControlInterface::ValidateMotors() {
  const auto& ids = feedback_->motor_ids();
  std::array<MotorInfo*, kMotorCount> motors{};
  const char* joint_mode = mit_mode_ ? "mit" : "velocity";

  for (std::size_t i = 0; i < ids.size(); ++i) {
    auto* info = driver_.GetMotorInfo(ids[i]);
    const char* expected_mode =
        i == kGripperIndex ? "torque_position" : joint_mode;
    if (!info || !info->device) {
      throw std::invalid_argument("Motion interface requires motor " + ids[i]);
    }
    if (info->initial_mode != expected_mode) {
      throw std::invalid_argument("Motor " + ids[i] + " must start in " +
                                  expected_mode + " mode");
    }
    motors[i] = info;
  }
  return motors;
}

void ControlInterface::RegisterTopics(const std::string& _topic_prefix) {
  const auto qos = rclcpp::QoS(1).reliable();
  state_pub_ = driver_.node_->create_publisher<tele_arm_msgs::msg::MotorState>(
      _topic_prefix + "motor_states", qos);
  velocity_sub_ = driver_.node_->create_subscription<
      tele_arm_msgs::msg::MotorVelocityCommand>(
      _topic_prefix + "motor_velocity_command", qos,
      [this](tele_arm_msgs::msg::MotorVelocityCommand::ConstSharedPtr _input) {
        if (!QueueMotorVelocities(*_input)) {
          RCLCPP_WARN_THROTTLE(driver_.node_->get_logger(),
                               *driver_.node_->get_clock(), 1000,
                               "Rejected motor velocity command");
        }
      });
  gripper_sub_ = driver_.node_->create_subscription<
      tele_arm_msgs::msg::GripperPositionCommand>(
      _topic_prefix + "gripper_motor_position_command", qos,
      [this](
          tele_arm_msgs::msg::GripperPositionCommand::ConstSharedPtr _input) {
        if (!QueueGripperPosition(*_input)) {
          RCLCPP_WARN_THROTTLE(driver_.node_->get_logger(),
                               *driver_.node_->get_clock(), 1000,
                               "Rejected gripper position command");
        }
      });
}

bool ControlInterface::QueueMotorVelocities(
    const tele_arm_msgs::msg::MotorVelocityCommand& _input) {
  // MIT 模式由臂分组命令控制，这一路只接受速度模式命令。
  if (mit_mode_ || !feedback_ || _input.motor_names.size() != kArmJointCount ||
      _input.velocities.size() != kArmJointCount) {
    return false;
  }
  const auto& names = MotorFeedback::motor_names();
  const auto& ids = feedback_->motor_ids();
  std::array<bool, kArmJointCount> seen{};
  std::vector<tele_arm_msgs::msg::MotorCommand> commands(kArmJointCount);
  // 先检查整组命令，再替换发送缓存。
  for (std::size_t i = 0; i < kArmJointCount; ++i) {
    const auto found = std::find(names.begin(), names.begin() + kArmJointCount,
                                 _input.motor_names[i]);
    const auto index = static_cast<std::size_t>(found - names.begin());
    if (index >= kArmJointCount || seen[index] ||
        !std::isfinite(_input.velocities[i])) {
      return false;
    }
    seen[index] = true;
    commands[index].motor_id = ids[index];
    commands[index].control_mode = WM_VELOCITY;
    commands[index].velocity = _input.velocities[i];
  }
  return driver_.UpdateArmMotorCommands(commands, config_.arm_group.c_str());
}

bool ControlInterface::QueueGripperPosition(
    const tele_arm_msgs::msg::GripperPositionCommand& _input) {
  if (!feedback_ || !std::isfinite(_input.position)) {
    return false;
  }
  // 夹爪沿用力位模式，速度与电流上限取自启动参数。
  tele_arm_msgs::msg::MotorCommand command;
  command.motor_id = feedback_->motor_ids()[kGripperIndex];
  command.control_mode = WM_TORQUE_POSITION;
  command.position = _input.position;
  command.velocity_limit = config_.gripper_velocity_limit;
  command.torque_limit = config_.gripper_current_limit;
  driver_.UpdateMotorCommands({command});
  return true;
}

bool ControlInterface::ContainsMotor(const std::string& _motor_id) const {
  const auto& ids = feedback_->motor_ids();
  return std::find(ids.begin(), ids.end(), _motor_id) != ids.end();
}

void ControlInterface::RecordFeedback(
    const std::string& _motor_id,
    const tele_arm_msgs::msg::ActuatorState& _state,
    MotorFeedback::Clock::time_point _receipt) {
  const auto& ids = feedback_->motor_ids();
  const auto found = std::find(ids.begin(), ids.end(), _motor_id);
  if (found != ids.end())
    feedback_->Record(found - ids.begin(), _state, _receipt);
}

void ControlInterface::PublishFeedback() {
  const auto feedback = feedback_->Feedback(MotorFeedback::Clock::now());
  if (feedback) state_pub_->publish(*feedback);
}
}  // namespace tele_arm_driver
