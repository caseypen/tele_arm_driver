#pragma once

#include <tele_arm_msgs/msg/actuator_state.hpp>
#include <tele_arm_msgs/msg/motor_command.hpp>
#include <tele_arm_msgs/srv/get_mit_reference.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <optional>
#include <string>
#include <unordered_map>

namespace tele_arm_driver {

/**
 * @brief 缓存命令与真实 CAN 反馈，并管理超时后的保持状态。
 * @details 内部不加锁；调用方须串行化所有访问。驱动通过
 * latest_commands_mutex_ 保护本对象，反馈发布不能刷新 CAN 采样时效。
 */
class MotorCommandCache {
 public:
  /// @brief 命令与反馈时效使用的单调时钟。
  using Clock = std::chrono::steady_clock;
  /// @brief 驱动接收的单电机命令。
  using Command = tele_arm_msgs::msg::MotorCommand;

 private:
  /**
   * @brief 超时后继续发送命令的保持策略。
   */
  enum class HoldKind {
    /// @brief 未交接，按普通命令超时处理。
    kNone,
    /// @brief 显式交接的静止 MIT 参考。
    kMit,
    /// @brief 位置速度模式超时后保持原位置。
    kPosition
  };

  /**
   * @brief 单电机命令、有效期起点和保持状态。
   */
  struct Entry {
    /// @brief 最近接受的命令。
    Command command;
    /// @brief MIT 原参考时刻或其他模式的命令接收时刻。
    Clock::time_point receipt;
    /// @brief 当前保持策略。
    HoldKind hold = HoldKind::kNone;
  };

  /**
   * @brief 真实 CAN 反馈及保持目标所需的边界。
   */
  struct Feedback {
    /// @brief 最近收到的真实电机状态。
    tele_arm_msgs::msg::ActuatorState state;
    /// @brief CAN 反馈接收时刻。
    Clock::time_point receipt;
    /// @brief 逻辑位置下限，单位弧度。
    double lower;
    /// @brief 逻辑位置上限，单位弧度。
    double upper;
    /// @brief 力矩绝对值上限，单位牛米；非正值表示不检查。
    double torque_limit;
  };

 public:
  /**
   * @brief 校验并缓存单电机命令。
   * @param _command 待缓存的命令。
   * @param _receipt 命令接收时刻。
   * @param _reference_time MIT 原参考时刻；缺省时使用接收时刻。
   * @return 模式、数值及 MIT 参考时效合法时返回 true。
   * @details 拒绝时保留原缓存；完全相同的 MIT 命令保留已有交接状态。
   */
  bool Store(const Command& _command, Clock::time_point _receipt,
             std::optional<Clock::time_point> _reference_time = {}) {
    const auto origin = _reference_time.value_or(_receipt);
    if (_command.control_mode == 4 &&
        (origin > _receipt ||
         _receipt - origin > std::chrono::milliseconds(20)))
      return false;
    if (_command.control_mode != 0 &&
        (_command.control_mode < 2 || _command.control_mode > 5))
      return false;
    for (double value :
         {_command.position, _command.velocity, _command.torque, _command.kp,
          _command.kd, _command.velocity_limit, _command.torque_limit})
      if (!std::isfinite(value)) return false;
    const auto prior = entries_.find(_command.motor_id);
    if (_command.control_mode != 4) sent_mit_.erase(_command.motor_id);
    const bool mit_held = prior != entries_.end() &&
                          prior->second.hold == HoldKind::kMit &&
                          prior->second.command == _command;
    entries_[_command.motor_id] = {
        _command, _command.control_mode == 4 ? origin : _receipt,
        mit_held ? HoldKind::kMit : HoldKind::kNone};
    return true;
  }

  /**
   * @brief 记录真实 CAN 回复及对应的运动边界。
   * @param _state 本次 CAN 回复转换得到的状态。
   * @param _receipt CAN 回复接收时刻。
   * @param _lower 逻辑位置下限，单位弧度。
   * @param _upper 逻辑位置上限，单位弧度。
   * @param _torque_limit 力矩绝对值上限，单位牛米；非正值表示不检查。
   */
  void Observe(const tele_arm_msgs::msg::ActuatorState& _state,
               Clock::time_point _receipt, double _lower, double _upper,
               double _torque_limit) {
    feedback_[_state.motor_id] = {_state, _receipt, _lower, _upper,
                                  _torque_limit};
  }

  /**
   * @brief 读取最近一次真实 CAN 快照，不刷新采样时间或反馈时效。
   * @param _id 电机 ID。
   * @return 最近一次反馈副本；尚未收到反馈时返回空值。
   */
  std::optional<tele_arm_msgs::msg::ActuatorState> ReadFeedback(
      const std::string& _id) const {
    const auto it = feedback_.find(_id);
    if (it == feedback_.end()) return std::nullopt;
    return it->second.state;
  }

  /**
   * @brief 验证四关节后，将静止 MIT 目标交接为持续保持状态。
   * @param _ids 四关节电机 ID。
   * @param _now 当前单调时钟时刻。
   * @param _max_age 命令有效期。
   * @param _feedback_age CAN 反馈有效期。
   * @param _reason 接收交接结果或失败原因。
   * @return 四路命令及反馈均满足交接条件时返回 true。
   * @details 任一关节验证失败时，所有关节的交接状态均不改变。
   */
  bool HoldMit(const std::array<std::string, 4>& _ids, Clock::time_point _now,
               std::chrono::milliseconds _max_age,
               std::chrono::duration<double> _feedback_age,
               std::string& _reason) {
    for (const auto& id : _ids) {
      const auto it = entries_.find(id);
      if (it == entries_.end() || _now < it->second.receipt ||
          _now - it->second.receipt >= _max_age ||
          !Healthy(id, _now, _feedback_age, 4)) {
        _reason = id + ": fresh enabled MIT feedback and command required";
        return false;
      }
      const auto& command = it->second.command;
      const auto& limits = feedback_.at(id);
      if (command.control_mode != 4 || std::abs(command.velocity) > 1e-10 ||
          command.kp <= 0.0 || command.kd <= 0.0 || command.kp > 500.0 ||
          command.kd > 5.0 || command.position < limits.lower ||
          command.position > limits.upper) {
        _reason = id + ": stationary bounded MIT position reference required";
        return false;
      }
    }
    for (const auto& id : _ids) entries_.at(id).hold = HoldKind::kMit;
    _reason = "Driver retains the stationary MIT reference";
    return true;
  }

  /**
   * @brief 根据命令时效与反馈健康状态生成本周期命令。
   * @param _id 电机 ID。
   * @param _now 当前单调时钟时刻。
   * @param _max_age 命令有效期。
   * @param _feedback_age 保持状态所需的 CAN 反馈有效期。
   * @return 可发送的命令；缓存中没有该电机时返回空值。
   * @details 超时后速度模式发零速度；非夹爪位置模式仅在反馈健康且
   * 目标未越界时保持原位置；未交接的 MIT 失能。夹爪位置和力位命令
   * 延续原目标。保持期间反馈异常会撤销保持并缓存失能命令。
   */
  std::optional<Command> Read(const std::string& _id, Clock::time_point _now,
                              std::chrono::milliseconds _max_age,
                              std::chrono::duration<double> _feedback_age =
                                  std::chrono::milliseconds(50)) {
    const auto it = entries_.find(_id);
    if (it == entries_.end()) return std::nullopt;
    auto& entry = it->second;
    auto command = entry.command;
    if (entry.hold != HoldKind::kNone &&
        !Healthy(_id, _now, _feedback_age, command.control_mode)) {
      Command stop;
      stop.motor_id = _id;
      entry = {stop, _now, HoldKind::kNone};
      return stop;
    }
    const bool gripper = _id == "head_arm_gripper" || _id == "tail_arm_gripper";
    const bool gripper_hold =
        gripper && (command.control_mode == 3 || command.control_mode == 5);
    if (!gripper_hold && entry.hold == HoldKind::kNone &&
        _now - entry.receipt >= _max_age) {
      if (command.control_mode == 3 && !gripper &&
          Healthy(_id, _now, _feedback_age, 3)) {
        const auto& limits = feedback_.at(_id);
        if (command.position >= limits.lower &&
            command.position <= limits.upper) {
          entry.command.velocity = 0.0;
          entry.hold = HoldKind::kPosition;
          return entry.command;
        }
      }
      Command stop;
      stop.motor_id = _id;
      stop.control_mode = command.control_mode == 2 ? 2 : 0;
      return stop;
    }
    // 在原超时内按 500 Hz 续接短时缺失的 MIT 位置参考。
    // 从原参考时刻计时，迟到包不会使参考退回过去或刷新原期限。
    if (command.control_mode == 4 && entry.hold == HoldKind::kNone) {
      const auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
                           _now - entry.receipt)
                           .count();
      const double interval =
          (std::clamp(age, decltype(age){0}, decltype(age){20}) / 2) * .002;
      command.position += command.velocity * interval;
    }
    return command;
  }

  /**
   * @brief 清除指定电机的命令与保持状态，保留真实反馈。
   * @param _id 电机 ID。
   */
  void erase(const std::string& _id) {
    entries_.erase(_id);
    sent_mit_.erase(_id);
  }

  /**
   * @brief 清除全部命令与保持状态，保留真实反馈。
   */
  void clear() {
    entries_.clear();
    sent_mit_.clear();
  }

  // Bus writes and lookups share the command-cache mutex. A query never refreshes a HOLD.
  void RecordMitWrite(const Command& command, double bounded_position,
                      bool success, Clock::time_point now) {
    if (!success) {
      sent_mit_.erase(command.motor_id);
      return;
    }
    auto& sent = sent_mit_[command.motor_id];
    sent.first = command;
    sent.first.position = bounded_position;
    sent.second = now;
  }

  using Reference = tele_arm_msgs::srv::GetMitReference::Response;
  Reference GetMitReference(const std::string& id, Clock::time_point now,
                            std::chrono::duration<double> max_age) const {
    Reference result;
    result.age_s = -1.0;
    const auto entry = entries_.find(id);
    if (entry == entries_.end()) {
      result.state = Reference::NO_REFERENCE;
      return result;
    }
    const auto sent = sent_mit_.find(id);
    if (entry->second.command.control_mode != 4 || sent == sent_mit_.end() ||
        now < sent->second.second || now - sent->second.second >= max_age ||
        !Healthy(id, now, max_age, 4)) return result;
    result.command = sent->second.first;
    result.age_s = std::chrono::duration<double>(now - sent->second.second).count();
    result.state = entry->second.hold == HoldKind::kMit &&
                           result.command == entry->second.command
                       ? Reference::DRIVER_HOLD : Reference::STREAMING;
    return result;
  }

 private:
  /**
   * @brief 检查反馈时效、模式、连接状态与运动边界。
   * @param _id 电机 ID。
   * @param _now 当前单调时钟时刻。
   * @param _max_age CAN 反馈有效期。
   * @param _mode 预期工作模式。
   * @return 反馈满足全部保持条件时返回 true。
   */
  bool Healthy(const std::string& _id, Clock::time_point _now,
               std::chrono::duration<double> _max_age, int _mode) const {
    const auto found = feedback_.find(_id);
    if (found == feedback_.end()) return false;
    const auto& row = found->second;
    const auto& state = row.state;
    return _now >= row.receipt && _now - row.receipt < _max_age &&
           state.motor_id == _id && state.is_connected && state.is_enabled &&
           state.error_code == 0 && state.work_mode == _mode &&
           std::isfinite(state.position) && std::isfinite(state.velocity) &&
           std::isfinite(state.torque) && state.position >= row.lower &&
           state.position <= row.upper &&
           (row.torque_limit <= 0.0 ||
            std::abs(state.torque) <= row.torque_limit);
  }

 private:
  /// @brief 电机 ID 到最新命令和保持状态的映射。
  std::unordered_map<std::string, Entry> entries_;
  std::unordered_map<std::string, std::pair<Command, Clock::time_point>> sent_mit_;
  /// @brief 电机 ID 到真实 CAN 反馈与边界的映射。
  std::unordered_map<std::string, Feedback> feedback_;
};

}  // namespace tele_arm_driver
