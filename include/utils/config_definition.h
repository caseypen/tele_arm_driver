#ifndef CONFIG_DEFINITION_H
#define CONFIG_DEFINITION_H

#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>
#include <damiao_canbus/damiao_canbus.hpp>

namespace tele_arm_driver {

/**
 * @brief 电机工作模式
 */
enum WorkMode {
  /// @brief 空闲模式
  WM_IDLE = 0,
  /// @brief 速度模式
  WM_VELOCITY = 2,
  /// @brief 位置速度模式
  WM_POSITION_VELOCITY = 3,
  /// @brief 达妙 MIT 模式
  WM_MIT = 4,
  /// @brief 力位混控模式
  WM_TORQUE_POSITION = 5,
  /// @brief 未知模式
  WM_UNKNOW = 255,
};

/**
 * @brief CAN 总线硬件配置参数
 */
struct CanBusConfig {
  /// @brief Linux CAN 网络接口名称
  std::string interface;
  /// @brief 是否启用 CAN FD
  bool enable_fd;
  /// @brief 控制循环频率 (Hz)
  int frequency;
  /// @brief 设备断联判定超时时间 (毫秒 ms)
  int timeout_ms;
  /// @brief CAN 帧间最小延时 (微秒 us)
  int inter_frame_delay_us;
};

/**
 * @brief 电机信息
 */
struct MotorInfo {
  /// @brief 电机id
  std::string motor_id;
  /// @brief 电机类型
  std::string motor_type;
  /// @brief can id
  uint8_t can_id;
  /// @brief master id
  uint8_t master_id;
  /// @brief bus名称
  std::string bus_name;
  /// @brief 初始模式
  std::string initial_mode;
  /// @brief 启动自动标零时是否选择此电机
  bool auto_zero = false;
  /// @brief 方向
  int direction;
  /// @brief 关节设备
  std::shared_ptr<damiao_canbus::JointDevice> device;
  /// @brief 位置最大值
  double max_pos;
  /// @brief 位置最小值
  double min_pos;
  /// @brief 非夹爪分组命令的力矩阈值 (Nm)，0 表示不检查
  double torque_threshold = 0.0;
  /// @brief 协议编解码范围；未配置时使用 SDK 默认值
  std::optional<damiao_canbus::DamiaoParams> protocol_limits;
  /// @brief 上一次的断联状态
  bool last_disconnected_state = false;
};

/**
 * @brief 机械臂基础参数
 */
struct ArmBasicConfig {
  /// @brief CAN 总线配置映射表
  std::unordered_map<std::string, CanBusConfig> can_buses;

  /// @brief 电机命令订阅话题 (Topic)
  std::string motor_command_topic;
  /// @brief 前臂命令订阅话题
  std::string head_arm_cmd_topic;
  /// @brief 后臂命令订阅话题
  std::string tail_arm_cmd_topic;
  /// @brief 前夹爪命令订阅话题
  std::string head_gripper_cmd_topic;
  /// @brief 后夹爪命令订阅话题
  std::string tail_gripper_cmd_topic;

  /// @brief 前臂状态发布话题
  std::string head_arm_state_topic;
  /// @brief 后臂状态发布话题
  std::string tail_arm_state_topic;
  /// @brief 前夹爪状态发布话题
  std::string head_gripper_state_topic;
  /// @brief 后夹爪状态发布话题
  std::string tail_gripper_state_topic;

  /// @brief 电机使能服务 (Service)
  std::string enable_motor_service;
  /// @brief 设置电机模式服务 (Service)
  std::string set_motor_mode_service;
  /// @brief 设置电机零点服务 (Service)
  std::string set_motor_zero_service;
  /// @brief 状态发布频率 (Hz)
  int state_publish_rate;
  /// @brief 命令最大允许延迟 (毫秒 ms)
  int max_command_age_ms;
};

}  // namespace tele_arm_driver

#endif
