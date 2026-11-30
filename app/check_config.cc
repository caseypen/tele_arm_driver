#include "params/params_factory.h"
#include <iostream>
#include <cmath>
/**
 * @brief 离线加载并输出驱动配置，不打开 ROS 或 CAN。
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组，唯一选项为配置目录。
 * @return 配置有效返回 0，加载失败返回 1，参数数量错误返回 2。
 */
int main(int argc, char **argv) {
  if (argc != 2) {
    std::cerr << "usage: check_driver_config CONFIG_DIR\n";
    return 2;
  }
  try {
    // 仅解析配置并输出结果，不创建 ROS 节点或打开 CAN 总线。
    auto &p = tele_arm_driver::ParamsFactory::GetInstance();
    p.Init(argv[1]);
    if (!p.LoadParams()) return 1;
    for (const auto &[name, can] : p.GetCanParamPtr()->GetCanBusParam())
      std::cout << "CAN " << name
                << " interface=" << can.interface << " fd=" << can.enable_fd
                << " frequency=" << can.frequency
                << " timeout_ms=" << can.timeout_ms << '\n';
    for (const auto &[name, info] : p.GetArmParamPtr()->GetMotorsInfo()) {
      std::cout << name << " bus=" << info.bus_name
                << " id=" << int(info.can_id)
                << " master=" << int(info.master_id)
                << " type=" << info.motor_type
                << " direction=" << info.direction
                << " mode=" << info.initial_mode << '\n';
      if (info.protocol_limits) {
        const auto &c = *info.protocol_limits;
        std::cout << name << " codec=" << c.p_max << "," << c.v_max << ","
                  << c.t_max << "," << c.kp_max << "," << c.kd_max << '\n';
      }
    }
    const auto &motion = p.GetMotionParamPtr()->GetConfig();
    std::cout << "MOTION arms=" << motion.arms.size()
              << " feedback_timeout_s=" << motion.feedback_timeout_s << '\n';
    for (const auto &arm : motion.arms)
      std::cout << "MOTION arm=" << arm.arm_group
                << " namespace=" << arm.namespace_name
                << " gripper_velocity_limit=" << arm.gripper_velocity_limit
                << " gripper_current_limit=" << arm.gripper_current_limit
                << '\n';
    std::cout << "CONFIG_OK; no ROS/CAN opened\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
