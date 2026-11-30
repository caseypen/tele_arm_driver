# 驱动离线检查与标零维护

日常采摘不需要标零；构建和环境见 [README](../README.md)，完整采摘见[真机流程](../../../../ws_tele_arm_mujoco/src/tele_arm_application/README.md)。

## 离线检查

在驱动工作区根目录、加载环境后执行；测试默认构建，曾关闭 BUILD_TESTING 时须重新开启：

```bash
ctest --test-dir build/tele_arm_driver --output-on-failure
ros2 run tele_arm_driver check_driver_config src/tele_arm_driver/config
ros2 run tele_arm_driver zero_calibration_node --check
```

反馈回归注入合成采样。协议与标零检查读配置，成功时分别打印 `CONFIG_OK` 和 `ZERO_CONFIG_OK`。这些检查无需连接硬件。

## 将当前位置写零

主驱动运行且电机已位于确认的物理零点时：

```bash
ros2 run tele_arm_driver test_set_motor_zero.py head_arm_j1
```

脚本等待 SetMotorZero 服务并确认，只处理指定电机，不寻找限位。自定义服务、超时或自动确认选项见 `--help`；GUI 也保留写零入口。

## 碰限位寻零

`zero_calibration_node` 直接独占 CAN，**先停止主驱动及其他 CAN 控制程序**。它会切到速度模式、运动寻限位，结束后停止、恢复初始模式并失能。

先逐台确认 [zero_calibration.yaml](../config/zero_calibration.yaml) 参数。选中步骤的必填值为 `null` 时，校验会拒绝执行。当前配置覆盖双臂 j1～j4，j3 驱动两级伸缩。夹爪寻零须另行确认参数并补充步骤。

| 参数 | 含义 |
|---|---|
| homing_mode | single_side：到一侧限位后移动 offset_rad 再写零；double_side：找两侧限位，在中点写零 |
| direction | 首次寻限位方向，只能 1 或 -1；再乘电机 direction 得物理方向 |
| velocity / center_velocity | 寻限位 / 移向零点速度，输出轴 rad/s |
| torque_threshold | 碰限位阈值，N·m；首次达到即判碰撞 |
| offset_rad | 单侧限位后的有符号位移，输出轴 rad |
| timeout_s / center_timeout_s | 每次寻限位 / 移向零点的最长时间，须按实际行程核对 |

双侧模式在首次触限后反向，确认离开第一侧才检测第二侧。核对单电机方向、阈值和零点后再执行批量步骤。

```bash
ros2 run tele_arm_driver zero_calibration_node
```

程序优先读源码 `config/zero_calibration.yaml`，修改此文件无需重建。独立安装时读取包内 `config/zero_calibration.yaml`。可用 `--steps-file` 指定其他步骤文件。菜单 1 按配置顺序处理全部步骤，菜单 2 指定单电机。程序在检查参数、列出步骤并收到 `yes` 后打开 CAN。

菜单 3 把指定电机当前位置写零：须先放到确认的物理零位；不发送运动、使能或切模式命令。程序读回静止且无故障后，要求再次输入完整电机 ID 才写零并核对新反馈；模式查询无响应时按配置启动模式编码。

## 可选启动寻零

在 [telearm_params.yaml](../config/telearm_params.yaml) 将选中电机设为 auto_zero=true，再启动正常驱动，会按步骤文件顺序寻零，**无交互确认且会运动**。只处理已启用且开关为 true 的电机；每台完成后停止并失能，全部成功才启动正常驱动并使能。缺少有效步骤或寻零失败则不启动驱动。默认全部 false，普通采摘保持该值。
