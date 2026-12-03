# 驱动离线检查与标零维护

默认启动驱动时仅自动寻零双臂 `j2～j4`（底座旋转 `j1` 与夹爪保持 `auto_zero: false`）；构建和环境见 [README](../README.md)。

## 离线检查

在工作区根目录、加载环境后执行；测试默认构建，曾关闭 `BUILD_TESTING` 时须重新开启：

```bash
ctest --test-dir build/tele_arm_driver --output-on-failure
ros2 run tele_arm_driver check_driver_config src/tele_arm_driver/config
ros2 run tele_arm_driver zero_calibration_node --check
```

`test_motor_command_cache` 验证命令缓存、静止 MIT 交接保持、20 ms 断帧外推与延迟包截止期；`protocol_config` 校验 `check_driver_config`、`zero_calibration_node --check` 与调试 GUI 配置加载。上述检查均无需连接硬件。

## 在线将当前位置写零

主驱动运行且电机已停在确认的物理零点时，可在调试上位机底部菜单 **零点校准 → 设置当前电机零点** 执行，或直接调用服务：

```bash
ros2 service call /telearm/set_motor_zero tele_arm_msgs/srv/SetMotorZero "{motor_id: 'head_arm_j1'}"
```

## 碰限位寻零

`zero_calibration_node` 直接独占 CAN，**先停止主驱动及其他 CAN 控制程序**。它会按配置同步 `protocol_limits`、切到速度模式运动寻限位，结束后恢复初始模式并重复发送失能帧。

先逐台确认 [zero_calibration.yaml](../config/zero_calibration.yaml) 参数。选中步骤的必填值为 `null` 时，校验会拒绝执行。当前配置覆盖双臂 j1～j4，j3 驱动两级伸缩；夹爪寻零须另行确认参数并补充步骤。

| 参数 | 含义 |
|---|---|
| `homing_mode` | `single_side`：到一侧限位后移动 `offset_rad` 再写零；`double_side`：找两侧限位，在中点写零 |
| `direction` | 首次寻限位逻辑方向，只能 `1` 或 `-1`；再乘电机 `direction` 得物理方向 |
| `velocity` / `center_velocity` | 寻限位 / 移向零点速度，输出轴 rad/s |
| `torque_threshold` | 碰限位力矩阈值，N·m；须连续 3 帧新鲜 CAN 反馈达到阈值才判碰撞（抗启动冲击） |
| `offset_rad` | 单侧限位后的有符号位移，输出轴 rad |
| `timeout_s` / `center_timeout_s` | 每次寻限位 / 移向零点的最长时间，须按实际行程核对 |

到达零点目标后须连续 3 帧新鲜反馈满足位置容差且速度 `<= 0.05 rad/s` 才写零；写零后延时 50 ms 发送保存，并在 2 s 内回读新鲜反馈确认位置归零（`|pos| <= 0.05 rad`）。

```bash
ros2 run tele_arm_driver zero_calibration_node
```

步骤文件查找顺序：若显式传入 `--steps-file` 则直接使用；否则优先查找 `--config-dir` 下的 `zero_calibration.yaml`，再回退源码目录 `config/zero_calibration.yaml` 与安装目录 `share/tele_arm_driver/config/zero_calibration.yaml`。菜单 1 按配置顺序处理全部步骤，菜单 2 指定单电机，菜单 3 为静止手动写零（不发运动/使能/切模式命令，核对静止无故障并二次输入完整电机 ID 后写零并回读确认）。

## 启动自动寻零

在 [telearm_params.yaml](../config/telearm_params.yaml) 中，默认将双臂 `j2`、`j3`、`j4` 设为 `auto_zero: true`，底座旋转 `j1` 与夹爪保持 `auto_zero: false`。启动驱动时，主驱动会在打开 CAN 前优先使用同 `config_dir` 下的 `zero_calibration.yaml` 校验并按顺序（先 `head_arm` 后 `tail_arm`，逐臂 `j2 → j3 → j4`）执行碰限位寻零（**无交互确认且会运动**）。每台完成后恢复模式并失能，全部成功才启动正常驱动；缺少有效步骤或寻零失败则中止启动。

如需单次跳过启动自动寻零（例如现场临时重启驱动），启动时传入 `auto_zero:=false`：

```bash
ros2 launch tele_arm_driver start_driver.launch.py auto_zero:=false
```
