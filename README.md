# tele_arm_driver

达妙电机 ROS 2 驱动。当前 `enabled_buses` 两臂均启用：`head_arm` 五电机接 `can0`，`tail_arm` 五电机接 `can1`。完整采摘见[真机流程](../tele_arm_application/docs/real_robot_bringup.md)。

## 构建与检查

依赖 ROS 2 Humble、`yaml-cpp`、`fmt` 和 `$HOME/library/damiao_canbus`；GUI 另需 `rclpy`、`PyYAML`、`PyQt5`。CAN 库位置不同可在构建时加 `--cmake-args -DDAMIAO_CANBUS_DIR=/绝对路径/damiao_canbus`。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select tele_arm_driver
source install/setup.bash
ros2 run tele_arm_driver check_driver_config src/tele_arm_driver/config
```

`check_driver_config` 只读配置，成功打印 `CONFIG_OK`。离线回归见[维护说明](docs/maintenance.md#离线检查)。

## 启动与 GUI

### 1. 配置 CAN 总线

主机重启或 CAN 接口未拉起时，先按 [telearm_params.yaml](config/telearm_params.yaml) 自动配置 `can0` / `can1`（CAN FD 1/5 Mbps）：

```bash
cd src/tele_arm_driver/scripts
sudo ./setup_can_auto.sh
```

接口已 `UP` 且速率参数一致时脚本会自动跳过 `down/up`，避免上电状态下触发电机 bus-off；如需强制重配可加 `--force`（建议先断电）。

### 2. 启动驱动

启动驱动（默认按配置自动寻零双臂 `j2～j4`，底座旋转 `j1` 与夹爪不归零）：

```bash
ros2 launch tele_arm_driver start_driver.launch.py
```

如需单次跳过启动自动寻零（例如现场临时重启驱动）：

```bash
ros2 launch tele_arm_driver start_driver.launch.py auto_zero:=false
```

**启动会先对配置 `auto_zero: true` 的电机（默认双臂 `j2`、`j3`、`j4`）按顺序无交互执行碰限位寻零，再设置初始模式并尝试使能已启用总线上的电机。** 默认 `setup_can=false`，使用已配置总线；`setup_can:=true` 需主机已有 `/usr/local/sbin/setup_can_auto.sh` 及对应 sudo 授权。自定义配置加 `config_dir:=/绝对路径/config`。

在 ARM64 异构大小核板卡（RK3588）上，`start_driver.launch.py` 默认通过 `cpu_affinity:=auto`（独占大核 `cpu4`）与 `rt_priority:=auto`（有权限时自动 `chrt -r 50`）保障 500 Hz 实时节拍（x86 PC 自动跳过），状态发布采用按臂 4 关节事件驱动以消除 4 ms 拍频丢帧。完整的 RK3588 系统级配置（`sysctl`、`limits.d` 实时权限、`cyclonedds.xml` 及一键安装脚本）见[RK3588 系统部署说明](docs/rk3588_system_setup.md)。

### 3. 开机自启（Supervisor，可选）

需要驱动随系统启动时，用 Supervisor 托管。安装脚本按当前用户与实际工作区路径自动生成配置：

```bash
# 部署 CAN 配置脚本，允许用户免密执行
sudo ./install_can_sudoers.sh 
# 安装 Supervisor 并开机自启驱动
sudo ./scripts/install_supervisor.sh --autostart
```

不加 `--autostart` 时仅部署托管、不自动拉起。

Supervisor 常用命令：

```bash
# 查看状态
sudo supervisorctl status tele_arm_driver
# 开启进程
sudo supervisorctl start tele_arm_driver
# 关闭进程
sudo supervisorctl stop tele_arm_driver
```

日志位于 `/var/log/tele_arm_driver.log`。Supervisor 只负责拉起进程，仍须先配置 CAN且硬件在位，否则会因打不开 `can0/can1` 反复退出进入 `BACKOFF`。

### 4. 手动启动标零

独立标零工具会独占 CAN 总线，运行前须**先停止 `tele_arm_driver` 及其他 CAN 控制程序**：

```bash
# 仅校验标零配置，不打开 CAN
ros2 run tele_arm_driver zero_calibration_node --check

# 交互式标零（菜单：1 全部依次归零 / 2 指定单电机碰限位归零 / 3 单电机当前位置手动写零）
ros2 run tele_arm_driver zero_calibration_node

# 直接指定单台电机执行碰限位归零（如底座旋转 j1，仍需输入 yes 确认）
ros2 run tele_arm_driver zero_calibration_node --motor-id head_arm_j1
```

菜单 3 为静止手动写零，不会发送运动命令，核对静止无故障并输入完整电机 ID 后写零并回读确认。自定义配置目录或步骤文件可附加 `--config-dir DIR` / `--steps-file YAML`，详细参数见[维护说明](docs/maintenance.md)。

### 5. 调试上位机 GUI

另一个已加载环境的终端可打开调试上位机：

```bash
ros2 run tele_arm_driver tele_arm_control_gui.py
```

GUI 启动仅监视，直接继承当前终端的 ROS 域与 RMW 环境。每张电机卡片的滑条左右两端常驻显示配置的电机输出轴下限与上限（`min_pos` / `max_pos`，单位 rad），触达限位时目标值高亮提醒。选择电机、确认反馈模式，按需切模式/使能，再点“开始 / 更新持续发送”，以 50 Hz 发送已提交命令。滑块和输入只编辑目标；修改后需再次提交，不自动使能或切模式，一次只控制一个电机。运控运行期间 GUI 仅监视。

切换电机/命令模式、执行服务或正常关闭窗口时，会停止持续发送并发送 IDLE/失能；反馈超过 1000 ms 也停止并请求失能，可用 `feedback_timeout_ms` 参数调整。驱动用自定义配置时，GUI 加 `--ros-args -p config_dir:=/绝对路径/config`。

## 配置与单位

[telearm_params.yaml](config/telearm_params.yaml) 保存总线、电机、安全超时与 ROS 接口配置。CAN FD 仲裁/数据速率为 1/5 Mbps，总线发送与无命令轮询目标频率 500 Hz，CAN 断联超时 2000 ms，命令有效期 100 ms，静止保持真实反馈有效期 `hold_feedback_timeout_s = 0.05` s。

| 电机 | 物理轴 | CAN / master ID | 型号 | direction | 默认模式 | 启动自动归零 (`auto_zero`) |
|---|---|---|---|---:|---|---|
| head_arm_j1 | 关节1（底座回转） | 1 / 17 | DM4340 | +1 | MIT | `false` |
| head_arm_j2 | 关节2（升降） | 2 / 18 | DM4310 | +1 | MIT | `true` |
| head_arm_j3 | 关节3/4联动（伸缩） | 3 / 19 | DM3507 | +1 | MIT | `true` |
| head_arm_j4 | 关节4（腕部，URDF joint5） | 4 / 20 | DM3507 | -1 | MIT | `true` |
| head_arm_gripper | 夹爪 | 5 / 21 | DM3507 | +1 | torque_position | `false` |

`tail_arm` 使用与 `head_arm` 相同的电机拓扑、CAN/master ID、方向系数、默认模式与 `auto_zero` 策略，位于另一条总线 `can1`。

位置、速度、力矩为电机输出轴逻辑坐标（已应用 `direction`），单位为 rad、rad/s、N·m。URDF 传动和零位换算由运控负责。力位模式的 `torque_limit` 是 `(0, 1]` 归一化电流上限，0.1 表示 10%，不是 N·m。

MIT 编码 `protocol_limits`（PMAX/VMAX/TMAX）：J1 为 12.5/10/28，J2 为 12.5/30/10，伸缩/腕部/夹爪为 12.565999984741211/50/5；Kp/Kd 编码上限为 500/5。`protocol_limits` 仅管编解码，实际 V/A/J、PD 和前馈由运控配置决定。

默认双臂 `j2`、`j3`、`j4` 启用 `auto_zero: true`，底座旋转 `j1` 与夹爪保持 `false`。启用 `auto_zero` 的电机会在启动时无交互执行碰限位寻零，单次跳过可传 `auto_zero:=false`，完整条件及人工标零见[维护说明](docs/maintenance.md)。

## 控制接口

类型来自 `tele_arm_msgs`，名称由 YAML 的 `ros` 段配置；驱动与 GUI 须一致。驱动支持 MIT、位置、速度和力位模式，当前双臂采摘默认原生 MIT。

| 用途 | 默认名称 | 类型 |
|---|---|---|
| 前/后臂命令 | `/telearm/{head,tail}_arm/motor_cmd` | MotorControlArray |
| 前/后夹爪命令 | `/{head,tail}_gripper/motor_cmd` | MotorCommand |
| 前/后臂状态 | `/telearm/{head,tail}_arm/motor_state` | ArmMotorsState |
| 前/后夹爪状态 | `/{head,tail}_gripper/motor_state` | ActuatorState |
| 静止 MIT 交接 | `/telearm/{head,tail}_arm/hold` | std_srvs/srv/Trigger |
| 使能 / 模式 / 写零 | `/telearm/enable_motor` / `set_motor_mode` / `set_motor_zero` | EnableMotor / SetMotorMode / SetMotorZero |

臂分组仅接收 j1～j4，入队时检查 `torque_threshold`；夹爪入口不经过该检查。当前 `auto_disable_on_timeout=false`；速度命令过期后持续发零速度并保持使能；普通位置模式命令过期后，若真实 CAN 反馈仍新鲜（`< hold_feedback_timeout_s`）且正常，驱动持续发送最后目标位置、速度 0 并保持使能，否则失能；未交接的 MIT 命令过期后失能。夹爪位置/力位命令可单次下发并保持。IDLE、失能、切模式和写零清除旧命令缓存。

MIT 臂分组命令的 `header.stamp` 表示参考对应的反馈时刻；零时间戳按接收时刻处理。驱动按最后一包速度以 2 ms 步长续接位置，最多 20 ms，最终发送仍受位置限位约束。迟到命令沿用原参考时刻计算有效期；显式静止 HOLD 保持原目标，其他模式不续接。

正常关闭双臂运控时，运控先停止运动、发送静止 MIT 参考，再自动调用各已接入臂的 `/telearm/{head,tail}_arm/hold`；驱动确认四路反馈已使能、模式正确、无故障且新鲜后接管保持。保持期间任一路反馈异常会使该电机失能。

分组状态只填 j1～j4；外层 Header 是 ROS 发布时间，各电机和夹爪的 Header 是真实 CAN 状态回调的接收时间，重发缓存不更新时间戳。无命令时总线线程以 500 Hz 主动查询各已启用电机状态，确保上层启动与空闲期持续收到 500 Hz 反馈。
