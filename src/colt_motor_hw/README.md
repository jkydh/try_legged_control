# Colt 电机与 IMU 反馈准备

本包提供反馈节点和没有电机输出的 ROS-control 影子接口，不能实现真机站立。反馈节点通过四个线程分别管理四路 RS-485，并持续对 12 个电机发送 BRAKE 模式命令；其状态必须由使用者确认能安全进入该模式。每条总线顺序收发电机，任何反馈错误或状态超时会停止节点。节点不输出 FOC 命令；失联时不保证电机停止，需独立断电急停。

启动 `/h30/imu` 与 `/colt/motor_rotor_states`：

```bash
source /opt/ros/noetic/setup.bash
source ~/Desktop/try_legged_control/devel/setup.bash
roslaunch colt_motor_hw feedback_and_imu.launch
```

串口需要用户读写权限。H30 默认使用 `/dev/ttyTHS0`；四个 FTDI 通道使用当前设备序列号对应的 `/dev/serial/by-id` 路径。节点会尝试临时设置 FTDI 零延迟；串口节点权限与 sysfs 配置权限都需要满足，否则启动失败。退出时尝试恢复，进程被强制结束或设备移除时不保证恢复。不要同时运行其他访问相同串口的程序。

`/colt/motor_rotor_states` 是 `sensor_msgs/JointState` 格式，但位置、速度、力矩分别是 SDK 转子侧 rad、rad/s、N·m；它不是 URDF 关节状态，不得直接用于控制器。12 个电机全部有新鲜反馈时才发布，时间戳是聚合发布时刻，不是每个电机的测量时刻。

H30 安装角由 `legged_hw/config/h30_imu.yaml` 设置；当前默认是零旋转，必须与实物安装核对。上电后旋转编码器参考可能变化，按 `motor_control/README.md` 重新记录机械零点。本包使用官方 Unitree SDK 的预编译库和头文件，保存在 `vendor/unitree_actuator_sdk`，版本及许可见该目录。

构建：

```bash
source /opt/ros/noetic/setup.bash
catkin build colt_motor_hw --no-deps -j2 -p1
```

进阶实机控制仍需逐关节校验 URDF 角度零位与轴向、速度和力矩换算、命令限幅及断连处理，以及无足端传感器时的状态估计验证。传感器数据正常并不意味着具备实机站立条件。

## 影子 ROS-control 接口

`/colt/shadow_limited_command` 与 `/colt/shadow_command` 同时发布：前者将后者的完整 PD 加前馈请求逐关节截断到配置的 ±20 N·m。两个话题都只是影子计算，不连接 `FourLegRuntime`、真实电机或方向限位，无法证明物理力矩受限。修改配置或程序后须重启影子节点。

`colt_shadow_runtime` 是单独的模拟集成节点：订阅真实数据换算得到的近似关节预览和影子控制器的总力矩请求，通过四个仅使用内存的模拟总线运行 `FourLegRuntime`，在 `/colt/runtime_shadow_command` 发布限幅与方向保护后的虚拟请求。它不打开串口、不控制电机，使用 URDF 参考限位和仅供模拟的误差容限；不代表真实限位或足端接触已验证。关节或指令超过 100 ms 不更新会退出。已运行过一次静止姿态的影子起立流程并记录限幅输出；这不验证动态运动或真实执行器。

`colt_shadow_hw` 订阅 `/colt/joint_states_preview` 和 `/h30/imu`，注册仿真控制器需要的关节、混合指令、IMU 和足端接口，并运行 controller_manager；它没有串口写入或电机驱动路径。足端状态固定为 false（未知而非真实接触测量），不适合作为实机站立估计；预览角仍是近似值。输入超过 100 ms 未更新时进程退出。默认 `allow_shadow_controllers=false`，禁止启动任何控制器。`/colt/shadow_command` 为 20 Hz 的影子关节指令与 PD 加前馈请求，**不是实机指令或实际力矩**。

仅当已启动 `feedback_and_imu.launch` 的预览并确认现有 ROS 环境没有其他 controller_manager 时，可在另一终端运行 `roslaunch colt_motor_hw shadow_hw.launch`。`allow_shadow_controllers:=true` 只解除影子控制器的启动限制，不提供可信接触估计，也不会使电机运动。当前未提供真实 `RobotHW` 执行器和起立启动流程。

`shadow_mpc.launch` 额外设置与 Gazebo 相同的 URDF、MPC 和控制器参数，默认不加载或启动控制器，也不允许启动影子控制器。它只是连接准备，尚未验证实际 MPC 初始化或起立过程。四个接触标志均为 false，不能据此判断足端是否接触；估计器、近似参考姿态和接近机械限位的动作都需要验证，不能直接用于实机执行。

只有在确认 controller_manager 属于 `colt_shadow_hw` 且不连接真实执行器时，才可通过 `allow_shadow_controllers:=true` 允许手动启动影子控制器。由于真实关节不会跟随影子输出，起立目标通常不会收敛，超时或安全检查可能使控制器停止；影子力矩仅为数学请求，不能用作真实安全力矩。请勿将这些命令连接到电机。`task.info` 默认每次重新编译 CppAD 模型，且使用 `/tmp` 保存模型库。

`ActuationGate.h` 是独立的故障闭锁逻辑测试模型，并未连接电机、急停硬件或估计器，不能作为真实安全保护。故障时是否停止取决于未来执行器及独立断电电路的实现。

`FourLegRuntime.h` 是可注入模拟总线的四线程运行原型：在模拟中验证了默认 BRAKE、每关节命令合成和限幅、命令超时闭锁、单总线故障后四腿尽力发送 BRAKE。它不注册 ROS 控制器，也不包含实际电机 FOC 发送路径。`colt_brake_runtime` 是使用 `BrakeOnlyRuntimeBus.h` 的实体总线诊断节点，会拒绝任何非 BRAKE 命令，每五秒报告每个电机的累计有效反馈频率，发布 `/colt/brake_runtime_rotor_states`；它尚未经真实电机运行验证。四路线程出现故障时，其他线程可能已在一次收发中；失联电机是否停止无法由软件保证。不要同时用现有反馈节点和任何其他程序访问同一个串口。

趴姿至站姿的 URDF 几何可通过 `python3 -B motor_control/analyze_standup_geometry.py` 离线检查。该脚本不连接 ROS 或硬件，使用目测候选角、水平机身与 URDF 碰撞几何；它只在五个轨迹点计算最低点，不能判断接触力、打滑、碰撞过程或真实机身高度。当前实机机身、小腿和足端接触地面，足端是否承重未知，不能把几何接触当成可靠支撑。

`HybridCommand.h` 独立验证了 PD 与前馈合成、按配置限制输出侧请求、方向性阻止关节压向机械限位，以及转子侧前馈转换。它尚未接入电机；即使将来接入，也只是依赖反馈的主机软件命令限制，不是电机硬件瞬时力矩限制。

记录机械零点时的姿态并非 URDF 全零姿态，也不能直接假定为 Gazebo 生成模型时的初始角度。`config/urdf_joint_calibration.template.yaml` 列出 12 个待测 URDF 角和转子到 URDF 方向；模板中所有值都故意留空，当前不被反馈节点或控制器读取。测量值必须与转子零点在同一实体姿态下采集并逐项核对。

`config/crouch_reference.candidate.yaml` 保存操作者在 Gazebo 中目测匹配的参考关节角，状态是未验证候选，不能作为运动控制的依据。操作者确认四个 KFE 在参考姿态达到机械下限，因此 URDF 下限设为 −2.72 rad；在这项限位附近禁止继续向更负角度驱动。其余关节角仍是近似值。`colt_joint_preview` 仅在操作者明确确认转子采样与该实体姿态对应时，将转子数据转换为 `/colt/joint_states_preview`；该话题仅供人工核对，不是控制器输入。每次重新采集转子零点后，需先确认实体处在此参考姿态，再执行 `python3 -B motor_control/bind_crouch_reference.py --confirm-same-reference-pose`；预览节点会检查捕获时间戳匹配，避免不经确认地将新旧记录配对。这不能检测电机采样后单独断电，必须遵守每次上电重新采集的流程。
