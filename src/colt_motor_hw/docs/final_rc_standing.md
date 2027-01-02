# final_rc 真机站立准备

与最新仿真站姿对齐的真机配置尚未经实机验证。使用 `final_rc_mpc.launch`、final_rc 模型及独立的真机任务与参考姿态文件。启动时电机进入 BRAKE 反馈待机；启动控制器会发送 FOC 指令。BRAKE 和软件看门狗不能替代独立断电急停；断电后机器人可能失去支撑。

四个 KFE 外置减速比为 2，方向与电机输出轴相反。`final_rc_reference.preview.yaml` 中的方向沿用操作者确认的旧方向并对 KFE 反转；参考趴姿角来自操作者确认与真机相同的 Gazebo 姿态，未经过独立实测。每次上电按项目既有流程重新采集转子参考并配对相同实体姿态。转换是否准确取决于这组角度、方向和实际结构。

`final_rc_sim_aligned_reference.info` 将仿真站姿（HAA 0°、HFE 45°、KFE −90°，基座参考高度约 0.24334 m）作为 URDF 坐标目标，而非电机转子角。起立从当下关节反馈开始插值，驱动用本次转子参考、方向和总减速比转换命令。`final_rc_sim_aligned_task.info` 的起立 Kp 600、Kd 6、时长 5 秒；已加载的控制器不会自动读取文件更改。对应姿态必须能由实机安全到达，实际姿态取决于标定和机械结构。

硬件驱动目前对所有关节请求限制为不超过 20 N·m；final_rc 的仿真 URDF 和 WBC 对 KFE 使用 40 N·m。此差异意味着 MPC/WBC 的期望力矩可能被硬件限幅，仿真结果不能证明真机可以站稳。电机侧的总线检查仍以电机输出侧 20 N·m 为上限。软件计算限幅不保证电机内部 PD 两次反馈间的瞬时力矩。

MPC/WBC 接管后，站立关节侧 Kp 为 200、Kd 为 9；trot 的 Kp 为 200、Kd 为 6。计划步态处于对角支撑模式 6 或 9 时使用 trot 增益，其他模式使用站立增益；计划模式不代表实际足端接触。增益随计划模式立即切换。两种情况均叠加 WBC 前馈力矩；WBC 的力矩预算仍只包含速度反馈，位置反馈会另外叠加，最终由驱动的软件请求限幅处理。起立及首份策略等待阶段使用 Kp 600、Kd 6。此配置修改尚未进行实机验证，重新加载控制器后才会生效。

完成标定及方向验证、可靠承托、独立急停和时序检查之前不要启动控制器。先逐关节验证位置、速度及方向，检查 IMU 安装方向、限位、关节行程和实际负载；在 BRAKE 待机中检查反馈及频率，然后才可考虑受控起立。接触状态来自计划步态，并不表示足端实际接触地面。模型文件变化后须重新生成 CppAD 模型，不能复用旧 Colt 模型。

## 预先生成模型

以下步骤不打开电机和 IMU 串口，使用 `final_rc` 的 URDF 和与仿真站姿对齐的真机任务与参考文件。先准备好工作空间依赖并加载环境：

```bash
cd ~/Desktop/try_legged_control
source /opt/ros/noetic/setup.bash
source devel/setup.bash
python3 -B src/motor_control/prepare_final_rc_models.py --hardware | tee /tmp/final_rc_hardware_preparation.log
```

等待 `Model preparation complete` 及 `Prepared task file: ...`。下次开机或模型与配置发生变化时重新生成；文件位于 `/tmp`，不会跨重启保证存在。预先生成完成不代表真机站立已经验证。

退出电机反馈预览并核对串口顺序后，在具有相应串口和 FTDI 权限的终端启动真机待机：

```bash
TASK_FILE=$(sed -n 's/^Prepared task file: //p' /tmp/final_rc_hardware_preparation.log | tail -n 1)
test -f "$TASK_FILE" && sudo bash -c 'source /opt/ros/noetic/setup.bash && source devel/setup.bash && exec roslaunch colt_motor_hw final_rc_mpc.launch task_file:="$1"' _ "$TASK_FILE"
```

等待启动终端输出 `GM8010 standby ready: legged controller loaded, awaiting manual start.`，并检查电机反馈、IMU 和控制器状态；没有就绪日志时不要调用启动服务。控制器启动会发送 FOC 命令。服务一直等待时不要重复发送，保留启动日志排查原因。

## 零速度 trot（原地踏步）

此功能尚未在 final_rc 真机动态验证。只有机器人稳定站立且 `/legged_robot_mpc_ready` 为 true，承托、独立急停和活动空间均已就绪时才可尝试。停止其他 `/cmd_vel` 和步态发布程序，保持真机控制 launch 运行，在另一个终端执行：

```bash
source /opt/ros/noetic/setup.bash
source ~/Desktop/try_legged_control/devel/setup.bash
rosrun colt trot_forward.py --speed 0 --duration 3 \
  --min-stand-height 0.22 --max-stand-height 0.27
```

脚本等待两秒稳定站立，请求 trot，确认计划模式 9 与 6，然后以零速度运行指定时间并请求返回 stance。持续时间不包括切换和停止阶段。模式只表示计划接触，不能证明足端已经着地；`Ctrl+C` 会请求返回站立，但故障或断连时不能保证完成。当前 final_rc gait 配置周期为 0.6 秒，两个对角相位各 0.3 秒；在控制周期、足端支撑和实际运动尚未经真机验证的情况下不得把计划状态当成实际接触。
