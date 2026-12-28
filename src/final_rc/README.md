# final_rc ROS / Gazebo

完整编译、自然趴下、手动起立、20 秒站立验收、trot 前进及异常停止流程见工作空间根目录的 [README.md](../../README.md)。

```bash
cd /home/ydh/Desktop/try_legged_control
source /opt/ros/noetic/setup.bash
source devel/setup.bash
catkin build legged_interface legged_gazebo legged_estimation legged_wbc legged_controllers final_rc --no-deps -j2 -p1
source devel/setup.bash
roslaunch final_rc mpc.launch cheater:=true
```

默认无动力趴下，等待根 README 中的 `/controller_manager/switch_controller` 命令。
模型生成时基座 z=0.28 m（比原先提高 0.20 m），解除暂停后自然下落；站立参考高度仍为 0.247 m。
`cheater:=false` 使用仿真 IMU、关节与接触的 Kalman 估计；`gui:=false` 无界面；`start_control:=true` 自动触发同一段起立流程。

站稳后在另一终端运行：

```bash
rosrun final_rc trot_forward.py --speed 0.08 --duration 10
```

本包使用 `urdf/final_rc.urdf` 和独立的 `config/task.info`、`reference.info`、`gait.info`。
基座/IMU/足端名称已适配为 `base`、`base_imu`、`*_FOOT`，原始网格文件名保持不变。
名义站立高度 0.247 m，HAA/HFE 最终指令上限 ±20 N·m、KFE ±40 N·m；四个 KFE 的外置传动比为 −2。

单独查看模型可运行 `roslaunch final_rc display.launch`；单独 Gazebo 可运行 `roslaunch final_rc gazebo.launch`，默认暂停且不加载控制器。
这些命令与 `mpc.launch` 分别启动，不同时运行。
