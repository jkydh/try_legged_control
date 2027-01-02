# 实验性 Raibert 摆动足参考

此功能默认关闭，先在独立的 final_rc Gazebo 仿真中验证。它参考 Dog-control 的 [StopLandingReference](https://github.com/Woh43/Dog-control/blob/23cbe980ed36f47fffde2ca908df78888df5b82e/src/custom_dog_control/src/nmpc/StopLandingReference.cpp)，按本项目的 ROS 1、final_rc URDF 和 OCS2 接口重新实现，并非原项目的逐行移植。

在现有对角支撑模式 6、9 中，控制器读取当前 MPC 策略给出的预计落地机身位置、估计机身速度以及目标轨迹速度。名义足位来自站姿关节配置的 URDF 正运动学，水平落点在名义足位上增加半个支撑期的速度前瞻，以及速度误差和偏航速度修正。相对名义位置的横向／纵向偏移分别限制为 0.065／0.10 m，偏航修正限制为 0.30 rad。当前 final_rc 步态每腿名义支撑期 0.30 s；换其他步态须重新匹配 `raibert_stance_duration`。

在摆动相开始时锁存实测起摆点与预计落点，水平运动用五次曲线插值，摆动中段允许一次受限的落点更新。相对 MPC 当前摆足位置的水平修正不超过 0.025 m，水平速度修正不超过 0.8 m/s；落地转换使用 0.08 s 关节参考过渡。逆运动学结果要通过残差、URDF 关节位置和速度限值检查，并且关节速度目标变化率限制为 400 rad/s²。限幅可能限制可实现的步幅；不能据此推断真实最大速度。

修正后的关节位置和速度同时进入 WBC 与关节 PD；WBC 仍使用现有速度反馈力矩预算，位置反馈仍在 QP 之后叠加。NMPC 求解本身没有加入 Raibert 落点代价，因此规划和实际执行参考仍可能不一致。计划相位并非实测足端接触，物理接触偏差及 QP 可行性必须通过仿真与独立测量验证。

启用的仿真入口：

```bash
source /opt/ros/noetic/setup.bash
source ~/Desktop/try_legged_control/devel/setup.bash
roslaunch final_rc mpc.launch gui:=false raibert_enabled:=true
```

按照项目现有仿真流程手动起立，站稳后从零速度 trot 开始，对照未启用时的足端轨迹、机身姿态、关节跟踪、WBC 求解以及控制周期。若参考无效、求解不收敛或超出关节边界，控制器会报 `Raibert` 错误并停止；不应把自动回退到 stance 当成已经完成。此功能和当前 500 Hz 控制周期尚未经完整 Gazebo 或真机运动验收，不应直接在承重实机启用。
