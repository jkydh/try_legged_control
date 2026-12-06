# Colt IMU 与电机输入对齐检查

本记录基于仓库源码、临时程序对当前 OCS2/Pinocchio 模型的实际构建、已有静态/单电机数据，以及单元测试。它不是对真实机构、动态时序或真实接触的完整标定，也不证明实机 MPC 可以使能。

## 数据流

- H30 串口 → `/h30/imu` → 影子硬件 IMU 接口 → `LeggedController::updateStateEstimation()`。
- 四路电机 BRAKE 反馈 → `/colt/motor_rotor_states` → 每关节零点、方向和 6.33 减速比换算 → `/colt/joint_states_preview` → 影子硬件命名关节句柄 → 控制器的模型坐标顺序。
- `use_velocity_observer:=true` 时，影子硬件从观测器同一消息获取 q 和候选 dq。该速度只验证过静态和单次低速条件，不能当作已验证的实机动态速度。
- 现有影子硬件没有真实电机命令传输。独立单电机测试程序存在，但不代表 12 电机实机 MPC 的 ROS 硬件链路已经完成。

## 顺序和方向

按照项目 `centroidal_model::createPinocchioInterface()` 实际加载当前 Colt URDF 得到关节顺序：LF_HAA、LF_HFE、LF_KFE、LH_HAA、LH_HFE、LH_KFE、RF_HAA、RF_HFE、RF_KFE、RH_HAA、RH_HFE、RH_KFE；和话题、候选参考及 reference.info 的标注顺序一致。控制器还按模型关节名称查找句柄，而不是盲用话题数组位置。`ModelSettings.h` 默认 jointNames 列表 LF、RF、LH、RH 用来过滤模型关节，并不决定当前构建的模型顺序。足端接触顺序则是 LF、RF、LH、RH，和关节顺序不同。

关节转换：`q_joint = q_reference + sign * (q_rotor - rotor_zero) / 6.33`，`dq_joint = sign * dq_rotor / 6.33`；当前 SDK 实测 `queryGearRatio(GO_M8010_6)` 为 6.33。候选 sign：LF `+++`、LH `-++`、RF `+--`、RH `---`。这些是基于用户提供的机械方向关系，除已记录单关节测试外，尚非对 12 个实际关节各自的独立验证。趴姿参考角来自 Gazebo 目测匹配，绝对误差未知；每次断电后仍需在相同实体姿态重新采集并配对。代码未处理所有可能的转子位置复位/跨圈场景，应在完整关节活动范围内验证位置连续性。

## IMU

H30 解析器将设备四元数 wxyz 变换为 ROS/Eigen xyzw；陀螺仪由 deg/s 转换为 rad/s，加速度为 m/s²。当前安装旋转配置为零，URDF 中 `base_imu` 相对 `base` 的旋转亦为零，平移为 (0,0,0.0115) m。估计器使用 IMU 姿态旋转包含重力的比力并加入重力向量；历史静止数据的重力补偿后残差约 0.01 m/s²。这验证了基本量纲和静止重力方向的合理性，不能证明完整的物理安装、XYZ 正负方向、运动中的姿态/角速度方向或动态精度。

H30 时间戳是主机收到帧时刻；电机 JointState 时间戳是发布时刻，12 个电机在四路总线上异步依次采样，不是共同硬件采样时刻。各自 freshness 检查不能证明传感器硬同步。

## 频率和限制

电机四线程测得每电机约 526 次有效 BRAKE 往返/秒；但 `motor_feedback.cpp` 发布 `JointState` 的主循环设为 100 Hz，候选观测器定时周期为 20 ms（约 50 Hz）。影子硬件控制循环 500 Hz 并不使上游产生 500 Hz 新传感器样本；不能据此宣称 MPC 已获得每电机 500 Hz 状态。H30 过去日志约 200 Hz，实际频率和动态延迟需本次测量。速度反馈静止偏差、估计器测量时序和启动后相位计划接触尚未验证。需先评估高速反馈链路、时间戳、状态估计和真实执行链，再进行实机运动。

新增可选 `motor_publish_rate_hz` 与 `enable_timing_diagnostics`，默认仍为 100 Hz 和关闭。仅 BRAKE 反馈可试用 550 Hz 发布目标，给 500 Hz 新样本留调度余量：这会自然产生重复消息，不能把消息率等同于新样本率。`record_feedback_timing.py` 分别统计每电机有效接收数、发布时新样本、重复、发布之间跳过的已收到数据、主机接收年龄和关节预览订阅频率。`all_12_new_hz` 只表示该次快照每个序列都已更新；所有时间戳仍非电机硬件采样时刻。单次读数、订阅端频率和历史 BRAKE 数据都不能保证实际控制器每周期收到新值。尚需实机 BRAKE 测量；候选速度观测器保持 50 Hz，不代表完整估计器数据通道达到 500 Hz。
