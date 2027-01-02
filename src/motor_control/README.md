# Colt 电机通信诊断（待实机验证）

本工具按官方 SDK 的 GO-M8010-6 协议编译；使用前必须确认铭牌型号。它不是 ROS 控制器，不会自动扫描或启动电机。`--send-brake` 会向指定电机发送一次 SDK 的 BRAKE 模式命令，不是被动读取；其实际机械行为需按电机手册及现场状态确认，先固定机器人、卸载并确保急停可用。不要在机器人依靠电机支撑时执行。

SDK 来源：https://github.com/unitreerobotics/unitree_actuator_sdk ，检查过的版本 `5b79a42d81cd69adac1367db79efdb972a898fd1`。默认使用项目内保存的 SDK；如需使用其他 SDK，可在构建时设置 `UNITREE_SDK_ROOT`：

```bash
cmake -S src/motor_control -B src/motor_control/build
cmake --build src/motor_control/build
```

确认型号、总线、供电、方向和机械安全后，单个电机示例（需要串口权限）：

```bash
src/motor_control/build/colt_motor_probe --send-brake /dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if00-port0 2
```

串口当前按用户提供的连接对应：接口 00 LF（HAA 2，HFE 0，KFE 1）；01 LH（5，3，4）；02 RF（8，6，7）；03 RH（11，9，10）。固定路径对应当前这台转换器的序列号，换设备需重新核对；尚未通过电机反馈验证。SDK 默认 4 Mbps、8N1。输出为 SDK 转子侧值，不是标定后的关节值。不要使用宇树 SDK 的运动示例直接驱动整机。

完整闭环控制还需要逐关节方向、零位、传动关系、接触传感器与 IMU 接入、超时和失联保护，以及实机验证；本工具没有实现这些功能。

## 每次上电后的零点记录

将 12 个关节摆到各自的机械零位，固定并保持静止后执行 `sudo python3 -B src/motor_control/refresh_zero.py --confirm-all-at-zero`。工具四路并行采集，每路串口保持打开，每个电机读取 5 次有效反馈；失败的单次收发最多尝试三次。全部成功且稳定后更新 `calibration/zeros.json`，旧记录另存；已确认的方向按关节名、ID 和通道保留。读取会发送 BRAKE 模式命令。该操作需要机械零位由操作者确认；代码无法从串口可靠获知电机单独断电事件或自动判断当前机械位置。电机上电但未重新记录零点时，不要把旧位置读数视为有效的本次零点。
