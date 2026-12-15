# MotorHand → WujiHand2 真机遥操、力反馈与实时接管

本目录提供 MotorHand（12-DOF VE40 / 16-DOF 外骨骼手套）与 WujiHand2（20-DOF 灵巧手）的原生 C++ 控制、位置阻抗力反馈、轨迹录制/回放与实时人手接管引擎。

## 构建与测试

在 `sharpa_teleop/` 目录下通过 Pixi 执行原生 C++ 构建与单测：

```bash
pixi run build
pixi run test
```

若仅做无硬件 SDK 的离线仿真构建：

```bash
pixi run build-sim
```

构建产物位于 `.cache/sharpa-control/`：
- `motorhand_wuji`：WujiHand2 (20-DOF) 真机与 MuJoCo 仿真控制主程序（支持 `discover` / `inspect` / `force-contact` / `force-linear` / `teleop` / `takeover` / `replay` / `record` / `sim-teleop` / `sim`）
- `wuji_retarget_probe`：离线重定向探测工具
- `wuji_16dof_native_test`：16-DOF + WujiHand2 仿真控制与接管原生单测

## 默认控制参数

- 控制频率：`50 Hz`
- 力反馈硬度：`1.0`（位置阻抗反馈 `config/feedback/wuji-driver-impedance-right-16dof.json`）
- WujiHand2 官方 MIT 增益：`kp = 3.0`, `kd = 0.05`
- WebUI 集成入口：在仓库根目录运行 `.venv/bin/python tools/ve33_g4_view.py --local-grasp --port /dev/ttyUSB0 --preview --quest-port 8765`，切换到「真机力反馈」标签即可操作。

## 运动保护与手动回零

Sharpa 的物理范围取 URDF、MJCF 和执行器范围的交集。项目将两只手的拇指腕掌、掌指侧摆命令限制在 ±15° 以内，其他关节默认在非零端留出 0.035 rad（约 2°），保留零位。配置中的 `joint_bound_margins` 从物理端点计算，同一侧取更严格的限位。这些是软件命令余量，不能替代设备的限位保护。

重定向、接管、仿真和真机共用上述范围。回放时先拒绝非有限值和物理越界目标，再将旧轨迹中落在余量内的目标收进命令范围。录制保留实测角度和实际提交目标。若拇指侧摆实测已超出物理范围或设备仍报告 `0x0501`，先检查是否受外力、卡阻或零位异常。软件不会通过强行回零清除此报警。

在「真机力反馈」页，连接检查通过后，点击「双端伺服回零」并核对真机、手侧和手套型号。手套与灵巧手并行回零，灵巧手确认到位后失能，手套到位后卸力，控制会话结束。未连接灵巧手时可单独回零手套。纯仿真不会启动真机。

遥操故障、控制超时或按下「急停」/ Esc 时，控制器直接请求失能，跳过回零。若已开始发送的真机遥测中断超过 500 ms，Web 服务也会请求停机。若 SDK 调用阻塞或通信中断，软件可能无法确认失能。此时应立即使用现场硬件急停并检查设备，不能以页面停止刷新或进程退出判断电机已失能。
