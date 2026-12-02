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
