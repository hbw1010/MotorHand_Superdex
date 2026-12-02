# 右手电机外骨骼 · 16 自由度 · 含外壳

导出日期：2026-12-02。源文件：`Desktop/新建文件夹 (4)/手部电机外骨骼.SLDASM`，配置 **16自由度**。
零位采用本次文件中保存的装配姿态，总装保存时间：2026-12-02T12:53:43.336237+08:00。零位时 16 个主动输入均为 0；这不是硬件编码器标定值。

## 本版变化

- 新增可见外壳 `手背顶板-1`，根据其与手背底板的两处同心配合及重合配合，合并到 `base_link`，不增加自由度。
- 使用最新手背底板及拇指 CMC 零件网格。此次文件保存的拇指姿态与上次包略有差别，按本次总装导出。
- 本次装配已不含上版食指的 `测试-F68811-1` 和 `轴承盖-1` 两个附属实例，未补回旧零件。
- 主动输入顺序、命名、物理正向和连杆归属沿用上一版。详细 CAD 差异见 `verification/baseline_comparison.json`。

## 打开方式

- **无需安装的可视化：直接双击 `离线预览.html`。** 已内嵌模型、网格和闭链求解器，支持 16 路主动输入、转轴正向显示、半透明和归零，无需本地服务或网络。命名保存在浏览器本地，可另行导出命名表。
- **URDF Studio：导入 `Studio导入包.zip`，选择 `hand_studio_preview.xml`。**
- 标准 URDF：`hand_tree_only.urdf`，需配合 `config/loop_closures.yaml` 和 `scripts/solve_closed_chain.py` 计算被动关节。
- MuJoCo：`hand_closed_chain.xml`，含 64 条 connect 闭链约束。
- 本机预览：运行 `启动预览.ps1`，然后打开 <http://localhost:8099/viewer/index.html?v=shell-20261202>。

普通 URDF 只能表达关节树，单独导入 `.urdf` 不会自动求解这些非线性四连杆。被动关节仍保留在模型内部，控制接口只接收 16 个主动输入。`hand.srdf` 是关节角色标记，不能代替闭链求解器。

## 16 个主动输入

顺序与上一版一致：1–4 拇指，5–6 食指，7–8 中指，9–10 无名指，11–12 小指；13–16 依次为食指、中指、无名指、小指侧摆。

| 序号 | 名称 | 关节 ID |
| --- | --- | --- |
| 1 | 拇指 CMC 屈伸电机 | `thumb_cmc_flex_motor_joint` |
| 2 | 拇指 CMC 侧摆电机 | `thumb_cmc_abd_motor_joint` |
| 3 | 拇指 MCP 屈伸电机 | `thumb_mcp_motor_joint` |
| 4 | 拇指 IP 屈伸电机 | `thumb_ip_motor_joint` |
| 5 | 食指 MCP 屈伸电机 | `index_mcp_motor_joint` |
| 6 | 食指 PIP/DIP 联动电机 | `index_pip_dip_motor_joint` |
| 7 | 中指 MCP 屈伸电机 | `middle_mcp_motor_joint` |
| 8 | 中指 PIP/DIP 联动电机 | `middle_pip_dip_motor_joint` |
| 9 | 无名指 MCP 屈伸电机 | `ring_mcp_motor_joint` |
| 10 | 无名指 PIP/DIP 联动电机 | `ring_pip_dip_motor_joint` |
| 11 | 小指 MCP 屈伸电机 | `pinky_mcp_motor_joint` |
| 12 | 小指 PIP/DIP 联动电机 | `pinky_pip_dip_motor_joint` |
| 13 | 食指 侧摆电机 | `index_mcp_abd_motor_joint` |
| 14 | 中指 侧摆电机 | `middle_mcp_abd_motor_joint` |
| 15 | 无名指 侧摆电机 | `ring_mcp_abd_motor_joint` |
| 16 | 小指 侧摆电机 | `pinky_mcp_abd_motor_joint` |

全部输入为电机轴角度，不等于指节输出角度。长度单位 m，角度单位 rad；局部转轴均为 `+Z`，正转按右手定则。坐标定义及正向对应上一版 V1.4 解剖动作约定，旧 J 编号对应见 `与上一版关节对应.csv`。小指 CMC 保持总装位置。

## 文件结构

```text
hand_motor_16dof_shell_R/
  离线预览.html               双击打开的独立 3D 可视化
  hand_tree_only.urdf          标准 URDF 关节树
  hand.srdf                   16 主动 / 64 被动角色
  hand_closed_chain.xml       完整 MJCF 闭链
  hand_studio_preview.xml     Studio 预览范围保护版
  Studio导入包.zip            Studio 入口与全部网格
  meshes/                     114 个 STL 实例，单位 m
  config/                     闭链、分支、坐标、输入顺序及 CAD 对照
  scripts/                    求解器与本地预览服务
  viewer/                     网页及离线依赖
  examples/control_active.py  主动输入控制示例
  verification/               本次验证记录及来源审计
  16电机定义.csv              顺序、轴心和正轴
  CAD零件对照.csv
  关节分类.csv
  与上一版关节对应.csv
  启动预览.ps1
  requirements.txt
  README.md
```

本模型共 114 个可见 CAD 零件实例、40 种零件/配置网格，81 个刚体、80 个转轴，其中 16 主动、64 被动；32 处闭合转轴各用两点连接表示。连杆命名含 `connecting_rod`，主动输入以 `motor_joint` 结尾。

## 控制示例

```python
from scripts.solve_closed_chain import ClosureSolver
hand = ClosureSolver('hand_tree_only.urdf', 'config/loop_closures.yaml')
q = hand.solve({'index_mcp_motor_joint': 0.15,
                'index_mcp_abd_motor_joint': 0.2})
# q 包含全部 80 个关节的位置，连杆自动随动。
# 主动输入列表：hand.independent，索引 12 对应第 13 路食指侧摆。
```

未指定的主动输入保持原值；被动或未知关节命令会被拒绝；不可达目标保留上一有效姿态。换电脑后安装 Python 和 `requirements.txt` 内依赖，再运行 `python scripts/viewer_server.py --port 8099`。网页需通过本地服务打开。

## 来源与验证

52 个提供的 CAD 文件复制到独立工作副本，在副本中解析 114 条引用；原始文件哈希保持不变。通过真实配合实体核对外壳固定关系，以及无名指、小指侧摆连杆的连接对象。36 种网格仅在原始零件字节和配置均一致时复用，4 种变更网格重新导出。

- 114 个 URDF 零件的实际显示变换逐一与 SolidWorks 组件姿态核对，最大矩阵误差 6.84e-15。
- 闭链雅可比秩为 64，80 个转轴减去 64 个独立约束，得到 16 个独立自由度。
- 16 路输入的顺序及物理正轴与旧包一致；128 组坐标转换运动检查通过。
- 1,964 步运动检查及 161 步屈伸/侧摆组合运动通过，无分支翻面；组合运动最大闭合误差 4.61e-11 m。
- MuJoCo 编译通过：114 网格、80 转轴、64 connect；与 URDF 正运动学一致。
- 固定版本 Studio 开源求解器（提交 `23b96e2f3d5b1b68ad9629925d4479e9847d35a5`）通过 832 步检查，无不收敛、无翻面、无输入修正。这不是对当前线上网站版本的完整验收。
- 离线可视化采用同一求解引擎，按手指分组并锁定未操作的主动输入；另通过 665 步单路及组合检查，未操作的主动输入无漂移。离线显示闭合误差不超过 0.01 mm；使用 Studio 预览范围。浏览器实际界面尚未由工具验收，因为工具禁止打开本地 file:// 页面。

Studio 保护范围沿用小指 MCP −0.45～+0.6 rad、小指 PIP/DIP −0.15～+0.6 rad；其余单路检查范围为 ±0.6 rad。组合运动检查侧摆 ±0.3 rad、屈伸 ±0.25 rad、PIP/DIP 0～0.3 rad。这些是运动学检查范围，实际机械限位和外壳碰撞尚未验证。

本包用于几何和运动学核对。MJCF 使用预览惯量、关闭接触和重力，未完成动力学验收；实测惯量、碰撞和硬件控制参数需后续配置。
第三方许可见 `THIRD_PARTY_LICENSE` 与 `viewer/vendor/`。
