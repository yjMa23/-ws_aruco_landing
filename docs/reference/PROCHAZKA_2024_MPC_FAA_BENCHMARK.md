# Procházka 2024 MPC-FAA 对标论文

## 1. 论文信息

- Ondřej Procházka, Filip Novák, Tomáš Báča, Parakh M. Gupta, Robert Pěnička, Martin Saska.
- **Model predictive control-based trajectory generation for agile landing of unmanned aerial vehicle on a moving boat**.
- *Ocean Engineering*, Vol. 313, Article 119164, 2024.
- DOI: `10.1016/j.oceaneng.2024.119164`
- arXiv: `2412.07332`
- arXiv PDF: `https://arxiv.org/pdf/2412.07332`
- 作者 MATLAB 参考实现: `https://github.com/prochazo/mpc_faa_matlab`

建议本地 PDF 文件名：

```text
docs/reference/papers/prochazka2024_mpc_faa_moving_boat.pdf
```

公开 PDF 优先来源为作者所在 CTU MRS 论文库，其次为 arXiv：

```text
https://mrs.fel.cvut.cz/data/papers/2024_Prochazka.pdf
https://arxiv.org/pdf/2412.07332
```

本地归档只有在上述 `.pdf` 文件真实存在、文件类型校验为 PDF 且记录 SHA256 后才算完成；仅保存 URL、HTML 或占位文件不得标记为“论文已归档”。

## 2. 为什么选它作为主要对标

该工作与本项目最终要求高度一致：

- UAV 在持续移动、升沉和倾斜的 USV/船舶甲板上自主着陆；
- 使用 USV 的位置、姿态及其一阶导数预测生成落舰轨迹；
- UAV 控制模型显式包含 6-DoF 刚体动力学，并在悬停工作点附近线性化后用于 reference-tracking LMPC；
- 在最终 Flare / touchdown 阶段主动同步 UAV 与甲板 roll/pitch，而不是只等待甲板接近水平；
- 使用 Forcing Attitude Alignment (FAA)：随 UAV-甲板垂直距离降低，动态提高 MPC 代价函数中 roll/pitch tracking error 的权重；
- MPC 的控制序列先通过线性 UAV 模型生成完整状态轨迹，再交给下游 trajectory tracking controller；底层 attitude-rate controller 继续保留；
- 同时包含仿真和真实 UAV-USV 实验，可用于本项目方法、消融和指标体系对标。

## 3. 与本项目的正确关系

本项目不机械复刻论文系统。应保留已经完成并验证的：

```text
GNSS rendezvous
+ Planar ArUco Board
+ image-time alignment
+ deck 6-DoF state estimation/prediction
+ Ground-Truth isolation
+ Landing Window / recovery state machine
+ touchdown evidence / safety hold
```

现有 4-state XY Relative MPC：

```text
x = [e_x, e_y, v_rel_x, v_rel_y]
u = [a_x, a_y]
```

继续作为强传统基线和迁移前的已验证控制器，但不再被视为满足“动态倾斜甲板接触时主动姿态同步”最终要求的完整控制器。

最终传统控制方法优先对标论文的：

```text
predicted deck full state
→ flight-phase-dependent full-state reference
→ linearized full-state UAV MPC
→ FAA height-dependent attitude weighting
→ generated state trajectory
→ trajectory tracking controller
→ PX4 low-level attitude/rate control
```

## 4. 当前尚未冻结的实现细节

在阅读论文全文和作者 MATLAB 代码、并完成当前项目 gap analysis 之前，不提前决定：

- 是否逐项采用论文 12-state Euler-angle LMPC 状态顺序；
- 是否直接使用 rotor-speed-squared 作为本项目优化输入，或做与 PX4 接口兼容的等价输入重构；
- trajectory tracker 最终输出 `VehicleAttitudeSetpoint` 还是 collective-thrust + body-rates；
- FAA 指数函数的系数、启用高度和最大 roll/pitch 权重；
- heading/yaw 从 FOLLOW 阶段同步还是只在终端阶段同步；
- MPC horizon、控制频率、状态/输入约束与求解器设置。

这些参数必须来自论文/开源实现、当前 x500/PX4 动力学能力、离线模型一致性测试和分级 SITL 资格化，不允许凭经验直接填写。

## 5. 后续必须做的对标审计

1. 逐项读取论文中的 UAV 6-DoF 模型、线性化点、离散化、增量输入 LMPC、约束、FAA 和状态机。
2. 审计作者 `mpc_faa_matlab` 的状态排列、A/B 矩阵生成、Q/R、horizon、约束和 trajectory reconstruction。
3. 与当前 `RelativeMpcController`、`TrajectorySetpoint`、PX4 PositionControl/RateControl 接口做逐模块 gap analysis。
4. 冻结“保留 / 扩展 / 替换”清单和最小迁移路径后，先做 ROS-free 模型与求解器 parity，不直接上动态接触。
5. 新控制器必须与现有 4-state Relative MPC 做同工况 A/B，而不是删除旧基线。
