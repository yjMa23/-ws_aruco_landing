# 因果相机线速度平滑与融合资格化

## 问题、假设与范围

本实验回答：既有 PX4 runtime 速度经过最小因果平滑或等权融合，能否同时满足相机自身线速度和下游甲板速度精度门，从而进入独立数据资格化？它不是动态下降授权。

前驱线性外推 E3/E5/E9 全部失败；H0 corrected source RMSE/P95 为 `0.0830023430/0.1289937064 m/s`，下游甲板速度 RMSE/P95/worst-block 为 `0.1057151098/0.2099790035/0.1240035651 m/s`，best lag=`-0.05 s`。完整冻结值及 H0/L0 replay 沿用外推结果 JSON。

VO 与 VLP 都是 PX4 状态输出，不假设独立、白噪声或无偏。短历史均值只可能降低高频误差，也可能增加运动滞后；必须同时报告实际 source error、下游误差和 lag，不能用平滑后的外观作为成功证据。不增加传感器、依赖、生产参数或新控制算法。

只读既有 `simulator_gt_velocity_capture_requalification_20260903/combined_s1`。路径由命令行提供，不在脚本中硬编码。不得读取 rigid held-out，不生成新 SITL/Bag，不改变 KLT、PnP、姿态、角速度、相机外参或 solver。先提交此计划，再编码和评分。

## 坐标、时间、单位与输入输出

所有线速度为 local NED，单位 m/s；角速度为 body FRD，单位 rad/s。使用既有 PX4→ROS mapper 和 effective release 次序。图像采样时刻为 `t_I`，收到图像时刻为 `r_I`。VO 样本含采样时间、release、NED velocity、rotation、angular velocity 和 reset_counter；VLP 样本及其 vxy/vz reset 使用既有 loader 的有效性契约。

候选只能使用 `sample_time <= t_I` 且 `effective_release <= r_I` 的样本。历史严格递增、同一 reset 段、全部有限。VO latest age 不超过 `0.020 s`；N 样本总跨度不超过 `0.10 s`。M3/M5/M9 分别独立检查数量，不能因 M9 不可用否决 M3。VLP 复用既有 latest-prior selector，但该 selector 本身不检查最大 age；本轮 F0 显式预注册 VLP age `<=0.030 s`，超时失效，不使用无限期 hold。不修改 mapper。

输出是每个 origin 的候选相机 NED 线速度、有效性及失败原因；无效不作 baseline fallback 后冒充 candidate coverage。

## 冻结候选与推导

使用前驱同一 982 个 measured-KLT origins，冻结候选集合为：

- H0：latest-prior VO hold，必须 exact replay。
- M3/M5/M9：最近 N=3/5/9 个合法 VO 线速度的等权算术平均。
- F0：latest-prior VO 与 latest-prior VLP 的等权线速度融合。
- L0：corrected physical camera linear velocity，只作离线正对照。

设 VO 的 NED body velocity 为 `v_k`，最小常值最小二乘问题为
`min_v sum_k ||v-v_k||²`。令导数为零，得到 `v_MN=sum_k(v_k)/N`。
F0 固定为 `v_F=(v_VO+v_VLP)/2`，不从 Ground Truth 学习权重，不搜索权重。

全部 runtime 候选复用 H0 最新合法 VO 的旋转、角速度和相机杆臂：

```text
v_C^N = v_candidate^N + R_NB,0 (omega_0^B × r_BC^B)
r_BC^B = [0, 0, +0.14] m
```

这是 current-image camera velocity 的估计，均值历史的平均 sample age 必须另行报告，不能通过修改输出时间戳隐藏滞后。

评分真值复用已资格化 O→B→C 参考点修正：
`v_C,GT^N = v_O^N + R_NB(omega^B × [0,0,-0.10] m)`，严格插值至 `t_I`。GT 仅在候选构造后离线评分。

## 同源误差诊断

在共同有效 origin 上计算 VO/VLP 二维误差 `e_VO`、`e_VLP` 的每轴 Pearson 相关、均值偏差及 RMS 差值；零方差相关报告 null，不填 0。诊断不能改变候选集合或选择规则。可报告固定 F0 的实际误差，但不得将相关性当作独立性证明或在本轮加入最优权重回归。

## 验收与分类

1. 首先要求 origin=982、H0/L0 source/deck 与前驱 JSON 的冻结量在 `1e-9` 内一致，corrected native-GT frame/reference-point gate PASS。否则分类 `CAUSAL_CAMERA_LINEAR_SMOOTHING_FUSION_PROVENANCE_MISMATCH`，停止解释。
2. 每个 runtime 候选 coverage>=99%、future-use=0、nonfinite=0；source horizontal RMSE<=0.08 m/s、P95<=0.15 m/s。
3. 只有 source gate 通过的候选才运行下游同一 measured-KLT solver。保持 runtime angular/rotation、原始端点、PnP 几何及所有 solver 参数不变。要求 deck RMSE/P95/worst-5-block RMSE<=0.10/0.20/0.12 m/s、coverage>=99%、abs(best lag)<=0.05 s、construction/solve failure=0。
4. 同时通过 source/deck 才分类 `CAUSAL_CAMERA_LINEAR_SMOOTHING_FUSION_DESIGN_SUPPORTED`；按最低 source RMSE 选候选，与全局最小值差<=1e-6 时按 M3、M5、M9、F0 的顺序选。没有通过者则 `CAUSAL_CAMERA_LINEAR_SMOOTHING_FUSION_NOT_SUPPORTED`，selected_candidate=null。
5. source 未通过的候选下游报告 NOT_RUN_SOURCE_GATE，不能报告假造的零误差。保留所有候选和失败原因，不扩大窗口/搜索权重/换 seed。

## 构建、数据流与验证

模块落点为 `scripts/qualify_causal_camera_linear_velocity_smoothing_fusion.py` 和现有包 test 目录，CMake 注册普通 Python unittest。复用 `qualify_causal_vehicle_odometry_linear_velocity_extrapolator` 的因果历史选择、`audit_causal_current_camera_linear_velocity_sources` 的 VO/VLP/GT 契约、`residual.generate_runtime_origins`、corrected reference-point qualification 和既有 source/deck scorer。禁止复制时间映射器或整个前驱 evaluator。

实现顺序：先保存测试失败证据，再写均值/等权融合、独立历史与 reset/release 有效性、相关性零方差处理、source 先行门及全局 tie selection；合成常值、含噪和变化速度序列检查输出及平均 age。随后仅运行一次固定 design 评分，保存完整 JSON、manifest generation commit 与哈希。

环境与完整构建命令沿用 `docs/guides/OPERATIONS.md` 第 1、2 节及外推隔离验证段：ROS Humble、现有 px4_msgs、NumPy、已有求解器依赖，不新增依赖。CLI 为 `python3 scripts/qualify_causal_camera_linear_velocity_smoothing_fusion.py "$EPISODE_DIR"`，stdout 输出 JSON，provenance 失败 exit 2，其余完整结果 exit 0。

交付前完成 targeted unittest、全仓 colcon build/test/test-result、diff check；同步系统总览、下一步计划、结果/JSON、provenance、根/包 README 和操作指南。

## 后续决策与安全边界

通过 design 只允许另行提交 rigid held-out 资格化计划；不得直接接入 production。失败则关闭本轮固定均值/等权融合族，先解释剩余偏差、低频误差与同源性是否支持新的信息来源，不连续扩展平滑器参数搜索。

最终仍需独立数据 → production shadow → 安全高度控制 → 连续 readiness>=1 s 且 false-open=0 → 分级动态下降。当前所有下降/contact、NAV_LAND、自动 Disarm、GT runtime 输入保持禁止。
