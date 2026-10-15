# 模拟观测到 6DoF 预测的独立离线输入合同

2026-10-12。仅 SYNTHETIC_OFFLINE；不修改 estimator、guard、冻结基线或在线节点。

## 问题、假设与数据边界

生成五种已有解析甲板运动的带噪声、缺帧、图像时刻已对齐的甲板相对位姿，再由原 `DeckMotionEstimator` 更新和预测。传感器模型模拟完成坐标转换后的位姿观测，不能代表图像渲染、ArUco 检测或真实相机资格。GT 只由传感器生成器使用，预测 replay 只读取 observations.csv；独立 Python evaluator 从 episodes.csv 的显式离线解析参数重建 GT 标签。

位置为 local NED 米，速度为甲板自身 NED m/s，四元数为 Hamilton wxyz、deck-up→NED，角速度为甲板自身 NED rad/s。平甲板四元数 `[0,1,0,0]`。采样周期 0.05 s，时间原点 1000 s，每 episode 15 s。UAV 观测原点是显式模拟的匀速 B 点 `p_B=(0.2t,-0.1t,-5)`，速度 `(0.2,-0.1,0)`。零 transport delay 是此模块假设，缺帧不重标观测时间。

传感器位置噪声各轴独立均匀分布，标准差 xy 0.01 m、z 0.015 m；姿态噪声为 NED 左乘旋转向量，各轴均匀分布、标准差 0.003 rad。随机数为 mt19937 原始整数的固定映射；全部噪声参数在生成前冻结，不据测试残差调参。每 episode 有周期性双帧丢失、6.0–6.4 s 短缺帧、10.0–12.3 s 长缺帧。默认 estimator 参数原样保留。

## I/O 与实现

`synthetic_prediction_dataset generate NEW_DIRECTORY` 只在新目录写 config.json、episodes.csv、observations.csv。五个 scene 是 static/constant/heave/rollpitch/combined；每个 split 各 8 个 episode seed，development/calibration/test 的 seed 基数分别是 10000/20000/30000，加 scene×100+replicate。namespace 为 SYNTHETIC_OBSERVATION_PREDICTION，独立于历史真实/Marine seed namespace；不得冒称新真实 held-out。

observations.csv 包含 episode/split/scene/seed/tick/time_s/available、相对 deck−B 位姿、模拟 UAV B 位置和速度；不提供 GT twist、运动相位或未来状态。episodes.csv 只供 sensor/evaluator，列出解析运动参数和独立来源身份。

`synthetic_prediction_dataset replay OBSERVATIONS NEW_PREDICTIONS` 每 episode 新建原 estimator；available=1 才调用 update，随后只调用 predict(now)。predictions.csv 包含 origin/tau、以 origin 时刻 B 为冻结原点的未来 deck 位置、deck 自身 v/a/q/omega/alpha，另包含 age、原 update status、legacy trusted flag。预测为空时保留 tau=-1 的无payload行，不删失效样本。原 `.5 s` trusted 标志是 estimator 的既有设置，不是校准结果。

评价标签在 `t_origin+tau` 重建，位置比较 `p_D(t_origin+tau)-p_B(t_origin)`；姿态误差为 `2 atan2(||vec(q_pred^-1 q_truth)||, |w|)`，四个残差为 position/velocity 向量范数、SO(3) 测地角、angular-velocity 向量范数。独立评价器还核对姿态与 angular velocity 的刚体关系，保留每一行残差及失效数量。

## 可落地验收

1. 空目录 Release 构建，实际生成 120 个 episode、36120 个 origin；三个 split 的 episode/seed/raw SHA 全不重叠。
2. 原 estimator 实际预测；从只读 observations 再 replay，预测 CSV 必须逐字节相同。改变未来观测不改变 cutoff 之前的预测；非法列数/非有限输入拒绝且不创建输出。
3. 独立 Python 按 episodes.csv 解析运动重算残差、传感器有界噪声和 rigid-body twist；不调用 tested binary 的模型函数，不用 predicted 点充当 truth。
4. calibration/test 分开统计 horizon/channel 的 coverage、width、尾部、最差 episode；仅 calibration episode 的最大残差参与冻结经验界，test 不调参，development 不混入 calibration。8 个 calibration episode 的经验界无法给出 95% 分布无关保证，必须明确报告；数据相关性不通过逐帧计数掩盖。
5. 输出 config/命令/退出码/日志、源码/数据 SHA、独立重放与原 estimator GTest 回归；不改变任何历史 FAIL 或真实 H=0/joint EMPTY。

此模块不建立 runtime guard 消费资格，不把经验 quantile 冒充 deterministic bound，也不声称真实安全概率。一般窗口/执行残差/接触评价由独立后续合同验收。
