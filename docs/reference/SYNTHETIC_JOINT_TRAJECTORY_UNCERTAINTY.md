# 仿真域 episode 联合网格轨迹不确定性合同

2026-10-12。当前实现前冻结的协议；旧八 episode 经验界及 test 282/420 欠覆盖结果保持 FAIL。这里不修改原 estimator、guard、window、common runner 或控制安全阈值。

## 两种解释与选择

确定性解释要求证明：对传感器噪声集合中的每个输入序列，原 Kalman/kinematic fit、SO(3) 更新、创新拒绝、缺帧和重初始化均有覆盖全部轨迹的可计算误差界。目前没有此证明，有限残差样本和均匀噪声的有界支持不能充当这个证明。

本模块采用统计解释：冻结 development 尺度，以一个完整 episode 为独立单位，用 split conformal 顺序统计量覆盖该 episode 中四渠道、全部 supported origin 和全部 21 个 horizon 网格点。全部 valid 输出仍保存，但尚未通过可观察支持域的origin不在证书内。资格只在声明的模拟分布与 episode exchangeability 假设下成立；不是每个观察历史的条件安全概率，也不是确定性界、真实概率、连续时间界或闭环执行残差资格。理论依据为 [Angelopoulos/Bates split conformal 定义与证明](https://arxiv.org/pdf/2107.07511)，此处将整个 episode 当作一个结构化观测。

## 编码前冻结的样本与模拟分布

- 五个原 canonical scene：static/constant/heave/rollpitch/combined，逐值采用 `TerminalNmpcClosedLoop::reference_scenario` 的固定参数；不以随机phase混合代表固定profile。constant v=(.15,-.05,0)；heave A=.015/f=.60/phase=.20；rollpitch roll A=2°/f=.50/phase=.10、pitch A=1.5°/f=.40/phase=-.20；combined v=(.10,-.03,0)、heave .010/.50/.15、roll 1.5°/.45/.10、pitch 1°/.35/-.15。新episode30 s/601tick覆盖原共同600tick任务，0.05 s 观测周期、1 s/21-point 预测不变；只允许下述新离线参数选择，原生产默认/旧replay不改。
- 位姿噪声仍为各轴独立 bounded uniform，标准差 xy=.01 m、z=.015 m、NED左乘旋转向量各轴=.003 rad；UAV B odometry是假设exact的当前传感器输入，允许动态B路径。
- 周期性双帧缺失 offset 从原 mt19937 整数 modulo31 抽样，固定失效模式每15 s重复：6–6.4/21–21.4 s短失效、10–12.3/25–27.3 s长失效。scene 在此是评价分组，不交给控制消费者。
- 每 scene 新 calibration=99、new test=100；seed namespace 分别为 `210000000+scene*100000+replica` 与 `310000000+scene*100000+replica`，replica 从1起。仅使用旧 development 八 episode/scene 冻结尺度；旧 calibration/test 不用于新拟合。
- offset/noise 采用每 episode 独立初始化的 mt19937 流，实际结果可复现。统计结论显式假设这些模拟 episode 流按相同随机生成法 exchangeable；SHA 身份分离证明数据未复用，不证明真实统计独立或真实分布有效性。
- 目标资格至少95%；预先采用更保守的99% conformal 水平，alpha=.01、n=99、rank=ceil(100*.99)=99，使用实际最大联合 score。没有根据新 test 调整界。test 仅一次评价，不用于进一步模型选择。

## 公式、坐标与边界

四残差 `r=(||e_p||_2, ||e_v||_2, SO3(q_pred,q_truth), ||e_omega||_2)` 使用原观测合同的 NED、deck-up→NED、冻结 origin B 定义，单位 m/mps/rad/radps。

新预测入口采用显式虚拟惯性原点：只用当前已对齐观测与exact当前B odometry作 `p_D_measured^N=rel_measured+p_B_observed`，送入原 estimator 的 Pose3d.translation，并传虚拟原点速度0。此原点在NED恒0，原update的原点位移补偿恒0、初始化速度0；输出position直接LocalNED，velocity仍是deck自身NED量。原接口没有要求必须在真实UAV原点；一致的相对固定虚拟原点是其原方程的合法输入，原estimator实现不改。GT不在转换器中，sensor先作rel输入、转换器只读同图像时刻B odometry。相同世界/噪声在linear/dynamic/actual finite B路径上的转换输入与预测应等价，独立预算1e−12。exact odometry是仿真假设；有误差B位置/时间则需要重新资格化，不能套用本artifact。旧replay保留冻结B语义，新入口单独命名 `replay-inertial`。

旧 development 的原始observations逐字节输入不变，仅新inertial入口作已声明帧转换。相对原点旧残差/旧FAIL原样保存；新development/新calibration/test误差标签采用LocalNED输出与世界deck直接比较。conformal 秩证明只要求尺度与选择规则在校准前冻结，不要求development与calibration同分布。

## 仅development的有限参数与supported-origin选择

本次新离线配置只在原8×5个15 s development episode中选择，不修改生产默认、旧replay、原噪声、原物理模型、控制门或任何失败输入。预注册四个候选：0=原默认；1/2/3的measurement std为传感器模型已知`.01/.015/.003`，linear/angular jerk std均`.02`；fit window分别为`1.0/1.5/.20 s`，其余参数原样。配置3在严格20Hz下最多5个样本，小于原fit最小6个样本，实际使用原CA-KF fallback；每tick检查原 `translation_fit_valid()==false`，不读取diagnostics替换state、mean或控制。更密采样不在该配置域。

supported-origin完全由传感器/估计器可观察量决定：实际valid预测、当前update_status=Updated、age≤1e−9、初始化/重初始化/显式拒绝后的实际accepted update累计至少20。缺帧保留累计，但当前缺帧不supported；长缺帧重初始化重新累计。全部invalid、不supported和被拒绝origin仍保存，不能伪装成校准缺失数据；所证明的joint事件只覆盖supported-origin子集。

候选排名为新development supported残差在tau=.05 s处的 `(max position, max velocity, config id)` 字典序最小；仅运行这4组一次，无隐含搜索、无new calibration/test选择。随后冻结所选参数、supported规则、全部scene/horizon/channel的development max尺度与SHA。物理terminal足gap严格为原`[0,.010]m`，半宽5mm，不能把宽界称可COMMIT；developer量级记录单列，若统计合法界大于此余量，后续窗口必须保留不可行负结果。

按 scene s、horizon index j、channel c，从所选新development supported origin 的最大残差冻结正尺度 `a_sjc`。对一个新完整 episode e 定义唯一 score：

`S_e = max_(supported origin o, j=0..20, c=0..3) r_eojc / a_sjc`。

校准 episode 的 99 个 score 排序，`q_s = score_(99)`，得到 `b_sjc=q_s a_sjc`。exchangeability 下，秩对称性保证新的同域 episode 全部这些残差同时进入集合的 marginal probability 至少99%。没有把相关帧当作有效 n，也没有分别四渠道后假称联合95%。

控制侧可消费全局 envelope `b_jc=max_s b_sjc`，因此不需要 GT scene/phase；对每个已声明 scene，该 envelope 仍包含其校准集合。输出21网格行，支持相同网格的自适应 opportunity 选择；网格之间任何连续时间扩展必须另加已证明的运动/时间覆盖界。本模块不插值推定连续覆盖。

无预测的 origin 单列、无 payload；不因无输出删除整个 episode。资格覆盖 valid 输出，初始/长失效的 invalid 行须继续 fail closed。原 legacy trusted flag 不参与拟合或资格。超过1 s horizon、非原固定profile/采样/噪声/缺帧分布、有误差或未对齐 UAV odometry、真实图像、闭环执行 lag/residual 均不在资格域。

## I/O 与验收

新 `generate-prospective NEW_DIR` 只生成一次新 calibration/test observations/episodes/config；原 generate/replay 行为与旧结果保持。新 Python 管线从只读旧 development residual 冻结 `development_scale.json`（SHA），实际原 estimator `replay-inertial` 新 observations，独立评价全部有效预测点并保留 invalid origin。先冻结 calibration artifact/SHA，再评价独立 new test，不重新拟合。

artifact schema `simulation_joint_trajectory_conformal_v1` 包含 domain/config/source SHA、alpha/n/rank、全局21×4 bounds、各scene q/scales、joint scope=`EPISODE_VALID_ORIGIN_GRID_ALL_FOUR_CHANNELS`、sim_trusted_horizon_s、real_H_s=0/runtime=false。sim trusted H 固定资格候选1 s；只有预注册 test 每scene的完整episode joint coverage ≥.95、数学/身份/重放验收通过才发布1 s，否则发布0并保留 FAIL。即使通过，scope仍是仿真统计网格资格，不是 kKnownSyntheticDeterministic。

验收实际生成995新episode/597995 origin；全量独立 test coverage、horizon/channel width/coverage/尾部与最差episode、逐点 residual、whole-episode score、invalid/reinit分类均交付。独立检查quantile rank（n<99在本99%协议拒绝）、joint=max而非逐帧count、calibration/test身份和原development来源、单独test不能修改artifact；原 estimator GTest 回归。唯一 raw 在/var/tmp，不复制数GB预测，不覆盖任何旧FAIL；保存命令、环境、退出码、日志、源码与数据SHA。
