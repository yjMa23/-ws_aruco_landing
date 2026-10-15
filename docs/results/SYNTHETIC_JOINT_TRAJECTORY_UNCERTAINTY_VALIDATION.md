# 仿真域联合网格轨迹资格及宽界不可COMMIT结果

2026-10-12。状态：**SIMULATION_JOINT_EPISODE_GRID_QUALIFIED_WITH_INFEASIBLE_CAPTURE_WIDTH**。原estimator实现、生产默认、旧replay、噪声、物理/控制门和全部旧FAIL不改。旧八episode经验界与282/420欠覆盖结果仍FAIL；本结果来自新的prospective namespace。

[理论、两种解释与冻结协议](../reference/SYNTHETIC_JOINT_TRAJECTORY_UNCERTAINTY.md)、[构建与实际命令](../guides/SYNTHETIC_JOINT_TRAJECTORY_UNCERTAINTY_BUILD.md)。RUN为 `build/synthetic_joint_trajectory_uncertainty_20261012`，原始数据在 `/var/tmp/synthetic_joint_trajectory_uncertainty_20261012/prospective/source`。完整原CSV保留，不覆盖或重新生成calibration/test；归档路径/SHA与成员身份见RUN archive_manifest.json，源码/依赖/命令/环境/退出码/日志见RUN。

先于prospective数据，四个有限新离线配置在原40个development episode的同字节observations上实际选择。新入口 `replay-inertial-config` 将当前已对齐相对观测加exact当前B位置，传虚拟固定惯性原点速度0，输出直接LocalNED；不读取GT/未来phase。选择规则是supported origin在tau=.05 s的development最大位置、最大速度、配置编号字典序最小。实际选中config2：measurement std=.01/.015/.003，linear/angular jerk std=.02，fit window=1.5 s，其余默认。所选tau=.05最大位置31.704mm，原默认40.059mm，纯CA-KF候选34.088mm；没有根据新test再次选择。development freeze SHA=`781d5c3e3980bb67366dd01d5a1e6e943805da846d349f33df46b428cf6134f0`。

supported origin只依赖实际valid、当前Updated/age0、初始化/重初始化/拒绝后的accepted累计≥20。缺帧/不supported不删除。新样本为原canonical五个固定profile，每scene99 calibration+100 test，各30 s/601 tick；双帧周期缺失与15 s重复短/长失效均按事先协议生成。实际995 episode、597,995 origin、11,420,598有效预测残差行，保留54,157 invalid origin及199,634 unsupported origin，supported为398,361；每episode支持比例最小66.223%。

development冻结正尺度后，一个episode的score同时取四渠道、全部supported origin和全部21 horizon网格点的最大值。各scene99个校准score的第99顺序统计量（alpha=.01）给出相同模拟生成分布/exchangeability假设下至少99%的episode marginal全网格联合覆盖；不能把它解释为给定观察历史的条件概率。全局envelope取五scene bounds最大值，控制消费者不需读GT scene或phase。artifact先冻结SHA，再评价新的500个独立test episode；五scene联合事件均100/100，420 horizon/channel全部覆盖。实测比例是有限样本结果，理论有效性依赖声明的模拟分布，不证明真实概率。

独立统计审计没有导入tested qualifier/conformal函数。它重读origin_gate与全部11,420,598 residual，逐一重算995个episode的21×4 supported最大值、每scene99rank、global envelope、500个heldout全事件和每horizon/channel覆盖；score/maxima/bounds最大差均0，exit0。原40 development/新calibration/test身份分离，new seed namespace不交叠；旧test未用于拟合。

原estimator11/11 GTest及新数学3/3检查通过。虚拟惯性输入的独立frame重放使用相同测量与噪声，在linear、+10m平移、动态B和原实际native B路径上预测最大差分别0、8.160e−14、6.661e−16、4.441e−16，低于1e−12；输入重构舍入差最大8.882e−16。旧generate的config/episodes/observations与原封存SHA逐字节相同。新profile不读取diagnostics注入状态、候选或命令；纯CA-KF候选显式检验fit未启用。

artifact SHA=`1410b2ac52f2d8411c4e3e3b37f59b8730277c00fabb8df5d5d204df06cdd868`；scope=`SIMULATION_STATISTICAL_EPISODE_GRID`，sim trusted horizon=1 s仅指21点网格。real H=0、runtime=false、连续时间资格=false、闭环执行残差资格=false。连续传播必须另用已证明运动/时间覆盖，不能仅对网格插值后称whole-continuous joint。

| horizon s | position m | velocity m/s | SO(3) rad | angular rate rad/s |
|---:|---:|---:|---:|---:|
|0|.0519983|.245774|.0124140|.0542229|
|.05|.0571715|.268664|.0150445|.0586809|
|.2|.0931925|.337413|.0244507|.0720066|
|.5|.214226|.475093|.0500178|.0996222|
|1|.508635|.704767|.110092|.149389|

这些统计合法界不能支持原严格接触捕获。原四足terminal gap为 `[0,.010]m`；对称位置球半径rho收紧后必须同时满足gap≥rho、gap≤.010−rho。所有21点rho≥.051998m，因2rho>.010而区间为空；其他姿态/执行误差只会进一步收紧。这是当前表示下的robust几何不可行结果，不放宽原5mm半宽、不删卡宽界的origin，也不把WAIT称着陆成功。

本模块交付可追溯mean/bounds/身份/支持域与完整统计负结果。后续完整桥必须同时校验新scope、exact image-time B odometry、冻结配置、支持域、canonical分布与1s网格时域；未知/陈旧/超域继续拒绝。它不解除SITL、在线接管、动态接触、正式采集、实机或Git写操作禁令，最终离线GOAL尚未完成。
