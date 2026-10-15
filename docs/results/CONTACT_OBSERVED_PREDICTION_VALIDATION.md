# 封存观测预测连续集合桥离线验收

日期：2026-10-13。模块已实际构建、导出、独立重放；尚未接共享guard/window/candidate/common。统计格点、条件连续传播、控制可行性和完整离线阶段分别判定。

## 实际输入与结果

原995 episode、597,995 origin、11,474,755预测行全量流式检查；543,838 valid origin贡献11,420,598格点mean，54,157 invalid单行原样保留。冻结supported规则复核398,361 supported/199,634 unsupported；同一CA/原逐.05s midpoint Exp节点的最大逐元素差8.881784197001252e−16，未改任何原CSV或格点球。

预先固定每canonical scene最小test seed，五条30s完整观测/预测导出：static310000001、constant310100001、heave310200001、rollpitch310300001、combined310400001。共3005packet，每条601origin，不据误差或控制结果筛选。合格2005packet给出403,005 dense点；1000拒绝H0且无dense。状态为2005 ACCEPTED_UNCONSUMED、273 INVALID_TIME、442 STALE_OBSERVATION、285 UNSUPPORTED_ORIGIN。273原invalid source的age sentinel为−1，先触发时间拒绝；valid=false/H0明确保留，不冒作有效未来观测。

全部60,100 endpoint保留；合格packet的40,100 endpoint都为ROBUST_GAP_NECESSARY_SET_EMPTY。原position球最小51.998255mm、tau=.05为57.171513mm，原physical四足gap仍[0,10]mm；对任意normal的±rho投影给出必要条件2rho≤10mm，因此本表示无鲁棒捕获证书。这不是“真实物理机会不存在”，也不是降落/COMMIT结果。

## 连续推导与独立验证

桥使用原coarse节点锚定CA/分cell Exp，不采用全局一次Exp，也不从GT插dense。离格四球使用真实origin whole-motion speed2m/s、acceleration5m/s²、angular_speed3rad/s、angular_acceleration1rad/s²及mean界；实际右端中心欧氏/SO3偏差只增加内部球。SO3的路径来自J_left(phi)phi_dot范数≤|phi_dot|与凸norm积分梯形上界，reported线性omega不被当成q准确导数。全cell还检查保守whole-set motion包含，非真实profile可行性的必要条件。

独立Python不导入桥数学helper，重算全部403,005个selected dense mean/球，并用canonical独立解析truth仅评价：最大mean差2.220446049250313e−16、最大球差5.551115123125783e−17；四渠道全量包含。position/velocity/SO3/omega最大error/bound比例分别.5189484121/.4489726259/.6274151695/.6584176053；最小余量分别.0301696503m/.1403567663m/s/.0052047253rad/.0244161844rad/s。完整误差与球记录在independent_offgrid_errors.csv.gz。

解析whole-motion核验覆盖五canonical全时域：V≤.158114m/s、A≤.0054m/s²、W≤.020354rad/s、B≤.009682rad/s²；alpha_N包含roll_rate*pitch_rate交叉项。201点的数值覆盖不替代整个实数区间的不等式证明。这里仍是原joint-grid模拟episode边际事件的条件蕴含传播；2e−12是实现数值表示检验预算，不是形式化libm舍入证明、确定性全噪声证明或真实安全概率。

未来观测tick301起明确改变，仅作敏感测试，再实际调用原estimator配置2：≤tick300的预测及packet/dense/endpoint逐字节相同；原完整重放逐字节等于封存coarse。unknown artifact的301packet全H0、无dense；NaN suffix退出2、异常输入和forensic部分输出保留。新4个GTest、原DeckMotionEstimator11/11及joint数学3/3通过。NaN/stale/unsupported/OOD/full suffix/同packet无状态副作用在C++实测。GT只在sensor源及独立评价，没有控制/witness/command/plant推进。

## 复现、身份与边界

命令/环境/PID/退出码/日志/SHA在build/contact_observed_prediction_20261012。Release隔离配置、构建和CTest通过；source完整导出29.061747s、独立评价64.373720s，均exit0。这是批量离线wall time，不是控制50ms周期验收。

raw在/dev/shm/contact_observed_prediction_20261012，compiled build在/var/tmp/contact_observed_prediction_20261012/build。原stats artifact SHA为1410b2ac52f2d8411c4e3e3b37f59b8730277c00fabb8df5d5d204df06cdd868；原qualification SHA为d7b2edd197cc5a4ed1015583522cbd1ea31ff57af4a0e53032d34fe0142308ad，continuous_time_qualified=false逐字节不改。新derived proof bundle绑定它们、新bridge source、source输入、wholecaps、理论及独立输出；后续consumer只可通过独立离线scope消费该bundle，不能把旧certificate的flag改成true。

现模块状态：原观测→资格grid→条件连续集合→一般endpoint输入完成；consumer=UNCONSUMED、real_H=0、runtime=false、execution=false。所有旧282/420欠覆盖FAIL保留。总GOAL仍ACTIVE，完整阶段未ACHIEVED；后续实接guard/窗口/共同任务由主任务处理。
