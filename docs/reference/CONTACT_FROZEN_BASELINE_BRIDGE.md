# 冻结传统基线的离线设定点桥接与定位参考点契约

2026-10-11，实现前登记。仅ROS-free、显式known-synthetic development，不授权任何在线接入、SITL或接触；真实联合资格EMPTY、H=0。本模块是完整公平任务比较所需的接口依赖，完整任务成功率/预测校准/执行辨识/真实触地仍另行验收。

## 问题与来源

复用当前只读MovingTargetTrackingController、MotionPredictor、PredictionInformedReference、AdaptiveRelativeVelocityGain及RelativeMpcController，按px4_aruco_landing_node.cpp的有效水平分支形成原TrajectorySetpoint掩码，再调用已存在NativePositionRateAdapter及独立ideal-rate COM plant。禁止替换控制公式、QP、阈值、权重、warm-start、原失败输入或native限。新桥接仅落test/contact_baseline_offline；新杆臂转换集中coordinate_transform，原已验证接口不重写，不接production node。

源码参数取当前只读px4_aruco_landing.yaml；启动脚本start_sitl.sh记录相同defaults。三个源配置分别为PREDICTED_POSITION_VELOCITY_FF、RELATIVE_MPC、PREDICTION_INFORMED_REFERENCE_MPC；前两者vff=1.0，第三vff=0.25来自原combined_s1 manifest与PREDICTION_INFORMED_MPC_DYNAMIC_READINESS_20260831.md，tau=.45、trusted horizontal=.55、max prediction age=.20。adaptive enabled=true、gain .25..1.2、滤波.2/acceleration阈值.05/.35和上限1.5来自YAML，不能误用C++结构默认max_gain=1.0或adaptive=false。MPC原N20/dt.05、Q=[8,8,2,2]/QN=[16,16,4,4]、R=.2、deltaR=1、accel1.5/delta.25、disturbance/FF scale1、strict solved、tol1e-4、20ms均保持。生成器自动提取完整相关字段到C++与JSON并登记来源SHA。

这是当前冻结源码配置加有证据的历史PIRMPC覆盖，不是历史全PX4运行参数快照；未读取Bag或用任何held-out残差选择参数。原实际PX4参数/定位原点/执行时域资格仍欠。native默认内核参数、29.43 N/normalized、m=1.5/g=9.81均沿前一known-synthetic实验；它不是历史frozen low-level response。旧task30协议和原native double 5e-5 FAIL保留，不据本模块宣称论文性能排序。

## 输入、输出与时间

bridge输入：原MovingTargetTrackingInput（当前p/v、当前estimate、absolute current_target、CV predicted参考、视觉新鲜/age/dt）、可选当前发布的DeckMotionPrediction、明确terminal_phase，以及有限body-origin vertical target Z、可选vertical velocity和yaw。全部NED、m/mps/mps2/rad/s；dt在native适配域(0,.05]，各量必须是同采样时刻已对齐数据，bridge不负责在线clock/owner/adoption证明。DeckMotionPrediction位置以本次UAV定位原点为相对锚点；PIRMPC按原evaluate用当前body XY加选中相对位置。future velocity/acceleration不进入controller。

输出optional：原selected水平command、完整RelativeMpcResult、原trajectory掩码、terminal-rule与MPC-fallback诊断。位置XY+Z始终有效，速度XY来自原限幅FF，可选Z原样，acceleration XY仅原strict successful MPC允许，Z保持NaN，yawspeed保持原node NaN。Rule无QP；Relative/PIRMPC当前QP状态始终[e=current deck-current body, v_rel=current deck-current body]，不得用未来参考代替current state或加入新reference objective。PIRMPC只改变位置参考。

原node并行计算primary/fallback每周期。terminal_phase=true（FINAL_DESCENT、TOUCHDOWN_CANDIDATE_HOLD、TOUCHDOWN_HOLD）不solve，清QP/previous-u并选predicted rule；解除terminal后从cold重建MPC history。非terminal strict solve失败同样清MPC历史并选择当次独立有效rule fallback，显式记录它，而非复用失败MPC输出。无效tracking或bridge域输入无output，清bridge histories；runner不推进plant。原node的hold-last-position、GNSS/视觉任务、垂直下降/触地状态机未在本桥接中替代或宣称复现；完整公平任务比较必须补齐这些原分支。terminal NMPC失败0 command/0 advance合同不因legacy fallback改变。

## 定位参考点运动学

共同plant状态为COM G；synthetic r_BG^B=[.02,-.01,.03]m是B→G。当前native/legacy输入显式用B，禁止把COM p/v误当B。新增纯coordinate helper针对同一刚体参考点O→P固定杆臂r_OP^B：

    p_P^N=p_O^N+R_NB r_OP^B
    v_P^N=v_O^N+R_NB(omega^B cross r_OP^B)
    a_P^N=a_O^N+R_NB(alpha^B cross r_OP^B+omega^B cross(omega^B cross r_OP^B))

其中R为Hamilton wxyz FRD→NED，所有输入有限、单位q误差<=1e-8，输出溢出拒绝。不自动修复非法q，不包含传感器标定。COM→B取r_OP=-r_BG。共同ideal-rate ZOH每次反馈用上一实际held control的左极限omega、alpha=0与COM actual acceleration；控制切换的impulsive alpha不属于有限测量模型，不宣称该假设是实际PX4时间导数。新commands和实际plant姿态分别保存，禁止直接把desired attitude写入actual。

## 编码前验收

1. coordinate原用例保留，新增零杆臂/旋转正负号/往返/alpha与centripetal/独立有限差分/NaN Inf非单位及溢出拒绝；解析参考绝对1e-12，有限差分独立epsilon1e-4预算1e-6，原plant1e-10不变。
2. 源参数与YAML/历史manifest完整相关字段一致，非法模式拒绝；三个profile的bridge在独立构造原classes的手工node接线上逐DTO/当前QP input/strict first-u/terminal停用比较；1e-9用于same-input double接线，float DTO按原float转换相同。未来位置只改变PIRMPC position参考，future twist扰动不改变命令，坏prediction走原CV fallback；不把缺future预测当新fail gate。
3. reset/terminal→tracking/warm→invalid/failure后的history与cold一致；合法rule fallback和失败MPC分开记录；无valid tracking时0 output/0 plant。输入q/dt/age/float异常分别拒绝相应层，不增加在线publisher。
4. 复用原五synthetic scene参数；每scene×三源profile完整2s/40原native调用，10个.005实际RK4小步/周期，合计15 episode/600 interval/6,000步。统一初态COM(.04,-.025,-.5)、roll.005/pitch-.007；目标body Z=current deckZ-.6，velocity Z=current deck velocity Z，yaw0；前20周期tracking、10周期显式terminal分支、10周期回到tracking。此phase schedule用于适配验证，非真实窗口/下降/触地任务。
5. 全部actual/native/point/COM/左极限反馈/phase/QP/history/耗时与原39/42余量保存，不要求tracking达到terminal capture，不通过裁剪native rate或放宽门造PASS。独立Python重算point运动学<=1e-12、同输入native float<=5e-5，6000步actual controls重放<=1e-10；保留所有负余量与50ms miss。原334行native、double FAIL、float PASS不改。
6. 原六个相关math GTest、当前native三个门、window12、NMPC22/预检/原ROLL/HEAVE及AGENTS隔离symlink/compile_commands纯C++回归；全部argv/env/config/exit/log/XML/source/dependency/artifact SHA可复现。14历史树/范围外dirty/index/HEAD/PX4/原tmp证据保护，不stage/commit/push。

剩余：完整Rule/Relative/PIRMPC原任务及proposed公平比较、必要窗口/uncertainty/contact/attitude消融、连续恢复handover/replanning、实际触地/反弹/settle、真实校准H、原double差异适用域和50ms/WCET/实际PX4采用。source-profile与软件adapter PASS不等于这些项目完成。

原node分支补充（首次构建前）：parallel rule若无有效output，terminal或MPC失败分支仍保留当次有效primary，且不发布MPC加速度；bridge保留这一行为并以selected_rule_fallback明确区分，不伪造rule。原hold-last仍未包含。五scene运动值逐项沿reference_scenario原参数，common初态和2s phase schedule是本模块预登记新development输入，不替换原六场景/失败请求。

## 实际结果与未通过门（实现后，不修改上述前置验收）

见[报告](../results/CONTACT_FROZEN_BASELINE_BRIDGE_VALIDATION.md)。15段完整执行/独立point-native-plant参考及原回归通过，bridge7/8。原dt .025 positive合法/model仍.05的输入保留，错误新oracle经直接原类审计修正。真实speed10失败后的reset→fresh首命令一致性1e-9门未通过：原类与bridge同序列误差0，但二者对fresh均1.029164343e-6。原门/输入/失败保留、冻结reset未改，不能宣称全部solver内部状态重建或模块整体qualified。原native double门仍FAIL；完整CTest8/11、exit8，fixture依赖Not Run与直接独立Py PASS分开记录。原node hold-last/完整任务和真实接口仍欠。
