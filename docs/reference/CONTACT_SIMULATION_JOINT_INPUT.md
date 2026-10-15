# 观测预测的仿真联合不确定性消费契约

更新：2026-10-12。在实现任何新guard/consumer前冻结接口。此入口是离线统计仿真域，不能继承known-synthetic deterministic称号，也不开放runtime/真实执行。原未知/marginal/runtime拒绝行为保持。

## 输入、域与帧

原传感器noise、丢帧与canonical五profile不改。`replay-inertial`只接收模拟相对观测和同采样时刻的明确exact simulated odometry，先计算p_deck_observed^N=relative_observed^N+p_B_observed^N，再把原DeckMotionEstimator观察原点固定0/velocity0。GT只在传感器仿真及独立评价，估计器不读取scene/profile/phase/未来值；Exact odometry是本离线资格条件，现实不作此假设。相同NED sensor noise在不同UAV运动路径上的预测须独立证明差≤1e−12。输出p/v/a是LocalNED，q是deck-up→NED，omega/alpha是NED；不是FRD角速度。各方法共同消费同episode同tick观测和预测，不能将场景GT作为planner标签。

输入身份分development配置选择、prospective calibration、prospective independent test。旧failed calibration/test不用于回调配置，也不删掉。新模块先仅development选配置并锁定；calibration为每scene99 independent episode，独立test为每scene100 episode，每episode30s/20Hz。统计artifact有协议/config/观测/prediction/manifest SHA，joint score为每episode全部supported origin×四渠道×预测grid的最大标准化残差。99%rank99界保证仅在该有限仿真episode可交换性假设下的split-conformal coverage；held-out原95% gate不降低，consumer全局最大包络不读GT scene。低质量/缺帧/过期origin原样输出并H=0，拒绝计入任务失败，不能靠长期WAIT制造效果。

## 消费域与连续集合

拟新增明确scope `kSimulationJointTrajectory` 与purpose `kOfflineSimulationJoint`。只有新purpose可接收此scope，并且仍Synthetic clock；旧known-synthetic purpose仅接受旧deterministic scope，runtime无论scope仍拒绝。purpose固定于guard/binder/task构造，不在每帧静默推断或转标。artifact hash只追溯身份，不单独证明概率；实际consumer须验证独立qualification artifact与冻结supported-origin规则。四渠道H交集、age/clock/frame/sequence/generation/whole-motion、原path39/terminal42与所有owner门保持。

joint grid概率不能直接称continuous-time joint safety。dense201预测点必须来自原CA均值和真实预测器的SO3节点，不从GT填点。原预测器每0.05s使用midpoint角速度左乘Exp，连续段须锚定其实际q_j，再使用Exp(omega_j*delta+.5*alpha*delta²)q_j，不能改成全时域一次Exp而移动已校准的21个姿态中心。半径需用已声明全时域motion bound和端点球补足区间。位置插值误差用二阶差分界(A_true+A_mean)·dt²/8，速度用端点及(A_true+A_mean)时间扩张；SO3姿态用真实与预测旋转的角路程三角界，局部Exp导数须用left Jacobian范数界，不能偷当线性omega；angular velocity用真实alpha及预测alpha扩张。尚未完成这些证明/数值独立测试时，scope/H不能标成continuous资格。

## 输出和验收

输出每tick完整观测、更新状态、origin supported/拒绝原因、21原coarse mean和201 dense source、四渠道界/H、artifact/协议身份；每方法实际forecast/窗口/四态/NMPC/独立命令和plant评估。未知artifact、边界unsupported、错帧/过期/NaN/篡改必须fail closed且无新witness/command。现canonical四足physical terminal gap是[0,.01]m，最宽robust对称余量仅.005m；.015–.025是历史归一化margin样本，不是物理gap门。不能减noise或扩终端带来制造可行性。大于5mm的正向集合可能导致全部机会不获证，这是必须交付的负结果，不能宣称真实物理机会不存在。

先新增domain gate unit checks并独立重放新观测协议，再实际共同任务/独立数学评价与相关回归。finite sample joint qualification/完整50ms/controller/完整离线接触阶段分别判定；real_H=0/runtime_qualified=false继续保留，接触前T与恢复checkpoint不是着陆成功。本文定义接口，不声称新artifact、continuous集合或observed controller已通过。
