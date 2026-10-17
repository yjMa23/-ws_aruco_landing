# 逐周期观测估计与可信预测处理合同

本模块只推进完整离线目标中的计算联接，不改变原统计资格、输入、误差球、39/42、50ms或运行禁令。输入仍为独立development五源；不是新calibration或未见controller test。已封存粗恢复作为父模块，所有旧FAIL不改。

## I/O、坐标与假设

每episode独立构造原DeckMotionEstimator/config2：measurement std为.01/.015m、.003rad，linear/angular jerk为.02，fit window=1.5s，其余原默认。每tick仅输入当前帧identity及已对齐的Observation；忽略封存Frame的预测、球、gate、H和状态字段。测量在原虚拟惯性原点中为 `p_measurement = relative_position + original_body_position`，姿态为原deck-up→NED；估计器UAV速度显式为零。此为原exact-image-time-odometry离线合同，不是当前实际相机FoV/像素仿真，也不将旧图像重新标成当前UAV采样。

时钟为原synthetic `1000 + .05*tick`，同episode/epoch/seed、tick必须连续；倒退、重复、换身份在修改状态前拒绝。仅available时update，缺测不伪造观测、不reset原历史。随后实际调用predict(now)，保留原invalid、observation age、legacy trusted和21点CA/SO3。initialize/reinitialize后accepted counter=1，updated时递增，拒绝时清零，缺测保持；supported按原updated/age≤1e−9/counter≥20。原连续build再执行严格age==0、whole-motion与全部suffix门，产生原201点/H≤1或原H0/20拒绝端点。禁止从封存预测补值。

输出为重建Frame。只读封存Source仍用于身份/原bounds/proof认证与独立对照；formatter仅使用其原bounds/proof，实际任务消费重建帧。GT仅保留于原独立plant评价，估计器和预测构造不访问GT/profile。GNSS粗恢复沿用父模块，不提供精确预测。

## 一般机会和控制边界

原20端点经generate_contact_opportunities与当前实际UAV状态、实际previous同tick计算，所有covered集合及失败理由记录。记录原每端点位置球和必要gap宽 `.010-2*r_p`；负宽只说明该鲁棒捕获集空，不说明物理机会不存在。此模块保留原接近/粗恢复唯一消费者，不因机会生成就授权COMMIT；一般窗口owner/NMPC采用仍须后续真实ready、binder与owner握手，不能称已激活。

## 耗时与验收

原决策计时起点必须移至实际update/predict/build之前，包含原native/Coverage、一般机会生成和粗恢复诊断。另保存估计预测与连续包阶段时间，并保存从起点至事件/实际plant评价结束的逐周期时间；未计CSV装载、原噪声生成、像素渲染/检测、进程启动和封存。不能称完整像素上游或WCET资格，原50ms门不变，超时保留原FAIL且不重跑覆盖。

计算仍在原同tick同步synthetic消费合同下，publish/receive保持原origin。新增wall计时不等于真实零延迟资格；非对齐compute/adoption lag、抖动以及它们对预测年龄/实际状态的影响仍待单独验收。

先逐点对照五源全部3005帧、21/201点和20端点（coarse沿原1e−12预算；字节身份另验，不能用预算冒充相同），并导出完整重建coarse供独立Python比较。污染旧预测字段不得改变重建结果；时钟/身份负例拒绝。再用原五源30s实际任务验证，独立读取完整恢复副本重放实际轨迹、原39/42、native及恢复状态；若数字文件确实逐字节同父全量重放，只按身份复用数学并独立复核新stream与时间/机会，不把重复执行计作独立cohort。任何不同必须全量数学重放。全部命令、退出码、输入/源码/实际binary SHA和FAIL封存后实际恢复。
