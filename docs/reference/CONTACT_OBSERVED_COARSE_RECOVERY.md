# 视觉长失效后的离线粗恢复与连续续接合同

2026-10-16，编码前合同。完整目标仍为观测、估计预测、可信时域、一般窗口、四态、NMPC和独立执行评价；本模块补原观测任务在约10.9s缓存耗尽后的粗恢复，不把本模块通过当完整离线ACHIEVED。仅ROS-free仿真，不改变SITL/online/真实动态接触/正式采集/实机禁令。

## 输入、模型和边界

视觉输入逐字节复用原五development source/export及c70fab…derived proof，原601tick/30s/20Hz、config2、全部noise/dropout、H0/H1、原四球/33物理/39路径/42终端/50ms和实际5m初态不改。未生成新calibration或未见controller数据，不利用既有cal/test选参数。原10.85–10.95s ABORT数据、所有FAIL和冻结baseline保持。

新增输入为原moving_deck_sim::GnssSensorModel的带噪GNSS记录：原gnss_noisy.yaml的5Hz、水平sigma=.8m、垂直1.5m、速度.1m/s、100ms延迟、drop=0、seed=1及WGS84原点。模型先采样/噪声/延迟，再输出采样/释放时间、WGS84与ENU速度；GT仅在独立sensor exporter生成这些测量。控制器只读取测量CSV，不能访问sensor真值/profile/未来行。GNSS无姿态、不生成终端forecast、不更新视觉估计器，不将高斯sigma当有限概率安全界。原视觉relative测量/惯性预测的exact image-time odometry假设保持。

复用GnssRendezvousGuidance和VisualHandoverGuidance原参数：freshness1s、稳定1s、jump5m、水平2m/s/.2m单步、一致性3m、handover .5s；采样/释放时间额外验证非未来和单调，sample age≤1s。过期、非法、跳变不刷新接收身份。每tick只消费release≤now的行。GNSS垂直噪声不用作精确离板高度。

## 恢复和续接

原proposed视觉接近/immutable前缀消费不改。首次合格来源前仍保留原有限bootstrap；已有合格视觉后，失效年龄超过原.5s或合格前缀耗尽时进入粗恢复，停止下降并丢弃旧certificate的采用资格。粗恢复使用同一实际UAV状态、实际previous/control、同一native adapter，不reset/project plant状态，不追加预测H、改时间戳或填失效forecast。

粗恢复水平目标来自新鲜GNSS并经原limiter；垂直目标以进入时实际body位置为起点，按原恢复速度.30m/s单调爬升至原rendezvous NED z=-5m（若已经更高则保持），仅自身里程计反馈。仅重捕获使用合格新视觉均值，先检查与GNSS水平一致，再按原.5s权重和limiter将水平目标切回视觉，爬升继续。达到原search_z_threshold=.20m且水平误差≤原landing_window.enter_horizontal_error=.15m后恢复视觉接近；RelativeDescentController只清自身参考并按重新捕获时的实际测量初始化，native/plant/previous不reset。视觉再失效撤销handover，重新走粗恢复；GNSS不可用立即有限ABORT，不复用旧H填补。总任务仍600tick/30s，不延长任务预算。

每个coarse/reacquire命令复用原native和observed_approach_control投影，保持原绝对/增量控制球。粗恢复没有视觉预测资格，不能生成新的39连续certificate或称鲁棒精确捕获；独立评价照实保存每一步原39/42、gap、footprint、控制与增量，任何负值不删、不放宽。回到视觉前仍须原Source H1，恢复后采用原Coverage完整/前缀门。没有NMPC/COMMIT/触地时明确记零，不能由恢复闭环称着陆成功。

## 输出和验收

记录原source/export/统计artifact/proof/配置SHA，新增GNSS全部测量与身份、消费到的最后sample/release、GNSS接纳/拒绝、粗恢复/handover/视觉续接转换、原native/投影/previous、全部原rollout/前缀FAIL、实际plant .005s状态和独立39/42/gap，以及含结束tick的全部控制API时间。边界包括GNSS消费、恢复决策/native与视觉Coverage；此前封存sensor/estimator/export生成尚不包含，不冒充完整上游或WCET。

原五development任务逐项独立进程执行，在同一30s连续state/cache下跨过原2.35s长失效、出现粗恢复和实际新视觉续接；不靠重置状态、延长H/预算或替换视觉输入。若不能续接，保留真实FAIL并修实现，不能以有限ABORT代替此正例。另测无新鲜GNSS的有限ABORT、未来/倒序/NaN/跳变拒绝、未到期缓存与重捕获条件；这些负例不被主任务PASS覆盖。独立Python重算GNSS坐标/因果消费、阶段/目标/原native float、投影、完整视觉Coverage与实际唯一plant积分/约束；全部超时和负值保存。

使用隔离构建和原harness的确定性有限插入生成专用入口，不修改冻结baseline或原观测接近harness。生成前后SHA、插入点与全部编译/链接命令留证。相关GNSS/handover/native/coverage回归和精确受影响测试通过后，同步SYSTEM/NEXT/README/OPERATIONS。封存全部输入/日志/结果/FAIL并实际恢复逐SHA后才能回收自身重复副本。
