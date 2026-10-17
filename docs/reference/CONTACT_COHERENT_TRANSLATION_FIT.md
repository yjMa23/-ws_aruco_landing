# 因果原始位姿的一致平移拟合对照

2026-10-16，实现前合同。当前完整离线目标、GT边界与全部运行禁令保持。只使用已经登记的五个controller-development原始观测，不访问旧calibration/test或新的独立test，不替换原失败输入。父证据为CONTACT_ACTUAL_PERIOD_RECORDING，SHA c0203295c6cf2c4358412a591115a092c4e973a88e60ece87af770738f7ac699。原production、估计器、原stream、统计球与源proof不修改。

## 问题、I/O与边界

当前DeckMotionEstimator在KF位置序列上作1.5s二次拟合，输出当前KF位置与拟合速度/加速度；这些量并非同一个位置多项式的系数。该事实不自动证明它错误或新方法更优。新增唯一对照用同一原始测量、同一原门接纳历史，在同样1.5s窗口拟合同一CA位置多项式，输出一致的p/v/a；只有实际开发重放能决定是否改善，不能事后挑输入或更改球救援。

输入按原连续tick/episode/epoch/seed/synthetic时钟1000+.05k消费。原stream完整重建并负责原异常接纳/initialize/reinitialize/reject/timeout；新模型只在原status 0/1/2且available时接纳位置 z_i=relative_position+original_body_position（m，惯性NED）。initialize/reinitialize清本拟合历史；拒绝或缺测不添样本、不伪造当前测量。旧available原始图像时刻exact-odometry假设保持，无当前相机像素/FoV资格。

输出独立模型DTO及21个6DoF均值，不能拷贝旧H1/derived proof/联合球。原姿态q、NED角速度与角加速度逐字段保留base stream，只有平移三量改动；无新的角模型、姿态约束、控制命令或plant推进。新模型永远标NOT_CALIBRATED/H0，未完成新development选择→新独立calibration→新独立test前，不能进入原已封存统计消费域。原52mm最低位置球及5mm必要空捕获结论保持，不赋新方法人为小球。

## 拟合与预测

令最新被接纳样本时刻t_a为中心，窗口保留t_i≥t_a−1.5；至少6个样本才拟合。设计行 d_i=[1,t_i−t_a,(t_i−t_a)^2/2]，最小化Σ||z_i−d_i C||²，通过列主元Householder QR求C（3×3）。C行分别为p_a、v_a、a_a，不再组合旧KF位置与新导数。无噪声常加速度轨迹应精确恢复至浮点预算；测量随机误差与模型偏差的界留待新统计资格，QR数值成功不是安全概率。

在当前时刻t_n或未来τ∈{0,.05,…,1}：p=p_a+v_a Δ+.5a_a Δ²，v=v_a+a_a Δ，a=a_a，Δ=t_n+τ−t_a。缺测期间只在base.predict仍有效时输出该外推，保留base observation age；不延长原预测/观测门。首次6样本前完整沿用base平移，仅为完整发展数据比较，supported仍按原updated/age0/20连续接纳条件记录；不增加可用来源。

状态更新先验证身份/时钟与测量finite，由原stream抛错时本拟合历史不变。QR非有限/秩不足不得输出有效新fit，保留明确失败。fit只用于此offline对照，无生产默认变更。

## 事前验收与选择规则

两新空目录构建；C++无噪声CA/不规则时间/大位置平移/缺测外推/初始化重置/非法与秩不足反例，原3005帧base重建身份及姿态逐字段同一。原40开发episode未在本模块重新筛选或使用；本次只用已登记五development源，全部601tick/失效/拒绝保留。每配置导出完整31列21点均值，不取合法片段覆盖失败。独立NumPy QR/最小二乘从原接纳raw位置重建新p/v/a，原21点全部核验，原q/w/alpha和身份/invalid必须保持。独立解析GT只用于开发误差评价，不进入C++拟合。

比较原模型与唯一新模型，按原supported集合保存每运动/每τ四通道误差RMSE/mean/P95/P99/max和所有逐点误差、更新/预测/完整导出耗时及全部FAIL。事前候选接受规则：新模型的全五源supported τ=.05位置max、τ=1位置max均不高于原模型，且至少一个严格降低；原支持/失效集合必须相同、姿态/角速误差不变。若不满足，记录DEVELOPMENT_CANDIDATE_REJECTED，不部署、不启动calibration/test、不改标准。这只是开发选择门；即使满足仍须独立新cal/test与完整controller/非对齐/上游/公平contact验收，GOAL保持ACTIVE。

保存精确命令/环境/配置/退出码/日志/所有SHA；封存并实际恢复后作独立数学，相关原估计器/stream回归及三包要求。当前非对齐源消费还需要独立新增时间/轨迹合同，原age0/N+1/1s门不可在此更改。
