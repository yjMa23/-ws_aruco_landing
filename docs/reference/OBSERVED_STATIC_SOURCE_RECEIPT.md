# 观测驱动 STATIC 确定性来源凭证

2026-10-29，验证器编码前冻结。范围仅为本次 test-only、原 STATIC、同刻 exact-odometry 仿真传感器域。复用原 retained-halfspace / persistent Axis / global-position-publication 数学；不调整噪声、先验、支持算法、原数值门或物理门，不借旧193数据或统计校准身份。

## 消费前必须证明的内容

验证输入是本次逐帧传感器记录、`source.cpj`、当前完整P输入及owner/axis证明日志、完整200cell出版结果。哈希只绑定文件，不能替代下述数学检查；`ready`、`complete`、`H_s`、`source_registered`均不单独授予资格。

1. 从tick0开始的原20Hz序列、原seed与丢失规则、图像采样时刻及body-origin估计连续绑定。六轴实际观测是当次plant生成的传感器结果；其保守误差定义不改变。`q=relative+body-b0-v0(t-t0)`与原strip时基相同。回NED位置加`b0+v0(t-t0)`、速度加`v0`；exact odometry只消除观测坐标的机体运动，不增加真实里程计资格。若无法证明新锚仍在原漂移先验内，拒绝。
2. 每轴每代bootstrap的完整原频域树、所有严格剪枝、原先验/观测半空间、cap与乘积面的证明先核。之后逐事件核非负支持证书、全部原行/box残差、cap收缩、连续RHS版本、观测追加及严格phase排除；没有凭证的叶消失或收缩拒绝。复用`verify_forest`与`verify_stream`独立数学函数，不能用旧bootstrap的SHA替代本次树。
3. 当前输入P逐模型绑定上述上下文、samples、observed、generation、leaf和revision；按当次实际人口生成计数，不保留旧275/1088等常量。逐轴复用`verify_position.axis_audit`验证四个位置方向、全部原成员、严格数值门、非负full-P支持与实际系数提案；缺组或失败没有可消费结果。
4. 复用`verify_position.check_snapshot`核所有200个5ms cell的端点凹弦/secant、后续Taylor、物理曲率/jerk、六轴p/v/a区间及原四球。原结果`H_s=0`保留；新凭证另述其经验证的条件覆盖，不把理想5mm连续段当可信时域或实际可达窗口。

## 整区间运动界与共同可信覆盖

令每cell的真实轴p/v/a外包为该cell参考二次曲线及其导数加已验证的`axis_error`。设每轴速度、加速度绝对界分别为`V_i,A_i`（全部外向计算）。NED平移速度/加速度界为前三轴对应平方和的平方根。角度排列为yaw/roll/pitch。沿已有ZXY矩阵导数关系，

`|Omega| <= V_yaw + V_roll + V_pitch`，

`|alpha| <= A_yaw + A_roll + A_pitch + V_yaw*V_roll + V_yaw*V_pitch + V_roll*V_pitch`。

这是三个旋转轴导数的三角不等式，覆盖完整cell；不把mean导数范数当真集合运动界。所有cell取最大形成`ContactMotionEnvelope`。NED到各自deck坐标的角速度误差仍按原guard加`2*sin(theta/2)*|Omega_mean|`项；必要一致性检查也保持。

四球本身在整cell上同时成立；共同可信覆盖仅来自从tau0连续、无缺口、全部四渠道通过的cell并集，且不超过1秒和原绝对任务结束1030秒。H采用向下舍入的安全端点，不新增时间容差。原观测年龄、transport年龄、generation/sequence、请求整个不确定时间区间及实际points覆盖仍由消费guard逐次检查。计算耗时与模型时间分列；诊断零计算时延不能修改严格模式时钟。

NED补回的二进制舍入不能省略：用精确有理数计算`delta_p=strip_p+b0+v0*(origin-t0)-world_p`和`delta_v=strip_v+v0-world_v`，原位置误差在每cell加`delta_p+tau*delta_v`，速度误差加`delta_v`，再复用原snapshot公式。201个节点使用原`verify_continuous.motion`的ZXY矩阵及一、二阶导数；四元数为`Rx(pi) Rz(yaw) Rx(roll) Ry(pitch)`。输出节点的二进制数与80位参考核对在原`2e-10`算术垫内，节点四球取相邻闭cell最大值；该节点表示不替代整cell证明。

## 凭证与拒绝语义

验证器输出`receipt.json`独占创建并fsync，绑定本次输入/日志长度及SHA、验证器身份、原观测时刻和origin、源代际/版本、当前参考、全cell四球、共同coverage、whole-motion界及实际数学核验计数。只有完整链均已核验才可返回`deterministic_source_verified=true`。失败保存最早确切原因并返回false；未验证项不能填true或省略后继续消费。

该凭证仅允许明确test-only adapter检查并消费同一packet。`source_gate_pass`、`qualified_adoption`、`runtime_qualified`和`full_offline_goal_pass`保持false；不等于窗口、控制可达、捕获、触地或驻留通过。生产用途及旧统计用途不变。新的estimated合同必须保持`known_synthetic=false`，不能借旧统计SHA或假age0通过。

## 验证与资源

小范围测试覆盖：缺失/修改P版本、漏leaf/非法剪枝、证书缩界、缺cell/四球缩界、负/非有限运动界、可信H越过覆盖或任务末端、未验证前缀冒充receipt。测试使用小型内存/临时文件，不运行旧193或全场景。首次真实ready包到达后，实际验证本次文件并保留结果；新代码的小测试通过不能冒称真实来源已通过。

所有输出与临时文件沿本轮storage budget，读取失败或空间不足保留前缀并拒绝；不复制完整历史档案、不删除旧证据。

## 固定接口与增量生命周期

`python3 -B verify_source.py --frame-directory <attempt/source/frame_N> --output <frame_N/receipt.json> --runtime-epoch <epoch>` 独占写入当次凭证。runtime epoch逐次与本attempt的`method_3_scene_0_contact_input.json`核对；CPJ的`episode=0`只作为`source_episode_index`，不能替代物理会话epoch。

凭证包含`verified/validated/deterministic_source_verified`、`reason`、`epoch/sequence/observation_time_s/origin_s/axis_generation`、`trusted_horizon_s/coverage_interval_s`、`world_mean_pva`、200个`cells`、201个`forecast`以及`deck_motion`。每个forecast节点为`tau/p/v/a/q_wxyz/omega_ned/alpha_ned/balls`。`artifact_sha256`对最终凭证除该字段本身的排序、紧凑JSON计算，绑定数学结果和证据身份，仍然不是数学证明替代。

runner可先运行`verify_source.py --serve <run_root/tmp/short.sock>`，并设置`CONTACT_OBSERVED_STATIC_RECEIPT_SOCKET`；原CLI即转发给该Unix socket。长驻进程仅保留已逐项数学核验的内存状态，没有磁盘pickle、外部ready布尔或旧SHA资格。首次请求从tick0重放，之后只追加新的连续记录；已封口source文件的inode/长度/修改身份改变、已核harness前缀改变、旧tick重放或任何验证失败均锁止该进程。重启必须重新从原始证据重放。

只读`source_frames.jsonl`中已经flush/fsync的0..N完整行，绑定允许的body输入与原始观测；不读取未封口控制尾、未来`proof_results`或事后物理评价。完整plant轨迹资格仍由另一个独立评价流程负责。SIGTERM只请求停止，当前请求先完成成功或失败凭证封口，再退出；正常退出仅移除本进程IPC socket，保留全部证明日志与凭证。

## 当前持久事务接线与原物理 dual 映射

2026-10-29局部复现确认同一当前P的既有`Axis::support_current`可通过原紧致门，而重新冷构造的事务在该端点失败。此处修复Source遗漏的既有持久事务接口，不把已经记录的点当预付输入；`support_current`仍实际调用原query_slot，可能执行原重优化/HPIPM。HPIPM配置、模型/误差集合、Frame发现顺序及全部原数值门保持。

`global_position_publication::prepare`末尾增加可选`demand_witness::ExistingQuery`，回调下标为本owner按assignment顺序准备的局部模型下标。默认空保持原冷路径；显式回调只能查询Source本次拥有的对应Axis、原leaf、samples/revision/observed和完整当前P，所有检查、实际查询、严格点及输出成本均计入当次source。不能把归档raw、点或旧版本缓存注入回调，当前Axis的原失败锁存保持。

原Model完整P在物理初始行`m0`处包含`2n`个稳定box，后续物理行位于其后；实际持久native dual长度为`physical_rows = Model.rows-2n`。独立保留原signed dual和`initial_rows=m0`/`physical_rows`元数据。只在purifier输入副本中将物理索引`i<m0`映到`i`，其余映到`i+2n`，插入的稳定box权重为零；原raw不改写。冷路径dual长度已等于Model.rows，继续原数值路径。未知形状或`m0>physical_rows`不生成新purified证书；独立读者还须核当前上下文m0/init和实际稳定box行，不能沿用旧193的固定追加156行假设。

测试先验证物理dual映射失败，再实现映射；覆盖默认冷路径、显式当前回调、错误物理行元数据/当前版本拒绝以及raw不变。仅通过这些局部测试不授来源、实时或完整功能资格；实际闭环仍须从本次新轨迹独立验收。
