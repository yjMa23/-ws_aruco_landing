# 同请求终端候选绑定与必要可达性

编码前冻结：2026-10-11。范围 OFFLINE_KNOWN_SYNTHETIC，ideal held thrust/body-rate，COM/NED 与 deck-up/FRD，绝对合成时钟 s、N/m/rad。不接 ROS/PX4/GT；预测均为显式解析合成输入，不是在线未来真值。

## 输入、输出、数据所有权

ContactTerminalCandidate 单线程实例独占 ContactPredictionGuard 和原 TerminalNmpcSolver。evaluate 深复制 solve request、dense packet、当前 ContactPredictionUse、dense points、两个统一 held-control 误差球和 terminal interval begin。原 solver validate_request 及全部门不变。类没有接受外部 result/candidate/coverage 的接口，真实 solve 仅处理自己的该 request。原 raw/attempt/KKT/耗时保留为 diagnostics，但 diagnostics 始终删除 candidate；仅原实际 VALIDATED_CANDIDATE/raw0 且同 N/T、完整 rollout path+terminal 正余量时保存私有 witness。失败清 witness 和 solver history，不产生任何 command 或 plant advance。

witness 深保存同 request/result/packet/generation、完整 rollout、T 和首 previous。只读 view 需要全部当前 epoch/generation/source sequence/request sequence/T、当前 x0/previous 及 now==request_time 完全一致；任何不匹配销毁 witness并reset solver。新 evaluate 无条件撤销旧 witness；reset 同 epoch 也递增 generation。不能伪造一个 public bool 令其它结果晋升。本模块保存的 artifact SHA 是追溯标签，不能证明发布者身份或真实资格。

离线数值求解冻结物理时钟；整个 evaluate 的 steady-clock wall time（输入校验、solver、rollout、绑定）必须≤原 1s offline development 门。view 在物理时钟推进任何量后即失效，禁止把旧完整计划当延迟采用命令。它没有在线延迟模型/执行/所有权资格，不是50ms WCET证据；下一任务在当前反馈重新请求/重积分再由四态任务控制采用。

## 严格来源及几何绑定

仅 canonical local_ned packet / synthetic clock。packet epoch与request expected_epoch一致，source_sequence与packet sequence一致；request_sequence为独立请求身份且严格递增，artifact_id==trajectory.provenance，origin==trajectory.source_time。当前 initial x0/previous/parameters/evidence 与 request 数值完全一致，initial now/anchor/单点区间==request_time；generation 必须为实例当前值。只支持 zero desired contact p/v（现 frozen 场景）；非零 references 拒绝，不悄悄丢目标。packet 可含时间支持前后缀，但 dense points 必须覆盖 t0 至 fixed T。

每个有效原 solver 节点都必须在 dense points 中有绝对时间完全一致的节点，packet origin+relative_time==wire time；起点 wire time==request_time，终点 wire time==fixed T（fixed T 必须显式给出）。coarse p/v 与 raw canonical packet 完全相等，q 只允许精确相同或精确反号，NED angular mean 必须精确等于 R(q)*原 deck angular mean。不以 epsilon 接受不匹配，不插值补节点。全部对应点先经原 guard.prepare，原 age/H/epoch/generation/clock/球/运动界门不改。细节点由原 rollout 的独立完整 coverage 检查；未来误差、whole interval 运动界仍属外部显式已知合成契约，不能伪装为真实校准。

controls 和 hold endpoints 只从实际 validated candidate 和原 trajectory wire times 构造；不读取未来 actual state，也不从 coarse z reset 新 mean。两个非负有限物理控制球统一作用于各 hold，实际 entry 球保留；完整 refined grid 与 terminal interval 仍交给已验 rollout。通过原 candidate validator 再次检查同 request 的状态/历史/dynamics/KKT/cost，原各门不放宽。

## 必要可达性推导（通过不代表可行）

终端任一支持足在甲板坐标满足 |x|≤L、|y|≤W、0≤gap≤0.01m。a_i=foot_i-r_BG，所以任一 admissible capture 的 COM 与实际 deck origin 距离≤C=sqrt(L²+W²+0.01²)+max_i||a_i||。冻结 thrust box 为 [0,30]N，ideal 模型在任意姿态的加速度范数≤A=g+30/m；不拿某个 candidate 的较小加速度或外部未知 control-authority bool 排除所有其它控制。

τ=T-t0；guard 在 terminal 时间集合提供 δ=time_error_s、deck mean d、position ball r_D 与 VD。初始 UAV p/v 球为 r_p/r_v。任意允许接触时刻（terminal interval 在最后hold内，时间/phase全由旧 guard 覆盖）相对 nominal drift b=p0+v0τ 的可达球半径为

R=r_p+r_v(τ+δ)+||v0||δ + A(τ+δ)²/2 + C + r_D + VD δ.

由积分三角不等式，若 ||d-b||>R 则不存在任何满足 frozen thrust/capture 的轨迹；否则仅“不被这个必要条件排除”。不声称控制可达集合精确、足够条件或安全概率。只以全部 robust coverage 正余量晋升 witness，增大球不能将 coverage 不通过改成可消费 witness。

binary64/FE_TONEAREST，正项 add/mul/div/norm/sqrt outward；drift 距离用 long-double，再向下转 double；分离下界再扣原形式 1e-9+2e-12|distance| 固定数值预算。只在下界>0时筛掉。拒绝 nonfinite/overflow/FAST_MATH/非法 rounding。Decimal90位独立检查球半径不得低于精确 binary64 输入的上述式；独立解析积分 check 不能被球错筛。此预算没有形式化 libm/ODE 全域资格。hard 30N/0.01m 与原模型交叉测试锁定，不改原约束。

## 验收及失效

先理论/构建/SHA冻结，再实际编译。新 GTest：五可行场景和原 infeasible、source/request/N/T/state/previous/physics/reference/source-field/point-time mismatch、H0/clock/stale/reset/sequence、首命令 slew/物理时间推进失效、失败清history/candidate、大小球单调、rolling T拒绝、细网格失败。六场景及小/大球必须由真实 solver 调用产生，不接受只读 old result 冒充新 solve。

独立 Decimal/NumPy reachable/unreachable、每channel误差球及时间半径扩张、支持点/推力边界和解析 held motion；源/结果/witness JSON 保存精确对应。新四个数学回归及原 solver/固定 ROLLPITCH、冻结 HEAVE、warm/cold/reset/history 相关门和安全包级回归。保存真实 argv/env/exit/log/JSON/XML/SHA，失败保留。十个历史 RUN、默认 config、qualified库、基线、索引与范围外dirty不变。各误差预算及 solver/coverage 门预注册不调参。

尚未实现窗口排序/迟滞/WAIT-COMMIT-RECOVER-ABORT/恢复控制或完整新离线任务；不以此 module 代替最终交付。runtime/formal qualification 永远 false，H_runtime=0；SITL/动态下降/contact/采集/实机禁令保持。

## 验证补充：首次失败输入保持（变更前冻结）

first_suite实际exit8，新18例15 PASS/3 FAIL，独立参考因前置失败NOT_RUN。旧日志/首次源码/完整cases原样保留。首次source fixture擅用一组过宽 envelope：deck [40,20,3,4]、UAV [40,35,3,4]，原ROLL nominal raw0/VALIDATED但robust coverage不通过；初始“五场景必bind”的假设不成立。新core没有阈值错误证据，不能减旧阈值或宣称该输入已PASS。

另建立可独立验证的合成protocol：五scene mean及原solver request/control unchanged，deck [5,2,3,1]、UAV [5,20,3,4]沿上一rollout资格的数值界，infeasible VD40保持。新增负回归重新运行首次ROLL [40,20,3,4]/[40,35,3,4]及q反号，必须继续coverage拒绝。新positive记录与原拒绝身份分开，不把输入变更当修复原失败。独立参考须检查解析synthetic config的全时段deck V/A/W/B解析上界；UAV按真实held controls+初始误差球解析ZOH及全区间推力方向/rate球上界检查V/A/W，不仅读bool；若界不足或新五scene仍不通过，保留失败继续实现，不缩球/重调门。

足端边界测试把 foot_z-rBG_z=.197m错写成.20m，导致原0.01m门的测试位置错3mm；更正由真实geometry计算pG，原0.01门不改。所有首次failure证据保留，源码修正仅测试geometry定位和新增分开的协议；新源码需fresh build/cases。

## 当前反馈集合绑定补充（实现前）

view 的当前反馈不仅含均值与request/source tuple，还必须含当前initial state球、实际previous控制球、physical/whole运动界、clock/contact时间球和held控制误差策略；否则均值相同但误差增大可以复用旧窄球witness。新增先行复现测试在原API上实际运行，再以整个ContactPredictionUse和两个held球作为消费上下文，全部逐值精确匹配私有snapshot，不放宽任何门。原完成19例和参考记录保留，修正后fresh目录全验。

## 同一预测多候选请求（实现前冻结）

窗口候选必须复用同一已接受预测，不能为每个T伪造一条新的prediction sequence。实例允许与私有cache完整逐值相同的packet复用（所有metadata/points/channel/误差/whole界均精确匹配），只跳过重复ingest，guard.prepare每次仍验now/H/age。任何同seq内容变化走原ingest严格拒绝并清cache，不信artifact hash一个标签。新packet仍用原单调ingest；旧seq/source回退不能复用，clock latch/reset原语义保持。request_sequence独立严格递增，view显式包含request_sequence；新evaluate撤销上一个witness，不能把同source旧request/T结果配给新请求。reset清request计数和私有packet，generation递增。新增实际solve的same-source双request正例及同seq payload mutation、source回退/旧request view拒绝；精确门不变。

多候选实际验收补充：same-source第二请求固定T取原source的0.95s节点，source完整201点不变，消费网格取其191点前缀；首请求T=1s。独立审计须按各N核对控制/终端/path与全source身份。同source双请求不能只以同T重复算替代不同T机会验证。新增输入失败须原样保留，不改1s/0.95s或原验收门救援。
