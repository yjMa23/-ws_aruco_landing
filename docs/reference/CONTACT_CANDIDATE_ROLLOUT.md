# 前瞻候选控制rollout与误差球传播

日期2026-10-11，编码前冻结。dataflow：validated NMPC result的原held controls → 显式独立dense prediction packet/guard → 重积分及初始/控制球传播 → 已验ContactApproachCoverage → 完整路径/terminal数值witness → 后续必要reachability/window/four-state。只实现ROS-free known-synthetic开发。原NMPC及失败输入、粗candidate/source/66 H和471 cell拒绝不修改；此处生成新的rollout证据，不声称旧candidate通过。无solver/command/plant/COMMIT、GT在线输入，runtime与formal qualification永远false。

## I/O、时间和坐标契约

ContactCandidateRollout输入同一已ingest guard、initial ContactPredictionUse（now=execution_anchor，point interval零宽；state为当前COM NED/FRD→NED姿态，initial p/v/SO3误差球；previous_control/previous推力/rate球为此前实际控制）、1..20 holds（每hold绝对end/current thrust+FRD body-rate/control球）、按绝对时间严格递增的forecast point_index网格，以及terminal interval_begin（end为最后hold end、anchor为最后forecast point）。源identity及共同clock/contact phase来自initial，各point由guard实际验证；原source H/coverage不得扩大，不能使用跨epoch/reset/source的forecast。

最小实现要求调用方提供dense forecast，禁止算法凭空补预测或读取实际未来轨迹。新offline独立fixture由已存在known-synthetic analytic forecast provider生成，先登记新packet身份/whole motion界/时间契约；原request/z/u/node_times/hash保存。用原request wire边界十等分生成dense source，relative tau=wire_time-origin，mean在该wire时间独立评价解析synthetic预测；original deck/time差记录，只放入误差集合，无更换原request或production输入。源H仍1s，不修旧guard超H拒绝。这是新明确source协议，非原live predictor或calibration。formal calibrated/真实执行资格仍EMPTY/H0。

每forecast相邻区间正时长≤0.01s且仍满足旧coverage≤0.05s；最大256 forecast points、coverage≤255 cells。每hold切换时间必须恰是forecast节点，hold序列连续，前后state相同、左右control分别建cell。网格从initial anchor到最后hold end无空洞，不允许更改/插补给定时间；缺节点/跨hold/相同timestamp/过量/无hold拒绝。terminal begin必须位于最后hold内，end/anchor相同；完整共同phase支持由guard→coverage检验。任意clock drift/独立jitter/PX4 lag未建模。

输出可选完整ContactApproachPlan与原ContactApproachResult，只有完整结构/guard/dynamics/coverage合法才暴露plan。负/未分辨margin不裁剪，合法不可行可留数值plan但不提供执行命令。任何失败无partial plan/cells；无旧缓存、state/history副作用。guard prepare可能latch时钟故障。build不验证真实solver provenance：上游必须消费原VALIDATED_CANDIDATE，失败/null不能组装holds；此要求在history集成显式拒绝并保留原status。后续任务的same-result/source binding仍需独立验收，不以API bool作为真实backend身份。

## 名义积分与联合误差球

复用TerminalNominalModel::rk4_step从实际x0按给定wire时差连续积分完整controls，不从actual未来状态取样，不在coarse solver节点reset，也不换controls。previous在新hold取上一actual held mean/球，首previous取initial actual history。同一hold current/previous及control球恒定，初始state球逐步传播；physical/evidence/UAV whole-motion界整段固定。

模型为ideal held thrust/rate，m>0、g/geometry沿原SYNTHETIC_DEVELOPMENT；actual持有T+deltaT、Omega+deltaOmega，|deltaT|≤rT，||deltaOmega||≤rW。SO3 bi-invariant距离满足theta(s)≤min(pi,theta0+rW*s)。因此对dt内采用：

```
theta1=min(pi, theta0+rW*dt+eta)
a_error=rT/m+(abs(T)+rT)/m*min(2,theta1)
r_v1=r_v0+a_error*dt+eta
r_p1=r_p0+r_v0*dt+a_error*dt²/2+eta
```

初始p/v/姿态球与各hold control球共同覆盖同一unknown initial state/held control draw，不能独立缩回每个coarse节点。a_error积分采用区间最大theta，SO3 chord≤min(2,theta)；m/s²、m/s、m、rad分别对应。body-rate球在每hold取明确rW，previous rate/推力球跟随实际前hold，首entry球绑定。whole UAV/deck运动界不从上述误差推断真实资格，仍交给原point/continuous必要物理检查，overflow及异常input拒绝。

正项add/mul/div向上nextafter，r_p/r_v/r_theta的每步eta=1e-10（m/m/s/rad各数值预算）是沿原独立积分对照级别预注册的开发数值余量，不称形式化global ODE证明。初始球不暗加物理不确定性，zero集仍因eta非零；二阶curve及time误差在旧coverage中再次保守处理，不放宽任何旧margin/mean/H门。FE_TONEAREST、IEEE binary64、无FAST_MATH为必要条件，非法模式拒绝。全局积累预算与独立long-double解析ZOH/NumPy RK4实测对照，formal flag一直false；若独立差超已提供预算则失败，不能增eta救援。

## 验收和范围

先普通GTest：完整1s多hold、constant/changed controls左右极限、seed/previous/source/clock/H0/stale/phase/terminal支持、网格hole/缺switch/容量/非有限输入/overflow、误差球增长与上游初始/控制半径增大不放宽、负值保留/失败无partial、非法round mode。原coverage23/guard25/point12回归。独立NumPy传播公式/逐点mean/完整margin与Decimal正项下界、解析ZOH整体mean误差≤已传播数值预算；joint initial/control draw连续轨迹在所有forecast端点与连续path下界中被支配。逐项abs1e-9+rel2e-12、支配1e-10、旧mean closure1e-10不改；没有正式概率/heldout。

history集成只读原167 requests含165成功candidate及原A-CP/null和INFEASIBLE/零command，零/小/大球下分别产生新prospective plan。保存原文件/controls/z/time SHA和新packet/stream identity；独立审计原KKT/elapsed/动态/history门及新rollout与原coarse节点差，缺candidate绝不输出假命令。原failure/strict时间拒绝另列保留，新可行结果只报告实际测得结果，不预设全部通过。新solve/command/plant=0；同一request多集合/重复target不当独立统计成功率。实际trajectory不作为新输入。

完成后新安全package全部C++回归、构建复现、九个旧证据树/范围外dirty/index保护、README/SYSTEM/NEXT/guide/report同步。后续必须还有reachability/same-T-source validated-witness binding/window/four-state/full新offline链/冻结baseline公平对照；真实PX4/接触/校准/正式采集授权不由该模块解除。
