# 观测预测上的接触前路径验证与实际执行

日期：2026-10-14，编码前合同。仅独立 development 数据的 test-only proposed 接近；不是终端 COMMIT、接触、着陆或真实概率资格。冻结三基线及旧 FAIL 不改。

## 问题、输入和假设

用已登记 c70 development proof 的 Source::Frame、实际 UAV 对齐里程计、实际旧控制缓存、原33物理参数生成 proposed 接近请求。观测采用原五 development 身份、config2、bounded-uniform noise、20Hz/30s 和完整原 dropout。控制路径不读取 scene/GT/未来实际状态；scene 仅在独立执行器选择原 deck 评价模型。初始 COM=(.04,-.025,-5)m、roll=.005/pitch=-.007rad，初始缓存 T=14.715N、率0，不在首个合格预测时重置实际状态。

复用 FrozenBaselineBridge 的原 Rule 水平 primitive、RelativeDescentController 的原分段下降/.5m TestHeight、NativePositionRateAdapter。proposed 的下降允许条件是当前 Source 连续资格和本次完整路径资格，不复用冻结 reactive 窗口的接触机会判断；这不改原39/42、安全集、可信时域和三基线行为。接近不产生终端窗口或 COMMIT。下降/native 的试算副本只在采用后更新。原水平 primitive 更新请求历史，实际 current_target 仅在采用后更新。

缓存控制是 ideal body-rate/collective-thrust ZOH，真实 PX4/执行残差资格仍 false。当前 UAV 四球均 .0001，控制球 rT=.001N、rw=.0001rad/s，上一控制球同值。原 motion envelope UAV=(5,20,3,4)、deck=(2,5,3,1)；保留原51.998mm预测位置 floor、age0/H≤1。任何 Source H0/invalid 不能重新打时间戳、改 known 标签或用 GT 构造 forecast。

## 投影与路径合同

原 native 请求不改写，另生成 proposed 控制。对各分量 u=(T,wx,wy,wz)，原绝对下/上界 l=(0,-1.5,-1.5,-1.5)、h=(30,1.5,1.5,1.5)，增量 d=(3,.15,.15,.15)，当前球 r=(.001,.0001,.0001,.0001)、旧球 rp=r。投影到交集：

```
L=max(l+r+eps, previous-d+r+rp+eps)
U=min(h-r-eps, previous+d-r-rp-eps)
u=clamp(native,L,U), eps=1e-6*(30,1.5,1.5,1.5)
```

eps 是保留正余量，绝不放宽原门。非法输入、旧控制越界或空交集拒绝。投影本身不证明路径可行。

每次 fresh source 原 guard 实际 ingest，generation/epoch/sequence/now 固定。构造同一个投影控制的完整1s/201原 dense 节点 rollout，传播原 UAV 球并用 ContactApproachCoverage 验全200 cells的39连续下界及42终端下界。完整失败保留。若合法但部分 cell 不可行，仅选择从当前开始、原 .05s 整 hold 边界结束的最大连续可行前缀，重新调用原 Coverage 验前缀；少于 .05s 则没有新控制。选择的是明确较短计划，不把原完整失败改为 PASS，不删除源点。terminal_feasible 不用于接近采用，也不被叫捕获成功。

唯一独立执行器在采用前检查完整控制 API≤50ms、同旧缓存和当前状态；写事件后才推进原 plant。缓存持有 immutable source origin、原整段 plan/control/误差/采用身份。后续 H0/拒绝期间不 ingest 为 fresh，不造新命令，只沿原 hold 消费未到期原 cells；当前 actual state 必须落在原传播执行球内，控制/old cache 身份保持。不对跨新 hold 的 slew 重新分配预算。

首个资格前只执行初始缓存，最长复用原2s视觉长失效预算，明确标为未资格 bootstrap；这段不称鲁棒安全接近。首次资格后无有效前缀/cache、超时或状态管外均 ABORT，结束实际任务；不推进失败区间，不延长 H/30s。长2.35s dropout 预期可能有限中止，这不是数据替换或着陆成功。

## 输出与验收

保存所有 native 请求/投影、input90、source身份、完整200cell结果及前缀、状态/控制缓存与每 .005s actual RK4/独立exact/GT评价39/42、结束原因、每个含结束 tick 的控制时间。独立 Python 从封存源重建全部 rollout、传播球、连续下界、前缀选择及命令采用身份；逐步 exact-ZOH 和原 point 评价重算实际轨迹，原1e-10积分对照、1e-9+2e-12逐项 margin 门不改。GT 只进独立评价。

投影至少测原越界 native、旧控制非法/NaN、绝对/增量球保留、非放宽及相同输入；原 Source/旧证据不写。实际五 development 任务必须跑且失败完整交付；本合同没有要求把失败变成功。实际 PASS 指数据完整性/采用合同，不是全部任务到达 .5m。相关 baseline/native/coverage 回归、源码/依赖/命令/退出/log/SHA、持久封存实际恢复与文档同步才可完成这个模块。全链、连续恢复、独立 controller test、公平终端比较仍未验收，GOAL ACTIVE。
