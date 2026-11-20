# 观测任务的入口信息质量策略

2026-11-09，编码前登记。只改变 ROS-free observed 协调策略；不修改 Source数学、
共享Window/OwnerSM、NMPC、接触/驻留物理或原任务初态/seed/观测与丢帧模型。
当前数学对照和原API流水线只是模块证据，尚非完整降落或50ms资格。

## 目的与证据边界

仅用原42的必要几何下界会在24s信息集勉强“不排除”，但原真实.55候选仍因收紧
后42项矛盾被拒绝。因此把是否值得开始有限Window定义为显式信息质量policy。
它只延迟ENTRY或无pending时的软搜索，不是物理no-go、可行性下界、Bound或新证书。
原真实Candidate仍完整求解、验证原39/42/5mm、执行两次确认与owner最终采用门。

已审纯对照使用原actual401保存状态/previous/33参数及24s/32bin、28s/z64两位置锚
信息；不运行Source/reader/LP/NMPC。固定状态24s全20端点被信息或下一帧可达界延迟，
28s仅h=.55满足本policy。rest-at-floor的当前39为负，所选policy不会开启。
这不代表这些synthetic时间点已真实Source验证，更不能调整参数以匹配标签。
原始表和全部数值见构建指南中的封存索引。

## A、S及信息I

ENTRY前当前控制网格为t_k；绝对任务截止仍1030s。

`A(k)`必须来自紧邻k−1 tick的真实Proposed50ms trial：admitted、actual ADOPT成功、
commit成功且height reference达到原TEST_HEIGHT；该ADOPT仍是当前最后一次实际采用。
独立绑定epoch、原sample/hold起止时刻、当前缓存控制及adoption sequence。历史reached、
仅trial bool、H0或其他fallback ADOPT都不能冒作当前A。当前39或本诊断不生成/证明A。

`S(k)`为当次原reader已验证并实际issued的receipt、packet/201dense/21coarse/H1，
原scope/identity/时钟/age/epoch均有效。物理精化需求仅在此前floor确实commit后请求；
Source.step最后bool由这个已有事实给出，默认false不变。ready且请求时才由原冻结
wrapper输出其新块/end，真实qhat/receipt仍由原reader认证。不能凭producer bool注册S。

`C(k)`由原guard准备当前实际COM/实际previous/误差球，再调用原tightening，要求
全部39个当前质量数值有限且非负。它是保守的入口quality条件，不替代A或真实路径资格。

对原20coarse端点T，保持实际previous常值，用原ContactCandidateRollout数值重积分及
联合执行球传播到T。用原已有捕获参考：

q_B=q_D*Rx(pi)，o=R_D(d_des+[0,0,.005])−R_B(r_bc−r_bg)，
p_ref=p_D+o，v_ref=v_D+R_D*v_des+(R_D*omega_D)×o，
omega_B_ref=R_BᵀR_D*omega_D。

参考collective保持previous，不求新QP。将传播执行球与原终点Source四球放在这个
虚拟参考几何，直接复用原tightening42代数。该虚拟点未由held路径到达；输出只能叫
`reference_quality_values`，scope固定`INFORMATION_POLICY_ONLY_NOT_WITNESS`。
原函数内部虽命名terminal_lower，本policy不得把它当实际lower/Bound/可行见证。
`Q(T)`要求valid且每项超过原数值预算`1e-9+2e-12*abs(value)`；不增加经验阈值。

`V(T)`以原actualprevious真正持有.05s后的模块状态和原Source终点，调用原public
screen/screen_vertical检查剩余N−1步；只要求未被原有效必要界确认排除。N=1没有
第二帧后的正控制区间，不能开启本流水线。UNKNOWN不伪作数学排除。
`B(T)`沿原完整尾段`T+1<=1030`；不缩短驻留/接触尾段或顺延30s。

`I(k)=C(k) AND exists T: S覆盖T AND B(T) AND Q(T) AND V(T)`。
首个A∧S∧I为真的tick必须ENTRY；false标`INFORMATION_DEFERRED`，继续原当次fresh
Proposed .5参考hold或原H0未资格路径，不冻结/重置进入后原.5WAIT/.8RECOVER/2confirm。
原NLP四tol1e-8、Source HPIPM四tol1e-9及原global gap1e-9均不变，不能混称。

## 机会顺序、真实pending和交接

20个原offer始终完整记账。无真实pending时，C/Q/V/B只是policy eligibility；分别记录
信息延迟、原必要screen排除和尾预算原因，不能把信息false叫物理no-go。
原longest与原20池offset先形成完整循环顺序，再取eligible子序列；把其第一项映射
到filtered sorted池的等价rotation offset交给原Window。max2不变，游标仍按最后
真实attempt在原20池的位置更新。所有原/有效offset、20offers/mask及顺序均落盘。

已经真实Bound的pending与COMMIT不再受C/Q/V质量mask影响，仍须fresh Source、
actual state/previous由原Candidate完整重算；不能因Q变化跳过pending、清确认或
直接SAFE_ABORT。B(T)和原硬Source/clock/deadline/physical门始终适用。

首真实WAIT/Bound后，按[已审流水线](OBSERVED_WINDOW_HANDOVER_PIPELINE.md)用原API
请求交接、本地受理和下一20Hz tick独立rates反馈；期间actualprevious持有明确标
`UNQUALIFIED_HANDOVER_HOLD`，不借首Bound另一u路径或旧Proposed证明。
第二fresh Bound/COMMIT且原owner资格通过后才实际采用terminal u0。
真实pending机会消失或Candidate soft noBound时用原public abort，明确
`SAFE_ABORT_NOT_RECOVERY`；不是由质量mask变化触发，也不宣称恢复。
H0/坏Source等原hard failure仍原RECOVER；不增加共享接口或第二恢复时钟。

## 独立审计与验收

事件提供current39、参考42、传播执行球/held state、Source身份、原screen、tail、
每offer的policy_applied/reason，以及A的实际cache/commit锚、原/有效搜索顺序。
独立audit必须从原已验证receipt、实际state/previous/33物理、原ADOPT/commit链重算，
不trust producer bool。核首个满足条件的ENTRY、无伪锚/越界延期、quality不清真实
pending、原firstBound→受理→onecycle反馈→secondBound→实际ADOPT与失败停止。
不能将Quality结果当完整功能或严格时序证明。

实施先RED再GREEN：纯数值固定24/28与rest、current39边界、缺/坏Source、假/过期A、
mask/20池offset/pending保留、T=1029与越界尾、false继续fresh hold、Source精化需求
因果、early handover及软SAFE_ABORT。原独立物理/NMPC/dwell计算不改。
完成小测试/构建后仍须新版本真实Source前缀、完整功能独立PASS、同版严格时序与视频。

## 原下一帧缓存创建时间门（2026-11-09，编码前补充）

本补充仅增加入口和无真实pending软搜索的必要质量条件，不修改原owner的0.10s上限、比较容差、实际缓存时刻或任何采用行为。令c为当前最后真实ADOPT的cache_time，t_next为原loop已经计算的下一网格end=`1000.+.05*(cycle+1)`，g为与owner构造共用同一`ownership_test::synthetic_limits()`值的`max_command_timestamp_gap_s`。采用原binary64减法，要求三值有限、c>0、g>0、t_next>c且`t_next-c<=g`；不把数学上的两格0.1替换真实wire时差。

例：实际grid391的下一时刻1019.6减旧缓存1019.5为0.10000000000002274，grid552为0.10000000000013642，均会被原owner拒绝；grid560为0.09999999999990905。该判断不含tick特判。原nextscreen没有缓存创建时间输入，不能代替此门。传入原end而非now+.05，保持原网格两种算术表达的差异，不重标Source、cache或command创建时刻。

令K(k)为上述标量门，则I改为`K(k) AND C(k) AND exists T:S覆盖T AND B(T) AND Q(T) AND V(T)`。所有当前39、参考42、执行球和20offer照常计算并保留，只有soft eligibility再与K相交。K=false时标`TIME_CONTRACT_DEFERRED`（不是物理no-go或Bound），继续原fresh Proposed/未资格H0行为。已有真实pending与COMMIT照旧绕过所有quality mask，包括K；不得因K变化清pending、跳过真实Candidate或新增SAFE_ABORT。原owner最终门仍真实执行。

ENTRY_INFORMATION新增`cache_creation_pair`：`actual_cache_time_s`、`next_model_time_s`、`maximum_creation_gap_s`、`creation_gap_s`、`valid`。非有限诊断标量写null，valid为false。独立audit必须从此前最后一次真实ADOPT取c，以原time_origin和tick重算下一网格，用原冻结owner配置的g精确重算gap和bool；不得用1e-10数值close容差吞掉这次真实超过0.1的ulp差。该元数据只记录原门，无actor API或事件序号变化。

本次Source与reader数学组件保持冻结；生成器缓存接线只先保存可审patch，由Root与独立H1 continuation改动统一整合。当前头文件和纯GTest可先变更；不启动Source、NMPC、plant或新任务。
