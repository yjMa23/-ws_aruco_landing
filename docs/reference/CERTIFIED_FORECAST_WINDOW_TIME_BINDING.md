# 认证预测的首次确认 exact Tc 合同

这是 `CERTIFIED_FORECAST_CONTINUITY.md` 的编码前补充。选择保留原 Window 的精确 Tc 合同，
不实现 Window endpoint/pending/截尾的通用别名。原 nominal consumer 已封组件不再扩展。

原 Window 三处精确比较已经有限 C++ RED 确认会拒绝跨 Source 的1ULP别名；其修改还会改变
PLAN.offered_times、SEARCH_ACCOUNTING、当前 Source 的P审计及 fixedT 成员关系。该较大方案
不采用，初版提案和三项原分支 RED 保留，仅作为选择依据，不是已实现能力。

## 唯一新增的必要条件

只限制 FIRST ENTRY / 没有真实 pending 的机会质量筛选。当前 Source 必须仍是真正 fresh
且经原 reader 验证；held/pinned certificate 不得冒充当前信息。设原 case 时钟基准B、
当前 Source tick k，原20Hz模型步长dt=.05，当前 coarse offer index n∈1..20：

    O = fl(B + fl(dt*k)),
    next = fl(B + fl(dt*(k+1))),
    T = fl(O + tau[n]),
    T_next = fl(next + tau[n-1]),
    T_actual = fl(B + fl(dt*(k+n))),
    first_confirmation_clock_pair = n>1 && finite(T,T_next,T_actual)
                                    && T==T_next && T==T_actual.

所有比较为原 binary64 逐位标量相等，不用 epsilon、反推tick、重写 Tc 或时钟重标。
`tau` 保持当前经认证完整21节点的原数组；它已绑定原 j/200/coarse index。
`next` 必须取原 caller 的真实 `end` / next_model_time_s，并与上述 grid 表达精确核同；
不得改算 `now+.05` 来掩盖不同求值结果。

把已有 `EntryCacheTiming` 追加第4个
`optional<ContactObservedClockGrid> observed_clock_grid`。原3标量初始化仍合法；默认null
保留隔离 legacy 信息组件的原策略，不授新的时钟pair资格。生产当前新policy caller明确
传入同case真实 `{base_time_s,source_tick,current_tick}`，两tick值必须相等，且 packet
sequence=source_tick+1、origin / trajectory source/evaluation / actual now 与同一原网格一致。
各整数有限域与原 grid helper 一致；next_model_time_s 也必须等原下一模型tick。
新准入标记及独立审计强制该生产profile存在并从真实frame/case重构，不能用null降级。

每offer日志保留原N/T/h，并显式记录T_next、T_actual和first_confirmation_clock_pair。
有显式生产metadata时 policy_eligible 在全部原条件后再合取该必要门；metadata非法则拒绝，
不能走legacy分支。无metadata的legacy报告不得宣称已证明新pair。真实 pending / COMMIT
仍只按原约定绕过软quality，原tail预算始终生效，不修改 `entry_policy_search`。

## 这不证明未来 Source 或可达性

next origin 仅是已知模型时钟代数，不是假定下一帧可见、Source成功或第二Bound。下一帧
必须实际产生另一个fresh且独立验证的 Source，并通过原第二次Bound及所有门，否则不能
采用首个 terminal control。不能用同一个旧源、未来状态或Ground Truth代替第二确认。

三者相等时，若真正的第二Source/Bound成功，两次机会具有同一原canonical Tc；原Window
pending精确查找、同Tc确认和时间截尾无需修改。实际首ADOPT后按原连续性理论pin第二证书，
其origin和canonical Tc全COMMIT不变。actual当前起点的1ULP问题仍由已封nominal consumer
的原逻辑grid/Iclock及guard time-error处理；这不放宽 fixedT 必须为原offered/canonical
标量的生产合同。独立full reader仍须验证上述精确成员关系。

## 有限证据与原门

旧header eligible表达式逐字编译的纯布尔测试隔离遗漏门：tick100/N12 的原creation gap
仍<=.1，但T与T_next不同；另有两Source canonical相等但与global target不同的情况。
这些测试不声称quality布尔为真实Source证明或实际Bound可行。已知560/N11的三个标量均为
1028.55，仍被保留。完整有限时钟统计另存build证据，不作为未来成功承诺。

Window源码、delayed prefix/offset1、原 Source完整P/query/LP、Source.a/数学reader、
所有原20机会值和独立物理算法不改。原100iterations、Source四1e-9/global1e-9、NMPC四1e-8、
39/42、5mm、contact/capture/连续1s dwell、30s场景/seed/丢帧、owner .10/.12、strict50ms均不变。
