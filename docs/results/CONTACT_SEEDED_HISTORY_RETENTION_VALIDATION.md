# 正gap预留的相邻history保留验收

2026-10-12。编码前合同 `docs/reference/CONTACT_SEEDED_HISTORY_RETENTION.md`；RUN `build/contact_seeded_history_20261012`，新raw/build `/var/tmp/contact_seeded_history_evidence_20261012`。仅known-synthetic ideal thrust/rate离线，real_H=0、joint EMPTY；**新N17原输入候选修复通过，完整共同任务需父任务独立验收，GOAL ACTIVE**。

## 实际根因与最小修复

父任务firstcold原48里五scene的CP N20/N19/N18合法、N17 raw4后安全恢复。实际N17 seed D各脚2.406–2.415mm，终端[D,10−D]mm非空，排除上下gap冲突。N17 actual previous与前N18 validated u0逐值完全相同，seq3→4、同Tc；现策略无条件reset丢失了本可用的合法相邻history。

修复只去 `contact_terminal_candidate.cpp` seeded入口的无条件solver reset，并同步header注释；不增第二flag、不改seed/成本/20端点/4refine/任何门或baseline。仍用原warm_eligible完整核对variant、epoch、physics、Tc、offset、provenance/contract、相邻N/seq/time和actual previous≤原动态门；不合格仍cold。合格donor只来自已实际验证候选，从当前actual x0/previous重新积分，当前seed和所有原inner/outer重新验收；失败clear保持。

## V1负对照、新actual及独立

从上一模块归档core六文件逐字节相同的v1_source新构建，实际使用父任务真实20请求（五scene×N20..17）的state、actual previous、seq、T及完整源；五链各3Bound、N17 raw4，5FAIL原文保留。V1独立20请求JSON逐字节相同、15合法候选、2,850连续cells，max差9.713534230432197e-12，未将失败primal晋升。

一行修复后新空Release同20请求全部raw0/物理Bound且完整binder≤50ms，五N17为18.55–19.14ms，均首真实FIXED_STEP_NOMINAL_RESIZED_SHIFTED_PRIMAL，再一轮同请求validated-primal收紧。初轮5GTest FAIL错误读取末轮warm_start_accepted（末轮是same-request refine）；实际首attempt已经合法shifted。只修测试为首attempt精确标签，新checked目录5/5 GTest PASS，原FAIL不覆写。

Release和checked独立均20同字节请求、20Bound、3,700连续coverage cells、完整generated/effective/outer39/42通过，max差9.713534230432197e-12。独立donor核对五链：N18实际raw0候选存在，actual previous逐值等于donor u0；提交的17个warm controls逐值等于donor u1..；从当前actual x0/previous独立RK4重积分初始z，max差2.542299704089146e-12；全部pi/lam为零，未使用外部或失败primal。独立不调用tested solver/binary或直接推进plant。

相关默认false Full目标及window/owner/guard/coverage/rollout/binder回归在此RUN实际201/201 GTest、12/12 CTest通过。原15/300冷入口数据已在前两归档完整保留，本次单行仅影响显式seed分支中存在合法donor的情况，fresh入口及defaultfalse不变；不把原第一tick数据替换为新反馈，也不拿旧候选结果遮掩完整周期。

命令/配置/环境/退出码/日志SHA、v1六源码身份、父任务20个原request/result SHA、actual/拒绝诊断/真实witness/完整coverage及独立数据均封存。归档与逐member验证见RUN manifest。原firstcold五raw4/1完整周期timeout、此前所有FAIL保留。不stage/commit/push，无SITL/online/contact/formal/hardware，未称Tc接触或着陆成功。
