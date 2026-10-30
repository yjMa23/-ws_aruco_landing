# strict实际采用时刻回溯的局部修复

本结果仅修复test-only strict接线和独立读者，不是完整功能或实际strict任务。
原账本3/4、原FAIL、deadline、物理/数值/时序门保持；没有运行新完整任务。

## 实际反例与根因

独立审查以真实steady-clock启动原Trace，运行3ms局部probe。旧实现返回
`STRICT_COMMIT_ACCEPTED`，真实gate为1000.000139848，但新cache_time与首个
新控制小步从1000.000112874开始，提前26.974us。原子门之前的两次推进都
消耗墙钟，不能据此假定最后检查时物理cursor已经等于真实采用时刻。

原始日志、源码快照、probe、构建与逐步物理记录均保留于
`build/contact_observed_static_20261028/source_numerical_recovery_20261030/renewal_20261030_134951/final_independent_review_001/`，
精确反例为`commit_cursor_counterexample.json`，提前量
`2.6973999979418295e-05s`。未增加lag容差，也未将此误归为模型失败。

## 最窄修复与适用边界

原deadline、身份、执行球、控制box/slew检查后，若物理cursor仍早于最终
真实gate，而当前实现没有该墙钟点的状态包含证明，则返回
`STRICT_ADOPTION_STATE_UNPROVEN_AT_WALL`。cache、old与adoption保持，继续按
实际旧控制积分；不投影候选、不伪造同刻状态、不置Trace物理failure。

独立读者对accepted记录要求精确
`adoption.time == actual.time == gate_wall_time`。对上述拒绝原因检查严格
cursor lag与原cache身份，保留拒绝期间的实际物理推进和全部耗时。

当前调度通常不能证明该墙钟点的状态，因此可能没有合法采用。局部修复
仅防止错误授予采用资格，不能声称已解决strict可采用性或实时性能。未来
若要采用带lag的结果，须另有实际采用点包含与控制事件顺序证明，不能靠
重复推进或回填时间戳实现。本次没有增加该机制。

## 已执行验证

- 新C++回归先在旧实现真实失败；旧回溯记录与伪造无lag拒绝的两个reader
  反例也先真实失败。全部RED保留，未覆盖旧记录。
- 修复后strict局部8/8 GTest通过，原XML/log/实际ELF SHA与源码身份见
  `green_cpp_process.json`；不把该局部测试称为完整strict。
- strict读者34项与admission23项，共57项通过，真实退出0，见
  `green_python_affected_process.json`及实际日志。先前全组测试中遗漏同步
  测试名称的失败日志保留；修复后仅重跑受影响组。
- 完整入口仅重建成功，未执行。`integrated_build_004/build_process.json`
  记录12.681s构建，ELF SHA
  `dd365b7bbe146a50c3754d314995b670fbacf804c65984ba00fe4463e6cde008`。

完整原轨迹连续证明、资源与剩余时间预检、最终版本准入仍在先。功能PASS
之后才能使用同一冻结控制与数值版本执行唯一实际strict；完成与实时PASS
必须分别报告，`full_offline_goal_pass`保持false。
