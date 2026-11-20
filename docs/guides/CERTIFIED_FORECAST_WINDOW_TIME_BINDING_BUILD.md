# 首次确认 exact Tc 构建说明

理论：[首次确认 exact Tc 合同](../reference/CERTIFIED_FORECAST_WINDOW_TIME_BINDING.md)。

1. 原 Window alias 三项源码抽取 RED / 两份初稿保留。实际 Window 源码及测试不修改；
   对before快照逐SHA核同。已封 nominal consumer 组件不再扩展。
2. 在 `entry_information.hpp` 为 `EntryCacheTiming` 追加默认null的
   `optional<ContactObservedClockGrid> observed_clock_grid`。原三标量aggregate与legacy策略
   保留。当前生产caller只追加真实同case base/tick元数据，不反推或猜测。
3. 有metadata时核fresh当前Source身份、origin/now、source/current tick相等、sequence，
   以及 next_model_time_s 恰为原全局下一tick。非法metadata使新policy不可用，不降级。
4. 每offer按理论原求值顺序计算T_next及T_actual，记录first_confirmation_clock_pair。
   只给无真实pending的FIRST信息质量添加三者exact必要条件；原quality / physical / cache /
   tail条件保留，pending/COMMIT原quality-bypass不变。
5. 独立P审计从当前真实frame、同case时钟及原21节点重算metadata、两个时间与新合取；
   新生产profile缺失或篡改必须fail closed。原PLAN/SEARCH/current-source20offers及
   full reader的fixedT精确canonical/offered成员关系不动。
6. 先编译旧header逐字eligible谓词的有限RED，分别复现current!=next及current==next但
   不等global的遗漏。其余布尔是隔离unit输入，不叫实际Source/Bound证据。新实现GREEN
   包括560/N11保留、正负ULP、非法/缺失生产metadata、legacy三参数兼容、pending绕过软门。
7. 仅有限纯C++/Python时钟及单元测试，C++17、FE_TONEAREST、no-fast-math/no-FMA。
   不调用Source、SourceVerifier、NLP、Window或plant/full。完整受影响tests、实际ELF与
   独立review由root统一执行；之后仍须原完整Source/full/strict各项准入与物理合取。

证据目录：`build/contact_observed_static_20261028/endpoint_recovery_20261107/`
`certified_forecast_continuity_20261109/window_alias`。不覆写旧证据或原已封组件。
必要离线修复和重试已授权，本说明不增加批准门。
