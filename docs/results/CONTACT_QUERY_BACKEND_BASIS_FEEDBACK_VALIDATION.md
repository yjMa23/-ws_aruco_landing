# 实际后端基反馈核验

2026-10-19，开发组件，H=0。原40矩阵/16080方向、1680参考、物理约束与LP参数均未变。旧包装器5232次后端返回有效，却只尝试缓存数值失败的旧warm顶点。按原matrix0/query1→query19新增回归，原实现实际CTest退出8；修复后从实际后端dual复用既有独立行选择，重新检查当前全行后才缓存。未增加固定seed，旧结果与失败保留。

7个查询模块与父22个C++测试通过。同16080支持逐Fraction认证，883个完整后端及1680原紧致性参考通过，最大宽化0；14402次缓存、1678次重优化、840次后端基prepare，后端调用从5232降为883。单查询mean/P95/P99/max为69.119/683.318/1591.730/2094.895 μs，缓存mean1.911 μs。包含构造、402方向、parse和JSON flush的40批mean/P95/P99/max为35.929/104.923/197.360/252.516 ms，11/40超过50ms，性能门仍FAIL，不能用查询均值代替完整源或系统时限。

原始249成员归档SHA `c79009144bf38ecb40bd0461ade82deac1bad22e91a0a8c603068d54cdfabe29`，20482910B已实际恢复/fsync/重读；隔离源码新构建29 C++、全40/16080与独立读者均exit0，16160条非时间记录和数学字段同一，冷耗时另存。当前工作树随后扩为22槽/prime供持续源使用；本结果使用归档中冻结的18槽版本，不能用新头文件混编重现旧结果。

完整命令、stdout/stderr、退出码、输入、ELF、时钟CSV、冷输出与补充恢复清单见[证据索引](CONTACT_QUERY_BACKEND_BASIS_FEEDBACK_EVIDENCE_INDEX.json)及[重放说明](../guides/CONTACT_QUERY_BACKEND_BASIS_FEEDBACK_REPLAY.md)。不包含持续源、真实窗口、控制采用或plant。源完整开发门、独立新calibration/test/controller、公平接触实验及全仓验收仍未完成，无stage/commit/push。
