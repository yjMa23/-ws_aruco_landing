# 全流缓存失效原因核验

2026-10-19。冻结暖基生产者副本仅增加整数计数，61项耦合C++通过；实际原3005观测流exit0。41782条普通记录在只替换明确的计算耗时字面量后逐字节同一，H_s与longest_ideal_run_s没有被忽略；原暖基流全数学与后置development GT完成后才复用其结论。计数不参与求解，没有改GT边界、面、q、容差或任何物理门。

2183个非初始化ready帧的8100040次调用，逐帧与原calls/cached/backend_calls核对通过：

| 类别 | 次数 |
| --- | ---: |
| 缓存返回 | 6857424 |
| 无旧基 | 1941 |
| 仅旧顶点被新面切掉 | 444090 |
| 仅查询方向使旧基不再对偶数值可行 | 774781 |
| 两者同时发生 | 21804 |

重优化共1242616次，方向单独失效占62.3508%；总19570871次替换、58893次后端，数值停止为34188 zero、1149535 NumericOptimum、58893 Numerical，Budget/Cycle均0。所有3005帧整数记录和初始化组另保存在原始query_diagnostics.jsonl及diagnostic_summary.json，不用前缀或采样外推全流。

新普通流972919个耗时字面量存于无损覆盖层；112812324B完整普通XZ已实际重建/fsync/重读，SHA `1c0dce5b333d441626861062be1bdd6ce90a044b7ef04bf0dbdce99974350576` 后回收可再生成功临时副本。必须同时保留原暖基raw、覆盖层与独立整数流才能恢复本次诊断。插桩成本及新增记录反压不能替代原周期计时；这是原因诊断，不是独立原版source冷资格或实际控制证据。见[证据索引](CONTACT_QUERY_MISS_DIAGNOSTIC_EVIDENCE_INDEX.json)与[理论及构建合同](../reference/CONTACT_QUERY_MISS_DIAGNOSTIC.md)。
