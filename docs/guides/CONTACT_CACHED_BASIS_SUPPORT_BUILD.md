# 缓存基支持证书构建与核验

先读CONTACT_CACHED_BASIS_SUPPORT.md。仅新增test/contact_cached_basis_offline与独立RUN，保留旧native_support实现。依赖既有C++17/GCC/CMake/GTest/Eigen3，以及native_support固定HPIPM/BLASFEO前缀，不新增/升级库；版本/路径/环境沿CONTACT_NATIVE_HALFSPACE_RUNTIME_ENV.md。CMake通过HPIPM_PREFIX显式配置，不暗中扫描缓存。缓存本体只依赖Eigen/原Interval，比较driver链接旧LP，测试和导出均-fno-fast-math -ffp-contract=off -O2。

数据只取已交付native_support的fixtures.json.xz和fixed280_actual.log、support_realizability的records.json.xz；先核原独立数学PASS和SHA。抽每矩阵6个已验support dual作固定种子；用同一旧future_direction按201×双号生成并保存q，不用GT/profile调方向。源码/输入/依赖在执行前冻结。实现cached_basis.hpp/.cpp、普通GTest、固定文本stdin驱动、Python生成/流式xz记录/独立Fraction读者。driver先逐矩阵prepare，再对201双号顺序缓存+原LP对照，不并行；每条实际输出原始完整dual，Python同步流式压缩/fsync，不把解压/输出漏报为整链成本。原始driver与wrapper阶段计时分列。

先单元与旧native回归，冻结后一次跑全16080；数学独立核完再分析质量/成本。全部参数固定，不因结果增加基数或调阈值。冷重放从字面恢复源码和实际紧凑输入的新构建、空输出开始，核所有非时间字段/报告一致。保留所有失败、命令/退出/log与原样本；最后同步SYSTEM/NEXT/两README/OPERATIONS/handoff并git diff --check。完整全仓build/test仍在最终离线交付门，本算子不冒领。
