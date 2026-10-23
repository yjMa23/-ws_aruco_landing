# 稳定基逆复用隔离构建

先读CONTACT_STABLE_BASIS_INVERSE_REUSE和最新Taylor源/静态前缀结果。依赖仍是原C++17/Eigen/GTest/nlohmann_json/OpenSSL及已交付HPIPM/BLASFEO，不新增依赖。当前运行前先冻结本合同SHA、父代码/ELF/输入身份和原Git保护收据。

1. 从 `build/contact_current_state_source_20261019/frozen_source/repo` 复制完整源码/vendor到新RUN/candidate_repo，逐成员核SHA；主工作树C++保持原版本以继续完整数学。只修改candidate中的query_slot和reoptimized_support的逆复用、对应注释和测试，不改producer或其他算法。
2. QuerySlot增加nearest生成标识和只读命中计数。Session仅double路径保存最后成功基逆；当前RHS/方向始终重算，既有全行检查/认证保持。用nearest模式保护，缓存更新分配失败须保持旧配对。
3. 用新RUN/native构建persistent_forest离线模块，HPIPM_PREFIX指candidate_repo/vendor/acados，LD_LIBRARY_PATH显式指其lib；保存实际argv/env/退出码/全日志。运行全部原相关测试和新增边界测试，使用原独立有理顶点/残差读者核所有查询。
4. 用额外193 proof的同194 producer链接candidate库，完整原输入及所有日志保持。先冻结ELF/代码/协议，再逐条只屏蔽原计算时间白名单与已合格前缀比较；物理时间、H_s、数值界、RHS版本、证书与失败不可屏蔽。
5. 前缀完全同一后，再做完整3005当前模式/原默认回归；记录背景数学worker，不能用并行负载比较冒充公平收益。保留第一差异和失败，若无实质收益停止推广；只有完整独立核验、隔离复现/恢复及相关回归通过才考虑同步根实现。主源数学终态后才做其GT，旧结果不随本实验重标。

每个命令通过原run.py封存；所有输出使用新标签、排他创建。实际恢复写出、fsync、逐成员重读核SHA后才能回收自身成功重复副本。文档同步后继续完整离线目标，不stage/commit/push，不开启SITL/在线/实机。
