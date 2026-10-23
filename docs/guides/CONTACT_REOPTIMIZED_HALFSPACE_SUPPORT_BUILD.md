# 对偶基重优化支持构建计划

编码前理论为CONTACT_REOPTIMIZED_HALFSPACE_SUPPORT.md；此文件只记录待实现构建，不能作为已通过结果。新增test/contact_reoptimized_support_offline和独立RUN，不修改已冻结native/cached/连续模块。复用C++17/Eigen3/GTest、cached_basis和原Interval；算子不新增solver依赖，参考值复用已有1680 native记录，不重新生成或修改旧backend。

独立CMake add_subdirectory原cached_basis（它当前也编译旧native，因此仍显式HPIPM_PREFIX/LD_LIBRARY_PATH，不能隐藏传递依赖）；-O2 -fno-fast-math -ffp-contract=off。新代码为有限问题只读持有者、warm面索引、support结果和普通测试，不扩展成通用优化框架。重用原fixtures.json.xz/全部16080q与严格见证；先按SHA从原/冷验证过的journal抽1680参考值/dual并独立字段核对，保存紧凑输入与来源。新输出只存新的稀疏证书/数值诊断/实际耗时，参考原始dual由已交付literal档案索引恢复；不把失败full-dense部分当输入。

步骤与验证：先冻结新理论/构建/所有父输入与数学证明SHA→写C++普通数学/异常/退化/预算测试并回归缓存/原native→冻结源码及固定100替换/1e−9门→全40×201双号顺序单进程→独立整数dyadic/Fraction验证16080证书及1680质量差≤1μm有限门→冷字面恢复源码与紧凑实际输入的新构建/空输出再生→全非时间数值对比、独立读者/相关回归→计时样本/档案actual restore、SYSTEM/NEXT/两README/OPERATIONS/handoff/git diff --check。TMPDIR用新RUN/tmp，PYTHONDONTWRITEBYTECODE=1、OMP/OPENBLAS各1，保留全部命令/退出/log/失败；先查可用磁盘，避免重复密集LP日志。

此方法即使通过仍不是完整source50ms或实际可达窗口；新cal/test必须在完整development门后另冻。未见controller、非对齐、失配、全观测/命令采用/plant/接触和公平实验均不由本算子替代。
