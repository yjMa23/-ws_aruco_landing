# 支持居中Hermite参考的实现与验证顺序

编码前制定的实施顺序；已执行结果见[验证](../results/CONTACT_SUPPORT_MIDPOINT_HERMITE_VALIDATION.md)及[实际复现与恢复](CONTACT_SUPPORT_MIDPOINT_HERMITE_REPLAY.md)。先读当前原始基源实际报告、其冻结20快照及nominal_cost_samples，确认名义偏差/LP成本；只用原development数据，不读或生成新cal/test/controller集。

复用native_continuous.cpp中的terms[0]与polynomial_range，新增固定单轴3×3参考及中文Doxygen，由六轴分别消费，向外求值0..2阶、分段4..6阶和roll/pitch一阶界。公共构造输入固定3锚p/v/a中心，拒绝非有限，使用原0..1s域；高阶只声称分段界。组合系数保持Interval并使用左端二次基线/右端缺陷，避免端点大常数的依赖膨胀。所有基系数与h精确差定义见理论文档，不另复制一套Hermite实现。

添加普通C++/独立Fraction与80位测试，先旧Envelope200-cell逐值回归，再接persistent_axis/continuous_snapshot。更新实际消费新curve kind的独立verify_stream与development评价；旧冻结生产者/读者/球/FAIL/全部旧数据保留，不能混编覆盖。源family和名义kind改变仍H0，不复用旧artifact登记。

沿当前C++17/Eigen/GTest与pinned HPIPM/BLASFEO原构建；不新增依赖。使用新RUN，PYTHONDONTWRITEBYTECODE=1、OMP_NUM_THREADS=1、OPENBLAS_NUM_THREADS=1、TMPDIR=RUN/tmp、LD_LIBRARY_PATH=PREFIX/lib。先coupled cmake/build/ctest，冻结实际源码/输入/ELF，再同3005流、verify_stream，数学后GT，最后隔离重建/普通非时间输出一致及实际数据恢复。

基线为contact_persistent_forest_primal_20261019的冻结谐波名义源。完整比较不得只报全部3005平均；分别列ready非初始化、初始化、全部帧和50ms miss、外部raw的真实路径/计时范围。若理想区间未达到冻结Tc或完整50ms仍失败，继续保留H0；实际可达窗口、控制权/NMPC/plant、接触驻留及新controller/fairness仍不能省略。
