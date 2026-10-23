# 保留半空间可行性审计构建

编码前冻结理论、父数据及全部依赖SHA。仅test/contact_retained_halfspace_offline新增Python参考，不修改父模型/算子、运行源或baseline。依赖既有Python3.10、NumPy1.21、SciPy1.8/HiGHS、mpmath1.3，无新安装；工具链与共享库由父toolchain_runtime及本RUN补记。RUN=build/contact_retained_halfspace_20261019，源码与结果保留原byte/FAIL，不覆盖历史。

顺序：先实现观测转化、unitbox七维矩阵及全部观测/McCormick/circle半空间，复用bounded_harmonic的Fraction界与lifted_enclosure已核求解策略；完成小型数学/异常测试。随后冻结源码，在单一进程依原episode首次出现顺序、tick100/300/400/600运行20个case，每例逐六轴参考求界，不进行参数/seed搜索。按每轴8191/depth15停止保留frontier，任何求解失败记录完整实际LP，剩余case照常完成，最终完整性门单列。

矩阵用父independent_intervals.I/rows/sincos/remainder的向外算术；历史s来自绝对浮点时间的区间差，不假设相减或先相加精确。三时刻只输出value区间和点态中点/四足预算，无伪造p/v/R/ω完整资格。每个case输入保存全部观测值/ε/时间/首参考/代，结果存result.json.xz，树含分裂理由、严格排除对偶和各叶六个支持对偶。case成本写独立timing.csv，压缩/flush另计，保留全部原始样本。

运行环境TMPDIR置本RUN/tmp，PYTHONDONTWRITEBYTECODE=1，OMP_NUM_THREADS=OPENBLAS_NUM_THREADS=1；不与其它计时实验并行。确切argv/env/退出码/log由run.py逐项保存。独立读者与求解器源码分开冻结，核所有20输入来自原3005因果前缀、yaw代/计数、全部频率覆盖和证书（Fraction），重建矩阵按独立高精度公式检查向外包含及QA最大差；不以数值容差改变物理门。证明缺失/不完整/数值失败不能标源有效或删除困难case。

本轮成功标准是得到完整、独立可核的有限可行性结论，进一步的开发源/完整Goal门仍按原清单；长期WAIT、全部点拒绝、LP成功或测试通过均不替代完整目标。新模块与必要相关回归、diff --check、文档/索引同步和字面档案实际恢复后交付。若后台实际作业跨轮，先核同一PID/start/argv和exit后续接，不因日志安静重启。
