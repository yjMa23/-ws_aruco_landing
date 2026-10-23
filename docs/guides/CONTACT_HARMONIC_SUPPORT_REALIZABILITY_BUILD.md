# 谐波支持可实现性诊断构建

编码前冻结本理论/构建、父实现及输出索引/输入SHA，RUN=build/contact_support_realizability_20261019，代码test/contact_support_realizability_offline。仅Python参考和诊断，复用已验证NumPy/SciPy1.8的父构矩阵、ds/单次IPM及向外区间基础，不新增依赖，不改父代码。

先实现Fraction原始矩阵与unitbox的混合见证、精确参数关系和原始coasting/candidate interval检查，完成小型数学/异常测试；任何primal/内部点都必须精确核，支持LP状态不承担见证资格。只固定原20×2个z极值叶/50ms，共40次支持提案/至多40次内部点，记录已达到原端点的树叶身份，不重建全频率树或挑掉原预算外tick600。所有40输出含叶matrix/b、原提案/内部点/有理混合、区间曲线/原噪声余量、失败/未决原因、计时。

冻结源码后执行一次完整批次，OMP/OPENBLAS各1、PYTHONDONTWRITEBYTECODE=1，TMPDIR在本RUN/tmp；原命令/env/exit/log由同式run.py保存。独立读者逐40矩阵/输入身份及Fraction/区间重放，源/数据字面归档实际恢复并做相关19回归和diff --check。原GT仅父评价记录，此诊断不打开profile/评价errors，也不把诊断参数写入控制器或plant。

成功标准是每个身份都有可独立核验结论或明确未决/失败；不以全部被拒绝当捕获成功。全闭环/未见/公平/50ms与原五场景实际窗口仍按完整Goal另验收，当前source H0/landing_success=null。若单元或任意输入失败，保留原源码/输入/日志再修正根因，不覆盖原失败。
