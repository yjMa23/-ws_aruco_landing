# 局部系数联合外包络构建

编码前冻结理论、父原20输入/完整树/实现和支持可实现性诊断SHA。新增test/contact_local_coefficient_offline，RUN=build/contact_local_coefficient_20261019。只复用Python3.10/NumPy1.21/SciPy1.8/HiGHS/mpmath1.3及已核父区间/LP/Fraction工具，不新增库，不修改父实现。

先实现一遍局部c/d四支持→cap/局部MC→一次phase→三导数三时域双向支持，原变量尺度不变。保存每叶4系数对偶/上下界、cap、局部面与rounding、phase、18支持及父leaf index；原分裂/严格排除由父档案引用，不能丢未处理叶。source数值失败记录完整实际矩阵，不更换输入/seed/预算；其它case照常保存并使完整性门失败。

再实现一条连续名义曲线及解析R/ω/α与四球/理想脚点预算，测试后冻结全部源码。按原episode顺序×100/300/400/600运行20例，不并行做候选计时；OMP/OPENBLAS各1，PYTHONDONTWRITEBYTECODE=1，TMPDIR在RUN/tmp。每case从原input重建，不读profile/GT/旧test，全部argv/env/exit/log与完整数学/序列化/fsync成本保存，明确参考前缀重建不是增量实时实现。

数学验收后由不调用新构矩阵/收紧函数的独立读者重建全20/每叶所有证书与连续均值，相关父/诊断回归；之后才做单独development GT和冷恢复字节/数值重放。字面档案全部实际写出/fsync/重读、数据可以恢复后交付，SYSTEM/NEXT/两README/OPERATIONS/handoff同步。新实现仍H0，不触发控制/SITL或新cal/test。本模块提供联合native图/导数而非已资格的实际body相对/执行源。
