# 开发联合椭球脚点诊断构建

沿用Python3/NumPy/SciPy/mpmath，无新依赖。先核完整不读GT数学报告pass/3005帧与源/原输出SHA，冻结理论/本构建/几何/约束和原5条development评价源，再实现及单位检查。调用新目录`contact_causal_harmonic_offline`中的`evaluate_development.py`，仅读原C++输出及评价侧profiles，不写任何预测/控制输入。

输出分开保存原20稠密预测和完整stream的21锚误差；开发score仅覆盖实际评价点，不宣称其它格点、格间或未见数据。固定q_dev为全体已评价点的最大Mahalanobis score，不按scene/结果改变算法或筛掉差点。完整原始误差/支持系数CSV及全局结果封存/实际恢复，独立核公式后同步SYSTEM/NEXT/操作入口，无stage/commit/push。
