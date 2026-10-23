# 有界条带椭球外更新数学验收

2026-10-18，RUN=`build/contact_strip_ellipsoid_20261018`。原生C++六维参数算子已完成理论/构建先行、实现、实际数学测试、零容差独立核验及恢复源码冷重放。它是联合集合的基础算子，没有接入完整频率联合估计/窗口/控制，H0、landing_success=null，未开新cal/test/controller/plant。

11项普通C++测试覆盖box全角点、相关shape/非中心条带、连续收缩、严格空/常数/浅条带、极小noise回退、非法shape/参数/舍入模式和支持；全部通过，恢复源码空目录编译后同11项再次通过。2项独立读者测试含3类损坏证书（中心、shape、支持）拒绝，相关提升集合8项、因果相对模型15项回归和git diff --check均通过；以实际日志计数为准，不代替全仓构建/测试。

64个一般单次夹具及8×64次连续条带共576条，保存完整old/new中心与shape、a/y/ε、β/K区间、D²、支持及原始计时。394次UPDATED、179次UNCHANGED、2次EMPTY、1次FALLBACK、0次INVALID。独立标准库Fraction逐条核精确二次组合、中心误差与六维Loewner半正定矩阵、空集严格证书、方向支持和序列状态身份，全部通过/exit0，1.507723s，数学比较容差为零。采样测试不承担外包含证明。

算子用逐步向外区间及区间LDLᵀ；未认证/溢出保持原集合。输入/输出的有限binary64值作为精确实数核验。宿主要求GCC11/C++17、IEEE最近舍入/渐进下溢、禁fast-math，实际flags额外固定`-ffp-contract=off`；η=2^-20仅作向外舍入膨胀，未调噪声、旧球或物理阈值。此证明不外推为所有平台/libm/完整浮点程序形式化资格。

原576单次update的mean/P95/P99/max=8.925259/15.776500/16.456500/26.759000μs；含支持与数值flush的局部边界为33.615271/40.016750/48.976000/64.179000μs，均0次>50ms。原始timing.csv和全部分段统计保留。这不是完整预测源、像素/时间上游、窗口/NMPC/实际采用/plant或完整记录的50ms证明。

完整源/夹具档案40成员实际写出/fsync/重读通过；恢复源码空目录重新编译unit/export，576行数值CSV逐字节同一，耗时另存，再由恢复读者完整核验通过。完整argv/env/退出/log、工具链、原始样本、档案SHA和最终metadata实际恢复见[证据索引](CONTACT_STRIP_ELLIPSOID_EVIDENCE_INDEX.json)与[重放入口](../guides/CONTACT_STRIP_ELLIPSOID_REPLAY.md)。原20 LP失败、旧41.575mm球及全部门/FAIL/冻结baseline保持，无stage/commit/push。

后续必须在这个算子上完成原连续频率域、原观测noise cube、因果相对坐标/通道历史与Taylor余项的联合模型，冻结有限候选并实际核原20及完整stream、直接脚点支持/一般yaw/odometry误差、连续可达窗口和完整耗时；不能把本基础算子PASS当新模型开发门或完整Goal通过。
