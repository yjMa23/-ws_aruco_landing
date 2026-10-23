# 导出球乘积的捕获必要排除验证

2026-10-18，RUN `build/contact_product_ball_capture_obstruction_20261018`。依据原四足对角线和终端0..10mm gap合同，导出`位置球 × SO3球`必须满足`2ρp+d sin(min(ρR,π/2))≤.01m`。用精确Fraction及sin交错多项式下界给严格排除，不读取GT或执行优化器；理论/原输入在实现前冻结。

原20例×三个时域的60份证书中，50份认证该导出乘积为空，10份UNRESOLVED；后者不是可行窗口。静态tick600/50ms必要宽度超限的精确下界为0.0007672038649814939m。任意UAV姿态/零执行误差也不能消除该乘积反例，成本权重与重复求解不能解决它。

4项数学检查通过；另一个不导入实现的Fraction/Decimal读者核对全部60项半径、输入SHA、几何、证书与分类，exit0。原诊断先运行，源码SHA冻结随后完成、早于独立读者；`implementation_freeze.json`明确记录此顺序，不声称原运行前已冻结代码。原报告及全部过程保持。

该反例只证明当前导出集合的表达损失，并未证明真实联合观测条件不可满足；不构成放宽5mm/噪声/Tc或全Goal BLOCKED的依据。H0，未生成新cal/test、未启动controller/plant，无stage/commit/push。证据、命令/log/退出码、源码与实际恢复见[索引](CONTACT_PRODUCT_BALL_CAPTURE_OBSTRUCTION_EVIDENCE_INDEX.json)，复现见[构建](../guides/CONTACT_PRODUCT_BALL_CAPTURE_OBSTRUCTION_BUILD.md)。
