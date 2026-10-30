# 线性缺陷坐标的有向矩阵算子

2026-10-30，编码前。此算子仅支持[已登记方案](../plans/OBSERVED_STATIC_VALIDATED_DEFECT_PROPOSAL.md)，不单独提供轨迹或任务资格。使用既有Python、numpy、mpmath与传入的112位有向区间类，不增加依赖。

`exp_pair(J0,t,I)`要求J0逐项为精确格点，t非负，`||J0||∞*sup(t)<1`。固定24阶矩阵幂级数，同时累加正负项，分别包围exp(J0*t)和exp(-J0*t)。每个元素加对称尾界 `r^25/25!/(1-r/26)`，r用原精确行和范数的有向上界。不能由浮点expm或forward乘inverse近似单位阵来代替尾界。

`checked_inverse(B,I)`要求B为方形精确格点矩阵。浮点inverse仅建议精确格点C；逐运算计算R=Id-CB，q=||R||∞<1才接受。由于CB=Id-R可逆，B及C均可逆，且 `B^-1=(Id-R)^-1 C`。每元素由C加减 `q/(1-q)*||C||∞` 包围，不假定浮点C精确。证书保留C、R、q和此有向半径。

`reframe(A,r,I)`的浮点QR仅建议新精确格点frame，沿上式验证inverse_frame。新coordinates按 `(inverse_frame*A)*r` 计算并保存变换矩阵，保留原r的相关性；不能先计算物理axis box `A*r`再逆变换。对每个原r成员，精确frame乘对应精确逆坐标等于A*r，因此集合包含来自已证逆及有向变换，不要求把旧物理box中的额外伪点也纳入新坐标。

`verify_exp_pair`与`verify_reframe`重算全部有向证书并核规范端点，拒绝缺尾项、坏逆、奇异frame或篡改坐标。所有非法数值、shape、范数域或无法认证的QR均抛MatrixRejected，不切换其它求解策略。

局部验证先运行 `python3 -B test_validated_matrix.py`：高精度解析标量/旋转阻尼/非正规三角系统，正逆乘积包含，负/区间时间边界，2D/13D换框架，坏证书及奇异/域越界反例。再测一组13D固定输入实际成本，封存源码和命令后交集成器。完整线性振子1秒、Jacobian和事件命题由上层分别验证，局部矩阵测试不能解锁第4次。
