# 平方根联合支持实现落点（代码前冻结）

2026-10-24，a8319c7之后。继承理论/BUILD全部原输入、门和停止条件，不改旧模块。新增模块`test/contact_square_root_joint_support_offline`：`newton.hpp/.cpp`、`witness.hpp/.cpp`、`batch.hpp/.cpp`，静态库`square_root_joint_support`，GTest`square_root_joint_test`；合成probe后续另冻，不在原语验收前调用真实LP。

Newton公开因子持有调用者的不可变G引用（调用者须保持其生命周期），只存本次sqrt(w/s)、Householder反射和R。一次因子解两个rhs，不缓存逆或跨q/版本因子。为同时避免dual残差重建的大项抵消，采用与原方程精确等价的投影形式：令v=Q_fullᵀ y，a=R⁻ᵀr_d，则RΔx=v.head(n)−a，Δs=−r_p−GΔx，Δw=diag(d)Q_full[−a;−v.tail(m−n)]。因为Qᵀdiag(d)⁻¹Δw=−a，GᵀΔw=−r_d，且diag(d)⁻¹Δw=BΔx−y，所以仍有SΔw+WΔs=−r_c。不生成全Q或Gᵀt；这是浮点求值安排的明确化，不改变数值profile/优化问题。

见证池拥有当前完整Problem副本，容量固定21；offer只接收原完整P/盒Interval核验通过的binary64点，失败不入池。每lane至多成功offer一次，缓存猜测另1项。均值仅在新offer后计算一次并重验，否则保留旧中心。bound先保留原raw fullnumeric≤1e−9门，求所有当前池点/中心及原理论τ凸组合的最大向外下界；不把混合点round后加入池。public Lower记录kind、point、center、tau、value和numeric_gate，不授控制资格。

Batch拥有原P/revision/坐标，Bank每次solve重建并重验缓存点；支持首次numeric近收敛时offer，原理论的near阈值/60步/0.995/σ/rho不变。任何新数值失败停止本批，保留已完成的支持，给未完成项明确失败原因和最终raw；整体无效，更高版本才恢复。零q不证明非空。phase仍按原严格点或S_I/D分类，不将δ当盒变量。

第一个实际快照只运行一次affine线性Newton步：输入为诊断G/s/w/rp/rd，r_c取原binary64 s*w；不执行LP迭代或更改快照。独立Fraction核原精确w/s消元方程尺度化backward error≤1e−12，同时核三块KKT尺度化误差≤1e−12：分别以max(1,对应矩阵∞范数×方向∞范数及rhs范数之和)归一。大有理整数用hex或摘要保存，避免Python十进制位数限制。未过则停止该候选，不调用真实6/120。

纯合成与复制源隔离覆盖n2/n7、非零primal/dual residual、因子复用、非有限/零比值/维数/期限；点池/τ=0/1/微出界/不可行中心/无池/单位盒；Batch错版/乱序/期限/失败后更高版本恢复。原语和整个合成批核、独立读者过门后才冻结真实6/120 driver/原固定L/完整父outer。全部25ms/450ms/源50ms/原连续窗/Tc及控制接触门不变；已见快照只作回归。无GT、ROS、SITL或控制命令。
