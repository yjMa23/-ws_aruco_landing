# 六通道原生连续误差包络

2026-10-19，development 数学算子；不注册 source/proof，不生成控制或 GT 输入。

## 问题、输入和边界

沿用已验 CONTACT_JOINT_CONTINUOUS_ENVELOPE 的六个共用 coasting 坐标通道：位置 x/y/z（m）及 yaw/roll/pitch（rad），各自 value/d1/d2。输入为三个原锚点 `(.05,.25,1.)` 的误差区间、每通道非负四/五/六阶误差导数上界，以及 roll/pitch 名义角速率绝对上界。所有输入为有限 binary64；非空区间；无传感器、求解器、噪声或模型变化。

输出是 `[0,1]` 上原固定 `float(i/200)` 的 200 个闭区间，每个含六通道三导数外包及原四个保守状态球。球中的旋转/角速度合同仍是父源 coasting 坐标，不冒充生产 NED/deck 转换。原始父证明、41.575 mm 失败、5 mm/Tc/50 ms/39/42 均保持。输入资格仍归父源；本算子不证明它们如何在线构造，也不证明可达窗口、实际无人机执行或接触。

## 公式与实现

对 cell `[l,r]`，若 `r<=.25` 取锚点 `.05,.25`，否则取 `.25,1.`。这是父合同，含 `[0,.05]` 的外插。令 `h=b-a,u=(t-a)/h`，value 使用两端 value/d1/d2 的五次 Hermite 插值；d1 使用两端 d1/d2 的三次插值；d2 使用两端 d2 的一次插值。系数逐项与父 `continuous_envelope.weights` 相同，不拟合新模型。

多项式 `p(u)=sum c_k u^k` 在 `[L,R]` 的幂系数为 `v_j=sum_{k>=j} c_k C(k,j)L^(k-j)(R-L)^j`，Bernstein 系数 `B_i=sum_{j<=i}v_j C(i,j)/C(n,j)`。凸包给出 `min B_i <=p<=max B_i`。以向外区间包围各 B_i 后取其外凸包，乘锚点误差区间并相加。

三种余项分别为 `M6*D^3/720`、`M5*D^2/24`、`M4*D/2`，`D=max(|l-a|,|r-a|)*max(|l-b|,|r-b|)`。对 value/d1/d2 的 Hermite 余项定理与父证明相同；只更换有限算术实现。每个基本运算沿用已验 `joint_strip_offline::Interval` 的 nextafter 外包；禁止 fast-math/FMA contraction，入口要求 FE_TONEAREST，不更改进程舍入模式。溢出、无穷、NaN、空区间或负导数界抛出，无可消费输出。

令 `rho_ij=max(|lo_ij|,|hi_ij|)+2e-10`。位置/速度球分别是前三通道相应 rho 的 Euclidean 范数；旋转球是后三通道 value rho 的和；角速率球为后三 d1 rho 之和加 `(roll_rate_max+pitch_rate_max)*rho_yaw + pitch_rate_max*rho_roll+2e-10`。所有运算仍向外；不缩小父球。

固定 cell 权重在本实例构造中计算并计时，之后复用；构造成本不得隐藏。每次 predict 计完整 200 cell/四球，不以单 cell 或热查询代替全周期。调用方仍须将此成本与上游、源更新、窗口、NMPC、采纳、plant 和记录累加。

## 事前验收

1. 单元覆盖外插、锚点跨界、端点、零导数、六次多项式、非法输入及舍入模式。
2. 原 20 快照的 4000 cell/72000 个通道导数区间，独立 Fraction 重算父公式，要求新外包包含原精确界；每端额外宽化 <=1e-9（对应通道单位）。四球同样保守且额外宽化 <=1e-9。
3. 所有原始输入、冷/热耗时和退出码保留；完整首次构造+predict、热 predict、构造+predict+序列化记录 mean/P95/P99/max 与 >50 ms 数，记录范围不扩大。
4. 冷恢复源码/输入重新构建执行、独立重算；非时间输出同一。结果失败则保留，不调误差、噪声、阈值、网格或预算。

本模块只是因果原生源中的连续包络环节。完整支持更新和类型化原生误差消费仍须独立接线、测试和时限验收，H0 保持。
