# 有界谐波原失败的数值资格

本轮仅修复原 development 原型的数值求解和证据留存，不改变模型、20 个输入、频率树、噪声、5 mm/Tc/50 ms、旧统计源或控制器。输入为原 `CONTACT_BOUNDED_HARMONIC_DEVELOPMENT` 的完整失败 input.json；输出为同输入复现、失败 LP 的全部矩阵/目标/box、节点与求解状态、修复后可独立核验的树和预测。GT/profile 仅由原独立评价器读取。

先用原冻结源码和原 scipy 环境复现全部 20 个首次数值失败。诊断层只截取求解调用和异常时的局部树，不改变任何返回值。原 NOTSET/不成功状态继续作为失败；不删除区间，不把 solver 的 infeasible 状态当作数学排除。

根因检查区分：浮点可行性容差与精确排除阈值不一致、低频基病态、presolve/scaling/原始模型状态不一致。数值修复只能改变求解策略，不能改变原 LP 可行域。候选策略固定为明确的 dual simplex、关闭 presolve 和更严格的 primal/dual 容差；逐项保存原矩阵与候选结果，不能将求解器状态本身作为资格。若该有限策略仍不能产生证书，保留操作失败并停止，不能无限搜索设置。

对任意浮点候选，原精确有理公式不变：phase1 只有严格正的精确对偶下界大于原 1e-10 才能排除；支持上界由非负对偶和有限 box 的 stationarity 余项给出。无法精确排除的区间保留；其支持 LP 不可行时不得伪造可行系数或缩小集合。所有数值失败必须带当前 channel、interval、depth、已完成 nodes/frontier 和原 LP，避免异常丢失证明路径。

数学验收：原 20 输入逐字节同一、首失败阶段/状态复现；修复必须复核原失败矩阵；完整树由独立 Fraction/70 位读者验算；构造不一致测量应给认证排除或明确不完整，不能变成未经认证的 support 异常或虚假成功。失败注入验证保存路径。原五数学和三读者保护检查继续通过。只有原开发门（每 scene 至少一个原 origin 50 ms 位置球 ≤5 mm，且所有四球含真值）通过后才允许冻结新 calibration/test。

即使开发门通过，未知频率先验、canonical exact-odometry、有限 development 域及原 50 ms 耗时限制仍须另行验收；不赋 H1，不运行 controller/plant，不外推完整离线完成。参考 [SciPy HiGHS 文档](https://docs.scipy.org/doc/scipy/reference/optimize.linprog-highs.html) 对 status、presolve、primal/dual feasibility tolerance 的定义；实际安装版本写入 RUN，不以在线最新版代替实际环境。

## 原枚举预算的必要反例

若某个 harmonic 通道所有原测量区间 `[y_i-ε-PAD,y_i+ε+PAD]` 有共同常量 a，且 a 在原常数 box 内，则 β=(a,0,0,0) 对任意 ω∈[.1,3] 均可行。对任意频率节点，原额外余项 Aδ|s_i| 非负，故该 β 也在所有外 LP 内；有效的精确 phase1 对偶下界不可能为正。原算法因此必须完整访问深度 15 的二叉树，即 2^16−1=65535 节点，而冻结预算只有 8191。该证明只否定原强制细分枚举策略，不否定观测可辨识性或 5 mm 目标，不增加预算、不调深度，也不删除任何合法频率。

先对原四 static 前缀的 z/roll/pitch 用 Fraction 交集逐测量验证该见证，再在固定数值策略下实际运行原 static tick100 的 z 通道，保存全部树/完整 frontier。独立读者必须核验全部已完成节点和原预算返回；未运行通道、其它完整案例与 GT 预测评价不能称已完成。确认后应另建保留全频率覆盖的集合求界算法，而不是重启一个已证明不能完成的全矩阵或继续搜索模型参数。
