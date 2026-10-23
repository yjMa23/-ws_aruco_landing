# 森林失败矩阵的等价缩放重试

2026-10-19。原完整20均返回完整外集合，但部分phase/support后端status非0，原整批exit1及全部原始输入/数据/源码/ELF冻结。先提取所有实际失败矩阵并核SHA复现，再执行以下唯一确定性表示变换；不搜索容差、profile、噪声、参考时刻或模型参数。

给定原有限binary64 A/b，逐行选正二次幂alpha，使该行max(|Aij|,|bi|)接近1（指数只作[-500,500]有限保护），仅当所有缩放值有限且除回alpha逐值等于原存储值时使用，否则alpha=1。新半空间 `alpha_i Ai*u<=alpha_i bi` 与原严格同义。support同时按同一可逆规则缩放目标beta*q。使用原固定ROBUST HPIPM profile、零Hessian及unitbox，不改迭代/容差。

support成功dual lambda'映回 `lambda_i=alpha_i*lambda'_i/beta`，重新在原A/b、原q上按unitbox残差认证；不直接把缩放目标值当原支持。phase的缩放LP采用统一新slack，delta'=0的可行集合与原一致，但其最优slack单位不同；映射 `lambda_i=alpha_i*lambda'_i` 后，仅用原free-delta下界公式 `(-lambda*b-||A^T lambda||_1)/sum(lambda)` 再认证。不能把delta'或其原始目标当原delta最优，也不能跨节点用这个不同单位的slack排名名义模型。

只在原调用无效时重试一次；原成功调用不变。原失败完整primal/dual/status与缩放系数、缩放后原始结果、映回证书同时保留；新门分列raw_failure/recovered/unresolved。名义叶选择只排名原单位的合法phase，重试的不同单位slack不参与排名。支持最终仍取所有实际已认证上界的min；任何无效值不消费。该确定性重试只改变数值表示/候选乘子，不改变任何原观测/状态/半空间/5mm/Tc/50ms/39/42，完整时限仍按实际两次调用累计。

先在提取的全部实际失败输入上逐矩阵SHA和原返回复现，再看缩放status与原坐标证书。随后在另一个新RUN重放相同20（输入SHA逐值同原），独立核验全部实际消费的证书及完整频率覆盖。原失败和所有时限超期永久保留，不能用本数学表示修复宣称完整源/窗口/控制已通过。
