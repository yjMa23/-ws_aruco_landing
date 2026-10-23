# 提升后LP的有限数值核验策略

首轮全频率外包络使用冻结的dual simplex策略，提升后的六变量phase1仍出现新的scaled/unscaled NOTSET。首轮原20输入批次须自然结束，不修改正在运行的冻结源码；保留全部结果、首失败完整矩阵和局部树。该故障不构成模型选择或5mm门失败的精度证据。

数值核验只试一个事前声明的替代算法：SciPy1.8.0 `highs-ipm`，presolve=false、primal/dual feasibility tolerance仍1e−9，其他参数默认。其采用interior point并带crossover；接口见[原版本官方文档](https://docs.scipy.org/doc/scipy-1.8.0/reference/generated/scipy.optimize.linprog.html)。不增加模型参数，不变矩阵、噪声、分区、分辨率、节点预算或验收门；不接受原NOTSET结果。逐个原失败矩阵保存两种算法状态和原始约束残差，支持/排除仍由精确有理数对偶承担。

仅当这一固定替代算法在原失败矩阵上通过状态与原始约束检查后，才允许在dual simplex操作失败时最多调用一次该替代算法。保留每次第一失败和第二求解的身份；未成功则完整记录操作FAIL，不搜索其它设置。新完整20原输入的任何重放必须另建目录、先冻结源码/文档和原输入SHA，旧首轮不覆盖、不换输入。新源码独立读者必须验证所有最终支持/排除证书及全频率覆盖，不能用求解器成功状态代替数学验收。该有限数值修复不触发新cal/test/controller。
