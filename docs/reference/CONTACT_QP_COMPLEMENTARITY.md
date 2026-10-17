# 冻结失败请求的QP互补残差定位合同

2026-10-15，编码前I/O、假设、构建和验收。完整离线目标不变；只读post-solve诊断，不先猜算法修复，不放宽原任何门、不替换request/actual previous/donor、不stage/commit/push；所有运行禁令保持。

对象为共同约束NoAtt ROLL tick276 attempt0 N10，原100 SQP/QP9912次、互补残差.068636与929.915/1031.066ms超时。原有ordered完整121输入/初始与真实历史必须保持，不将孤立fresh cold或再次搜索当原失败验收。已实际否定“提前制动初值即可解决”，其实验/源码/FAIL保留；当前core solver已恢复原SHA。

## 只读采集

复用已资格化的原实际common binary和原生成库/acados/HPIPM。test-only LD_PRELOAD包装terminal_landing_acados_solve：先记录真实N、初始14状态/control memory及runtime flags，调用原函数一次，返回原status；只对精确匹配N10/原z0/actual previous/NoAtt flags且raw非零的目标，在返回后导出真实QP。其他请求不导出。该包装器不写QP/options/memory/输出、不重求解、不注入失败iterate；其计时只作诊断，不能替代不带采集器的50ms验收。

通过pinned v0.4.0 typed API读取qp_in/qp_out、qp_xcond_in/out、nlp_mem及实际HPIPM opts/workspace。只用已核对的公开结构及函数，不猜casadi参数/维度。原full N10与实际partial-condensed QP、dims、mask、bounds、矩阵、HPIPM参数、实际解和统计分别保存。标准HPIPM codegen只作为序列化；如精度不足，额外无损二进制/17位JSON，不能用六位打印充当精确输入。保存原/采集library和binary SHA、命令/env/退出码/log及完整队列数据。

## 独立检查与修复验收

先用冻结QP本身（不改模型）重建dynamics/initial equality的仿射切空间和完整线性不等式，检查约束/维度/mask/上下界、正定性及原解的stationarity/equality/inequality/complementarity。区分QP自身残差、扩展后原OCP残差和NLP残差；不能凭status或cache上一迭代给物理不可行标签。可用现有Eigen/NumPy/已安装数值工具复核，但不新增依赖或将独立求得解作为controller初值。

只在实际证据证明根因后修改共享根因，先留实际FAIL；任何数学/求解策略变更须先补完整推导及构建合同。最终必须在无采集包装器下，对同原121顺序和actual previous真实执行，116已获准正例全保留；N10须原raw0/KKT/动力学/39/42/严格gap/coverage及完整API≤50ms，或独立原物理必要不可行证明。其余N9/N8失败不能遗漏。再完成独立重放、相关回归、当前三臂完整共同矩阵/原确认周期及完整目标其他模块，不以QP单项或编译通过称完整交付/着陆成功。

## 构建

GCC11/C++17、原生成头和库、acados commit43354449192aa51557abda37d1bc17d907077354、原HPIPM/BLASFEO已安装头和.so不变。包装器在RUN build/contact_qp_complementarity_20261015，-fPIC -shared链接原libacados/libhpipm/libblasfeo/libdl，实际完整argv/env由run.py保存；不修改原.so或repo core。新空capture/cases目录运行原common binary完整ordered filter，串行后独立处理QP，库/flags/请求匹配不符或重复目标须拒绝记录，所有FAIL保留。完成后封存与实际恢复核SHA；当前存储映射按最新索引保护，不假设旧RAM scratch仍存在。

## 已复现根因与编码前修复合同

完整121诊断实际采集到原N10/NoAtt/x0/previous。full/condensed QP的m均为0；40维动力学切空间H最小特征值.005613749174347，条件数约13794，full与condensed控制反序映射后的H最大差8.9e-15。实际QP stationarity约3.4e-13、动力学约8e-18、slack一致性约2.2e-16，而互补残差.068636。workspace_qp_res零数组不作残差证据，其值并未表示QP通过。17位JSON是实际数学输入；标准codegen仅16位且不导出所有参数，未用它作精确重放。

冻结同一condensed QP、所有真实容差1e-8、iter_max100、原mu0/floor/正则等保持；新workspace数学重建的原配置仍100次HPIPM status1失败（互补.06863619332691528，与原值一致）。只将cond_pred_corr由1置0，用8次达到status0、互补约9.1e-11。其他plain/split隔离比较保留但不采用，不将任一独立QP解喂回controller。

原Mehrotra predictor-corrector对Hδ+g+Eᵀν−Jᵀλ、Eδ−e、Jδ−l−s和Sλ残差求方向，σ=(μ_aff/μ)^3。pinned实现cond_pred_corr=1在试算校正方向的μ_aff超过2倍预测值时，改走centering-only方向；实际此QP出现互补循环且σ多次>1。cond_pred_corr=0保持标准预测校正方向与既有步长/floor/100次/残差容差，去掉已定位的条件centering切换。该证据针对本冻结QP，不声称普通Mehrotra全域收敛或原物理不可行。

最小实现：在共享configure_problem、每次原capsule首次/缩短/重置/同请求refine的backend前固定该一个数值选项为0。不增加请求重试/搜索或更改cold/warm/历史、lower、模型、成本、任何验收门。pinned v0.4.0的通用qp_cond_*字符串会路由到condensing模块；必须使用已核实的typed xcond→HPIPM opts_set接口设置cond_pred_corr，不误写condensing参数。此flag不增大workspace，原版本已预分配所需校正/残差存储。

每个TerminalBackendAttempt新增实际读回qp_conditional_prediction_correction（-1未读，0/1为实际值），JSON同步；该诊断字段不作为可行性门或输入。原generated manifest是默认生成选项，运行时固定策略在源码/实际trace分列，不用manifest默认1冒充实际配置。

先保留原N10失败验收，再改共享core和必要trace/test。无采集器新空Release构建中执行全部原121顺序，前116 Bound全保持、原N6/N7必要排除保持，要求目标N10原raw0/KKT/动力学/39/42/严格gap/coverage与完整API≤50ms；N9/N8仍如实分类。必须独立重放全部新轨迹/lower/coverage及实际选项，并回归solver/reset/curvature/window/owner、原确认任务及三目标当前完整矩阵。若新配置不满足，保留全部FAIL，不能以隔离QP成功交付或删除原失败输入。

重建工具首版将梯度/动态常数的转置写入方向写反，独立KKT复核发现，原首版所有隔离比较不作资格。修正使用原HPIPM set_r/set_q/set_b，并逐数组检查H/g/DCt/BAbt/b/d/m/mask构造后一致；新版独立切空间stationarity2.02e-15、动力学1.39e-17、最低slack2.68e-12、互补9.09e-11。原配置在修正工具中重现原.068636残差。工具FAIL及首版源码/日志不覆盖，最终只依据checked/v4证据。
