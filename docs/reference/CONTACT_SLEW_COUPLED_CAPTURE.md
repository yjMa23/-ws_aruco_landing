# 跨步推力耦合的必要捕获上界

2026-10-15，编码前I/O、数学与构建合同。完整离线目标ACTIVE。优先处理原共同约束NoAtt ROLL N9/N8 raw4；raw和线性子问题失败不证明物理不可行。沿用原121请求/actual previous/实际有序history、原39/42/KKT/动力学/strict gap/50ms，不换输入/初值/搜索，不引入GT或运行接管。原N10单选项修复及N7/N6必要排除保持；所有FAIL保护。

## I/O与适用域

复用ContactTerminalCandidate::screen_vertical(initial,terminal,N)，不新增配置或状态。N=1..20、dt=.05s，原NED/FRD/deck-up和物理33不变。复用既有原四足均值几何下界Z、末COM速度上界V、位置/速度数值预算Ez/Ev，以及逐步率slew角度界theta[k]；仅原zero-time-ball/upright域适用。结果仍是必要superset，只严格正分离排除，未排除不等于可行或命令许可。

原scaled路径容差允许T在[-epsilon,30+epsilon]，epsilon=30*1e-8；令S=T+epsilon，则S在[0,30+2epsilon]。augmented初始/每步memory动态残差1e-8及scaled slew容差给s=3+4e-8；S_previous=previous_T+epsilon，初始previous误差半径原值。Slo[k]=max(0,S_previous−Terror−(k+1)s)、Shi[k]=min(30+2epsilon,S_previous+Terror+(k+1)s)，且S[j]−S[i]≤(j−i)s。原幅值1.5rad/s的scaled容差可外扩至1.5+1.5e-8（旧每步16e-8姿态预算仍保留）；theta构成的c[k]=cos(theta[k])>0向小外扩。

每步四个RK4加速度样本满足

```
g−S[k]/m ≤ a[k,l] ≤ g+epsilon/m−c[k]*S[k]/m
vN = v0 + sum_i w_i*a_i
zN = z0 + h*v0 + sum_i w_i*r_i*a_i
w_i=dt*(1,2,2,1)/6; r_i=h−(k+(0,.5,.5,1))*dt
```

加速度包络来自原a_z=g−T Rzz/m，Rzz在[c,1]且epsilon>0。独立放松所有加速度样本、初始p/v球和姿态耦合仍包含原可接受nominal；不能把它当可实现轨迹。速度/位置缺陷继续按原Ev/Ez外扩。

## 不依赖新优化库的对偶上界

任意lambda≥0，由vN≤V有

```
zN ≤ z0_upper+lambda*V+support_v(h−lambda)
      + sum_i w_i*(r_i−lambda)*a_i
```

对每个系数取加速度包络端点，成为offset+sum_k phi[k]*S[k]。系数非负选上端点，负选下端点。为获得便宜的有效对偶，只需上界该线性推力目标，不必解LP或产生控制初值。最简单box界为正phi乘Shi、负phi乘Slo。

若i<j、phi[i]<0、phi[j]>0，可抽取nu≤min(−phi[i],phi[j])：nu*(S[j]−S[i])≤nu*(j−i)*s。只有该值比对应独立box项更小才采用；剩余系数继续用box。每次配对消耗对应正负系数，最终是原有效不等式的非负线性组合，因此是可逐项复核的LP对偶上界。按最近早负/晚正遍历只是选择证书，不声称原非线性可行或LP精确最优；任何配对都保持必要性。对lambda取固定原时间网格的四分之一步0,dt/4,...,h，取所有有效上界最小值，再加原Ez和算术预算，与原上界取min。没有阈值放宽或新controller重试。

long-double与向外端点，仍不声称全域libm/IEEE形式证书。独立70位Decimal检查具体对偶每项、符号和残余box项；SciPy现有linprog仅离线检查原线性必要superset及duals，不作为controller初值，不新增依赖。若不能取得正分离，保持原未排除与真实数值失败，不能交付成修复。

## 构建、验证与验收

1. 已封存原N9/N8在共享QP新策略后的实际两次cold raw4，以及原请求/actual previous/history。先只读分析新必要LP，检验原117 Bound正例全部不误排除；证明正分离或定位真实求解根因后再改共享core。
2. 仅当对偶确实改善原失败，修改screen_vertical共享根因及必要Doxygen/独立读者，增加原输入验收和原全121/球单调/数值域用例。原N9/N8若排除，必须0backend/witness/命令/plant、独立原物理必要正分离；原117 Bound全保留。若发现矛盾暂停，不靠raw决定不可行。
3. 使用既有common objective C++17/GCC11/CMake3.22/Eigen/GTest、原acados/HPIPM/BLASFEO和共同约束TRACKING库，配置继承build/contact_qp_complementarity_20261015/fixed_configure_args.json，只换新空-B与cases；不重新codegen/换模型。计时串行且不与构建/压缩并行。独立重放全部121输入/39/42/strict gap/lower/coverage和轨迹、目标必要bound的70位Decimal对偶与小LP枚举、相关solver/reset/coverage/window/owner回归；完整三目标144/未见controller和上游时延需另验。
4. RUN build/contact_slew_coupled_capture_20261015，所有真实argv/env/cwd/退出码/log/SHA以run.py记录；原/新源码、实际binary/依赖和完整失败结果封存并实际写盘/fsync/重读SHA后才回收自身重复副本，原数据/baseline/dirty/sole staged计划不动。同步SYSTEM/NEXT/根和包README/OPERATIONS。全部运行禁令及不stage/commit/push不变，未真实触地不称着陆成功。

实现数值预算为原Ez再加1e-9+2e-12*(1+累计绝对中间量+abs(base))；只外扩必要集合，不改候选门。最终独立资格使用guard_input_bounds_actual导出的真实guard末态球，四个分离与原ordered evaluation逐位同，不能以手工.0001球探针替代。原stagewise专用读者保持旧档案口径，当前必要界由test_coupled_reference资格化。
