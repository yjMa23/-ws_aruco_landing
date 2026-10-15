# 恢复后原冷失败请求的初始化修复合同

2026-10-14，实现前冻结。只处理原known-synthetic实际恢复/recommit记录的数值失败；不替换请求/历史，不改变模型/门，不把raw4归为有证据不可行，不发布命令或解除运行禁令。

输入：原validation档案中的所有19个raw4 result及实际prepared request，另原bounded HEAVE N18失败；逐SHA恢复到新目录，源档案789155...保持只读。request包括原x0/previous、同epoch/sequence/source age、原21forecast/offset/固定Tc/variant/33physics。prepared request有则以该真正提交给backend的输入为准；outer request另存但不能冒充实际输入。原attempt的lower bounds非零时原值原样透传。

先在未修改当前core上用独立fresh实例重放同请求的两种已经存在策略：显式nominal FIXED与原MERIT。两种都从本请求previous-control连续RK4冷rollout初始化，不能导入失败末态/dual或来自其他输入的candidate。记录每个真实initial/iterates/raw/qp/KKT/39/42/cost/时间。该比较仅开发初始化策略，无新heldout/cal或概率解释。

若证据确认full-step导致可避免的冷失败，优先复用原MERIT和原完整reset，而不新增任意初值注入接口、模型/松弛或solver依赖。后续改变只允许在现有显式fixed nominal路径遇到cold QP failure时对同请求清primal/dual/QP并有界一次重新求解；原attempt保存，累积solve/候选wall计时不重置。diagnose_once保持单次；已验证same-request收紧与相邻history不把失败primal当donor，默认MERIT调用行为不变。实际策略须由同输入比较证据决定，编码前补充精确分支合同；未证实则不把假设实现成默认新策略。

## 实际复现后冻结的最小修复

当前未修改core实际40次：原19 validation加1 bounded HEAVE，两种现有策略全部raw4/首QP失败/alpha0；原request及initial逐字节核对后留档。这排除单改globalization的修复。原冷初值全段保持previous thrust，此时实际正向恢复速度与目标capture state不匹配。

只在已有显式fixed_step_nominal调用、raw ACADOS_QP_FAILURE、当前没有被接纳warm/history或同请求已验证primal、N≥2、未越原1s累计development门时，有界一次全reset并生成新的制动冷初值；不更改OCP/容差/100迭代/原globalization。warm失败后的普通cold若也满足上述条件最多追加一次；诊断single-call/默认MERIT不触发。原失败attempt完整保留，初始化名为FIXED_STEP_NOMINAL_RESET_BRAKING_COLD。所有实际采用仍由外层50ms门，不把1s算成控制预算。

终端目标只用请求现有节点；ZeroOrderHoldPrediction只取initial_node_index节点，其他配置取initial_node_index+N，不能由cold seed泄漏被消融的future。D为deck-up，B为FRD，N为NED。令RBT=RDT*Rx(pi)、a=rBC−rBG、cD=原desired_contact_position+(0,0,.005)m；.005只取原gap[0,.01]的中点作未资格初值目标，不改变reference或任何constraint。pT=pD+RD*cD−RB*a，vT=vD+RD*v_des+omegaN×(RD*cD−RB*a)，omegaN=RD*omegaD。真实x0/previous/source/固定Tc保持原值。

按原dt=.05、h=N*dt，Wj=h−(j+.5)dt，S1=h²/2、S2=h³/3−h*dt²/12。分段常值加速度最小平方解Aj=A+B*Wj满足原离散double-integrator的两个端点线性等式：

```
dV=vT−v0; dP=pT−p0−h*v0; determinant=h*S2−S1*S1
A=(S2*dV−S1*dP)/determinant
B=(h*dP−S1*dV)/determinant
```

逐stage使用原actual起点/原RK4已重积分姿态的b3=RB*e3，将所需力投影到该推力轴T=m*(g*e3−Aj)·b3，保持原previous body-rate。每分量仅投到原绝对box和相邻控制增量(3,.15,.15,.15)交集，随后用原TerminalNominalModel::rk4_step生成下一actual名义初值/previous增广状态。投影/旋转使端点等式未必精确，故只是非认证搜索初值；绝不输出为candidate、改原状态/终端均值或独立门。非有限/空交集/非法RK4拒绝，无partial输出。独立参考必须重建系数/控制投影、全部initial RK4和原same-request参数，确认没有任何失败末态进入初值；实际解仍逐门验证。

输出与验收：原request全部逐字段/位值相同，raw/KKT≤1e−7、candidate动力学/history≤1e−8及原39/42等门不改，Candidate仍独立完整Continuous Coverage与reserve迭代，采用前完整50ms门保留。原失败及新失败完整保存，MERIT/MAXITER残差出处按原100迭代合同解释。零backend成功/失败迭代不进入public candidate/history。新策略若实现，必须同原请求实际测试、独立all-state/39/42/初始化重放、实际五motion/四fault连续恢复任务及相关回归/安全colcon/文档同步与持久恢复；仅求解或unit通过不完成模块。已验证终端正gap仍不是着陆成功。GT仅显式原known-synthetic输入/独立评价，真实H0/GOAL ACTIVE。
