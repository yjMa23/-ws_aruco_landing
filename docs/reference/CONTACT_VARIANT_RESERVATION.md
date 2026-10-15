# 同请求消融候选的余量预留与独立外门

2026-10-12，编码前理论/I/O/构建合同。仅ROS-free、known-synthetic、ideal thrust/body-rate离线；原Full路径、canonical生成库、冻结baseline、全部输入/门/历史FAIL及运行禁令保持。不授权在线或真实接触。

## 原问题与成功标准

最新 `build/contact_offline_chain_20261012` 的longest一般搜索500原请求中，A-CP/A-PRED/A-ATT五场景各一个完整周期，共15次完整50ms超时。每组20个原端点全部提供；原solver单次均<50ms，但每组20次完整真实solve/rollout累计约.13–.16s。原请求/PLAN/source及失败原样封存。

具体I/O不一致：`ContactTerminalCandidate`允许四种原variant进入真实solve/完整rollout；`ContactCandidateReservation::advance`却只接受Full，三消融在robust余量不足后立即nullopt，不能收紧并继续下一个T。`ContactApproachCoverage`对合法负余量仍valid并保存plan，没有将正常不可行错误变成结构无效。STATIC A-PRED的有效deck和生成flag与Full相同，却仅因variant标签丢掉Full已有预留资格，导致相同数学不同控制结果。

成功标准：先用原请求实际复现上述资格差异；正确支持三消融的同请求名义扣量/预留，重算后只以原真实full物理外39/42+原robust coverage晋升witness。STATIC Full/A-PRED真实cold候选逐值相同；Center/NoAtt/ZOH各数学映射独立核对，A-ATT不能重新加入被去掉的终端姿态硬约束。保留原20端点、全部500原请求及原15超时，不以新行为重分类旧失败。模块成功还须新实际完整窗口搜索/主共同任务/独立执行，不能用编译或GTest替代交付。

## I/O、模型和时间

输入仍为原同request的COM NED state、physical33、实际previous `[T(N),ω_FRD(rad/s)]`、原绝对T/N和source时间/身份；variant只改变原NMPC内部预测/代价/指定终端约束。输出仍为最多4次真实收紧后的候选或拒绝，无新命令/plant/owner副作用。canonical local_ned、Hamilton FRD→NED、原synthetic epoch/50ms coarse和5ms refined源，控制/initial误差球及eta/门不变。

外层独立coverage始终使用当前完整forecast packet和完整真实contact-point物理约束。A-PRED仅将NMPC内预测ZOH，不允许把外层真实未来forecast改成ZOH来救援；A-CP外层仍评价真实接触点；A-ATT外层仍独立检查真实终端姿态/角速度安全，物理不合格必须拒绝。

## 原variant的生成数学

令 `d_k` 是request原节点，`j0=initial_node_index`。有效OCP节点 `d_eff(k)=d_(j0+k)`，仅A-PRED为所有k使用原 `d_j0`。其控制/实际UAV动力学不变。原generated path39对所有variant相同。

原canonical terminal42为 `h_full(x,a,d,p)`。原generated终端映射：

- Full/A-PRED：`h_G=h_full(x,a,d_eff(N),p)`。
- A-CP：仅36改成 `1−||(R_NDᵀ(p_G−p_D))_xy||²/.15²`，其余41分量不变。
- A-ATT：仅37/38为常数1，其他40分量不变；原终端attitude/rate代价置零。所有path约束仍保留。

STATIC时所有d_k逐值相同，A-PRED的54维runtime参数逐值等于Full。因此相同初态/previous/N/T及cold策略应生成逐值相同的真实primal；variant标签仅影响history身份，不应改变数学或qualification gate。

新增共享 `TerminalNmpcSolver::variant_terminal_margins`只实现以上原生成语义，非法variant或原输入返回false；不更改canonical模型/库/代价、solver门/迭代/strategy。内部reserved再验证使用该映射，避免A-CP的实际COM margin被错误用contact margin复核，或A-ATT被full37/38暗中重新约束。

## 同请求预留

每hold实际完整外coverage最小为C_k，原当前有效OCP名义margin为g_k，原下界L≥0。沿旧公式：`b=max(L,0,g_k−C_k+1e−7)`；旧显式增量策略仍 `L_next=b+max(b−L,0)`（仅L>0），预算最多4次，不加常数、不放宽margin/源/误差球/门。

A-PRED的g按有效held节点计算，C仍取完整forecast中的实际外物理覆盖，差值显式包含预测失配；A-CP的终端36按COM生成式，外C36仍为真实contact-point。该扣量只是候选局部构造，不是全域变化/收敛证明；每次仍以新真实solve和完整外coverage验收。

A-ATT的37/38没有可收紧的物理决策函数，预留算法保持这两个输入L原值（正常入口零），不根据外37/38扣量产生新的约束。若外真实姿态失败，仍不得消费witness；其它约束的重算可能改变状态，但不承诺能补救被移除的终端约束。直接显式lower对constant1的再验证按原生成式处理，不伪装成真实姿态约束。

这里只建立variant兼容，不以删除候选或单候选WAIT解决计算预算。先在相同原20输入/原15失败入口实际测试修复后的完整枚举；若还有真实完整超时/不可行，完整保留并另建立预算/恢复协议，不用子API成功覆盖它。失败clear history/无witness/无新command或直接plant合同不变。

## 模块、复现与验收

仅修改reservation .hpp/.cpp与solver的terminal-margin mapping/reserved-recheck .hpp/.cpp，新增 `test/contact_variant_reservation_offline`；不改主common runner、rollout、coverage、guard、baseline、共享总览计划。

新fixture先逐文件核对原longest500 request/result与archive manifest、原15 PLAN及其20输入、共同source identity。按原JSON固化原cycle/request_sequence/T/variant/x0/previous；重建原forecast时所有序列/参数/点字段逐值检查，原request JSON须字节相等。先不改core跑新Bound验收，保留原资格FAIL；再修复并在新空目录实际求解。

开发与独立Release：原15首请求的真实witness/拒绝、全原300消融请求的同序列真实求解/原20端点不删、STATIC cold Full/A-PRED逐值对照、原Full回归、非法variant/结构、A-ATT37/38不加约束、失败清history。独立Python从原公式复算所有39/42和36/37/38映射、effective节点、每次lower增量、原动态/KKT/原完整robust coverage及实际候选身份；不调用tested binary/solver。原数值预算不变。source/库SHA、命令/环境/退出码/日志及所有旧/新FAIL保存。

沿已验证工具链/指南，无新依赖：C++17、Eigen3、GTest、原acados pins及canonical generated library、Python3/NumPy。项目根配置明确传入 `FROZEN_VARIANT_CASES` 和原manifest，build/raw使用仓库外新空目录。

```
cmake -S src/aruco_precision_landing_cpp/test/contact_variant_reservation_offline -B "$VARIANT_BUILD" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DFROZEN_VARIANT_CASES="$FROZEN_VARIANT_CASES" -DFROZEN_VARIANT_MANIFEST="$FROZEN_VARIANT_MANIFEST" -DCONTACT_CANDIDATE_RESERVATION=ON -DPython3_EXECUTABLE=/usr/bin/python3 -DACADOS_PREFIX="$ACADOS_PREFIX" -DTERMINAL_LANDING_DIR="$TERMINAL_LANDING_DIR"
cmake --build "$VARIANT_BUILD" --parallel 2
ctest --test-dir "$VARIANT_BUILD" --output-on-failure
```

普通模块/回归通过不证明50ms/WCET、校准概率或实际触地；主共同执行需要独立同输入/同执行模型重新验收。real_H=0、joint EMPTY及所有禁令保持。根/包README、指南和SYSTEM/NEXT同步由主任务负责。
