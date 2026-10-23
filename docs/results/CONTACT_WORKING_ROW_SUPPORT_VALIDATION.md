# 固定工作行六方向：证书通过，完整成本失败

2026-10-23，HEAD174a906后先冻结[理论](../theory/CONTACT_WORKING_ROW_SUPPORT.md)和模块BUILD再实现。只新增test-only模块，生产源、旧solver和原失败夹具不改。该候选已停止，不能追加3850、接源或更换seed/encoding/计时方法重试冻结门。

## 原输入与独立证书

保留原193完整275模型/105486行、最终RHS和unitbox。六个固定新方向取原.16s/d0/+1各axis已证gap最大者，model为0/1/78/96/107/268，原query为550/552/706/742/764/1086；这是已见development回归。仅最终版本current六支持的显式行ID作seed，不使用早一版coefficient事件、旧乘子、旧数值解或同基逆。工作行数10/10/55/10/54/57。

每query重新解受限LP，raw负乘子严格拒绝；全物理行数值筛选、零映射、单位盒残差向外上界均现场计算。独立Fraction读者重新核完整矩阵、版本、原exact可行witness和gap，而非把数值primal称作已证下界。该witness仅供独立评价，producer输入不含它。

首次六work数学通过：5项仅子集成功，pitch完整行违反8.270934482870155e-5>1e-9，原失败保留并实际完整回退一次。随后三对成本也各自实际重算。全部7进程42结果/42 timing/7 summary、46后端尝试、4次pitch现场回退完整保留；其余三次pitch是full对照，不能计为fallback。全部最终raw非负且满足原gap≤1e-7·max(1,|L|)。42项最大gap7.622494207e-8（full z/model78），work最大1.074542728e-8（roll/model107）。

## 冻结完整成本门

三对顺序full/work、work/full、full/work已在执行前冻结，每对work≤80%full，必须全过。每次均冷启动、相同六输入、真实回退、必要输入读取/hash/校验/LP/全行/证书/JSON flush/父close/fsync/子进程退出，不删样本。

| 对 | full outer | work outer | work/full | 80%门 |
|---|---:|---:|---:|---|
| 1 | 17.801807ms | 17.532403ms | 98.486648% | FAIL |
| 2 | 17.585339ms | 17.516410ms | 99.608031% | FAIL |
| 3 | 17.405011ms | 17.533874ms | 100.740379% | FAIL |

完整outer从runner函数内协议读取前计到子进程退出、输出close/fsync后；父Python解释器/模块启动及收据自身写入不在此层，另有命令wrapper完整wall，不能混用。静态输入准备、旧oracle独立验证、因果初始化/更新/重捕获以及其余查询/控制链不在小屏成本内。

独立互斥分区均值full→work：solver_call2.550898→1.107618ms，全行检查/证书.423046→.202156ms，native摘要前11.014547→9.145715ms；outer17.597386→17.527562ms，仅改善.40%。outer residual6.582839→8.381847ms抵消内部收益；本机有timeout轮询等待机制，但未逐阶段计时，不能唯一归因或事后扣除。完整A/b回显是本屏诊断开销，原实际source并非此表示，不能直接外推编码收益。

数学读者含成本终态exit1是预期成本FAIL，数学pass=true；不是遗漏任务、数值失败或物理不可行证明。严格STOP_FIXED_WORKING_ROW_SCREEN_COST_FAIL。

## 窗口、测试和恢复边界

六点不更新完整连续窗口。旧已证理想[0,160ms]、假定50ms后110ms≥Tc100ms保持；原193实测完整source288.105586ms后剩0。新增3850查询仍须在线实际取得，不能把旧oracle或六点wall当完整源。源/实际可达采用/接触驻留/完整goal均false，H_s=0，无新cal/test或源登记。

新29 Python测试、隔离6套GTest（含新7组异常/回退测试）通过；覆盖非有限/负乘子/错版本/非法或重复ID/缺帧乱序/过期/solver失败/超时不可采用/损坏证书。原共享源码未改，旧相关GTest一并运行。首次准备测试路径错误和开发GTest宏同一行编译错误边界保留；后者最初原日志只存在工具输出，未伪造为归档原日志。未做新全仓colcon或正式controller/五场景资格。

351份payload+MANIFEST共352文件/16196954B已真实写/fsync/重开并核SHA/size/mode。主包2090260B、SHA ab11e13d9b8751b3f7d1fa956391182dbae8a36936c74ee23a13137e63b475e3；全部七raw在包内。旧大矩阵、point报告/raw和33MB capture按exact-SHA外置声明，系统工具依赖另列；不是干净机资格。包内PRESEAL主状态文档不可回写；封包后final_decision/最终复核/本结果以根EVIDENCE_INDEX索引。

实际恢复小源码链及恢复的私有库另行隔离configure/build/ctest全部退出0，6套51例通过；未补原源码或vendor，351 payload前后SHA/size/mode不变。此步骤未执行真实六query/source/reader/GT，也不重试成本候选。恢复后构建收据为postseal证据，系统依赖仍取当前主机，不宣称干净机复现。

下一只审计实际251源的必要证明payload、模型/RHS版本生命周期及冷初始化/重捕获预算，再先冻联合支持/必要证明成本设计。原193即使proof_record+journal全部免费仍242.381264ms；全部QuerySlot免费仍79.269569ms。禁止把改JSON或单一后端微优化称作50ms解决方案。完整观测闭环、未见controller、失配非对齐与五场景公平目标仍待验收。
