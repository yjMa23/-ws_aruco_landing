# 完整P持久对偶LP内核与原193固定120验收

本检查点止于90fbb91。后续唯一完整电池STOP见CONTACT_PERSISTENT_DUAL_LP_FULL_RESULTS及SYSTEM §14.138；原120通过不回填成完整源资格，当前唯一入口NEXT。

2026-10-23，承接943c8a1的合成API/原模型读者检查点。正式test-only事务内核、静态驱动和独立读者已实现，唯一原193固定120小屏通过。完整2182/1088/15340电池尚未执行，因果源和控制器均未接通；这不是源50ms或着陆成功。

## 实现及拒绝边界

只复用旧Problem类型和Interval头，不修改共享预测源/NMPC/plant/默认入口。每完整key分别懒建support/phase原生LP，保留全部原A/b/unitbox。same-A刷新b目标，prefix在已有box后追加physical列；A任意位、维度、坐标或非前缀变化重建。每q实际solve、fresh严格非负w及完整原模型残差证书；原row dual重核fullnumeric<=1e−9。零q没有native调用、也不声称非空。phase严格全行点或含向外S_I的正下界，否则UNKNOWN。没有clip、旧λ/逆复用或备用求解器。

revision严格增加、query必须当前版；同步/构造/solve/读取/认证后都核steady绝对期限。乱序、错版、异常、部分更新、超时/失败均令事务失效，更高revision重新同步才恢复。固定公开profile/ABI、真实<=100迭代及sticky callback门保持。静态驱动每q/phase有1s拒绝门；这不替代完整电池每帧450ms或源50ms门。原basis和实际面列表均输出，slack不伪造为物理面。

静态驱动读取原joint_case及单EOF，保留同输入/原q/版本/参考时钟；这些历史RHS的顺序重放不证明新的原因果phase→coeff4→cap/product/RHS→current6/future14源已实现。独立Python使用原完整模型、Fraction和逐nextafter重新核B/C/U、phase S_I/D及原numeric/计数/期限/映射；screen的L仅沿原固定独立点，并逐全P/box重核，不从producer point取L。

## 开发与等效隔离测试

开发和复制源/25匹配头的等效隔离构建都通过2套CTest：23 GTest及11新Python。覆盖n2/n7、正负/scaled方向、重复和改q、真实b更新、box后追加、A位/坐标/维度改变、零q、phase非空/空/UNKNOWN、严格符号/全行/区间溢出、错版/乱序/期限、实际求解失败后更高revision恢复、profile拒绝、完整schema/EOF、hash/时钟/非有限/次序篡改及实际输出失败。原21 Python也在开发/隔离通过。没有共享代码变更，不借此前全仓791结果代替本模块验证。

首轮20/21通过，错误测试要求每个公开基都恰含n个物理面；两个退化方向实际含slack。原内核保留raw及不完整面列表是正确行为。原测试源码/失败日志保留，只修测试假设，新增非退化角点及实际失败/回调核验后23项全过；未放宽任何数学或求解门。驱动首轮通过后补强零q/类型拒绝及输出错误返回2，再完成最终开发和隔离测试；所有旧输出均保留。

## 唯一原193固定120

先冻SCREEN_REPLAY和49文件/实际ldd依赖闭包，再实际运行一次。原6模型0/1/78/96/107/268、120当前/未来方向完整P及q不变；预先只读原275模型/当前raw/3850端点身份和全部120固定独立L，0新LP。native退出0，114真实solve+6零方向，120原始非负证书/全行numeric均通过。独立读者退出0、120/120紧致性通过，max gap=1.8199987524003536e−11，原1e−7 max(1,|L|)门不变。

raw828585B/SHA9c30b95c7243a4355f9c3a5803506bb56c5a08a8d62fee3c8748d4bab1bd2a80；独立报告75092B/SHA8f740877c9ec2993c7952fe9443f4b6e4188876206030fa677cb756cf7c3b9fe。49冻结文件和全部实际运行库前后不变，原profile、旧API cost位回读FAIL及原历史失败不回填。无需重跑这个小屏。

本次math11.386674ms，完整父outer33.243934ms（输入open、spawn、实际parse/验证/同步/构造/查询/JSON编码/输出flush/close/fsync和child退出；不含父冻结hash及收据后处理）。独立读者6.419298642s另报，不加到native CPU/wall中。该小屏不含完整冷启动/1088phase/15340支持、观测构建、收缩依赖、连续包络、发布/交接/命令采用，不是50ms源或正式80%成本配对。

model107旧微负失败对应的三个未来方向保留为15160B真实已见回归夹具，原完整P/新raw/固定L均在夹具中；2项纯Python回归在开发及隔离通过，拒绝微负w/伪造区间，无新增native或oracle。它只能标记为已见回归。

## 证据与后续边界

RUN为`build/contact_persistent_lp_core_20261023`；最终completion SHAad942b48266536f7792d67269286618971e2e141c435048cd64dc5e49851f53f列出12模块文件身份及上述收据。完整原始证据持续保存在build，未删除或覆盖；本检查点不另称新归档或实际archive恢复，已完成的是显式依赖的等效隔离构建。旧API封存包仍保持原SHA。系统动态库与既有大输入按精确SHA外置。

下一仅按NEXT冻完整电池的独立历史身份/有限L银行合同并完成reader与异常测试，再运行一次原2182/1088/15340及450ms门；未过不得跑三对成本、窗口、新源或cal/test。原160ms理想窗/假定50ms后110ms、旧source193288.105586ms后剩0不变。源50ms、真实可采用且当前可达的窗口、原初态/30s/5mm/Tc100/39或42/原NMPC门下实际命令plant接触/反弹/连续驻留恢复、未见controller/失配非对齐/五场景公平均未验收。H_s=0/adoptable/source/fullgoal=false，只有离线。
