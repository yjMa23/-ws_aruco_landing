# 分组共同双重校正：119/120，符号与成本失败

2026-10-24，4416d51之后。固定候选 **STOP**，不改分组/中点/metric/profile/门重跑，不给失败q补求解，不接完整battery/窗口/source/caltest。仅离线test-only，原P/box、噪声/频率/先验、观测/reference/版本/时钟、5mm/Tc/39或42/NMPC门保持；生产源/controller/plant未改。

## 方法与前置门

理论/BUILD先冻。新Batch仅复用相邻已验证newton/witness原语，未修改或调用旧Batch。每个current方向为singleton；future d0按sign各7个方向，按公开tau顺序固定中点query4/14（tau0.145）为唯一锚点。每组一次完整加权G的QR及三角/反射校正，不形成Gram、选行、存逆、用旧λ缓存或截负。原锚点profile与正w、raw numeric≤1e−9、同P严格点/精确凸组合L、原Interval U及运行时gap≤1e−9同尺度不变。

完整字段采用长度帧CBOR，保留失败向量、输入literal和证书。独立标准库解码检验长度/EOF/类型/有限/重复key/不定长/tag，并验证浮点与整数类型、负零、最小次正规和字符串/bool/null。前置22 GTest（10新分组/lift+12旧原语）、17 Python（9读者/codec+8合成driver）在开发/空复制源隔离均通过。六解析例35义务29合格，故意跨支持面6方向被拒，无额外锚点/逐q回退；phase、stale/乱序/非有限/期限/数值失败及高版本恢复、非法context/截断/多余输入/输出失败覆盖。

首次编译的同一行EXPECT_THROW标签错误、首次Python discovery的相邻同名模块优先错误均保留原源码/日志；只修测试排版和路径append，不调数值profile。实际输入前源/读者/编译头/ELF/ldd/文档/input/L先冻，必要新源及ELF实际复制核SHA后执行副本。

## 唯一原193六模型120

原screen SHA52e3d822…1bcec、固定L SHA408e55fc…74456逐完整P/box核同一，0新评价LP且不入producer。120全部返回，42非零锚点与72转移完成，另6零；未补求解。

| model | 非零锚点 | 转移 | 锚点QR | 组QR | 合格 | math ms |
|---|---:|---:|---:|---:|---:|---:|
| 0 | 6 | 12 | 72 | 2 | 20 | 2.233865 |
| 1 | 6 | 12 | 72 | 2 | 20 | 2.080218 |
| 78 | 8 | 12 | 100 | 2 | 20 | 7.128065 |
| 96 | 6 | 12 | 76 | 2 | 20 | 2.202991 |
| 107 | 8 | 12 | 95 | 2 | 20 | 7.383378 |
| 268 | 8 | 12 | 96 | 2 | 19 | 6.952645 |

119条非负/fullnumeric/运行时gap及固定L≤1e−7同尺度通过，max合格gap6.032879434729466e−10。model268/key[0,5,0,166]/revision21/query1（future +d0/tau0.13），锚点query4/tau0.145，原canonical物理行210权重 **−0.00020552715804606284**，该向量其余权重非负、raw numeric通过。严格拒绝并令整批invalid，无截负/重试/真实状态修改。不能仅凭此负值声称条件数、舍入根因或所有共享可行面不可能已证。

native1、资格driver/两读者exit1：math=false/cost=false/work_reduction=true/screen=false。完整父outer **39.507920ms >25ms**；数学合计 **27.981162ms**，其余全免费仍超门。余11.526758ms含parse/编码/输出/调度等，不全称IO。outer含input/output open、spawn、parse/准备/所有锚点/转移/证书/下界/构造/编码/flush/close/fsync/exit，freeze/hash/独立资格另报。每case50ms均过不等于完整源50ms。计511锚点QR/1022 Newton rhs及12组QR/72校正rhs，不伪称stage墙钟；与旧1387 QR及两次不同输出协议wall观察不是冻结公平配对性能结论。

raw699019B/SHA7ad02741ba7cd2bfe82bbaed21418d9f25b37d7d3463ef0c27f9f418a1ce5d5f。同raw开发/复制源独立报告同SHA0e8e7b1a28f01e7dd8f6bed93d88e7e595b2368b13323c9b9181d9497c807a97；执行前后保护清单核同一。

## 只读反例核验

0新LP/map/QR：原完整P+unitbox的精确Fraction公式显示，假想正部λ的U−固定L=0.00020584929985035998 >1e−7，简单截负仍不合格。该记录的锚点可行见证在失败q上的L比固定L低1.2778518569040726e−8；不据此推所有共同点不可能。

再只读旧平方根raw（SHA8979c08f…bb2aea），逐literal核同一P/q/revision/clock，其原model268/query1全正乘子/完整原残差/可行下界通过，固定L gap2.9977623030914085e−10。因此此q已有紧非负证书，失败不代表原问题无证书。旧成本STOP不回填，旧证书未进入runtime，无旧或新native重跑。

筛选后新增5只读真实投影，24796B/SHA68fccd42f626d8f7b60f332afa00e48b0dd6115e7944a362ab0cf04580bb7d93夹具保留失败/锚点/同q旧正证书、固定L及成本。另先合成复现读者把bool False当revision0的漏拒，再仅加强int类型门；同raw加强后报告逐字节同SHA，未改数学/结果或重跑native。复核再以原20方向结构的合成成功路径复现漏检process退出/冻结状态，仅增加native exit0与protected不变的成功门；数学/成本字段分别保留，同一actual raw最终报告仍同SHA，无真实重跑。最终开发/隔离22 Python全过，C++仍22。AGENTS要求的新目录全仓三包build/test/test-result全0，791 tests/0 errors/0 failures/0 skipped；14固定VRX资产先核Git tree/blob，无运行节点，不替代standalone。

## 完整目标边界

未算本候选完整连续窗/实际延迟后长度，不以静态39.507920ms扣旧理想窗或称当前可达/可采用。原110−假定50=60ms不足Tc100ms；旧另160ms理想窗/假定50ms后110ms及旧实际source193288.105586ms后0不回填。完整phase→coeff4→cap/product/RHS→current6/future14因果源init/update/长失效reacq/所有必要支持/连续包络/实际输出50ms仍未验收。

原约5m/30s/5mm/Tc100/39或42/NMPC门下真实发布/交接/命令采用/plant接触、反弹、连续驻留恢复、未见controller/失配非对齐/五场景公平全未完成。全部旧失败/输入/基准保留；不以长期WAIT/拒绝COMMIT/安全退出替代成功，不启动SITL/Gazebo/在线/实机/Land/Disarm。唯一入口NEXT；已停止配置不能仅调profile翻案，复用已验证原语仍需不同算法的前置合同及有限新门。
