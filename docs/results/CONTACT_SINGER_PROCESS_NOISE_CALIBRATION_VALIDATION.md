# 选定 Singer 过程噪声 Producer 与校准流水线验证

后续接线增补：2026-10-18：新g=.005源的独立offline joint tuple已登记。原Producer的H0/均值/支持门不改；新派生Packet仅在原age0支持集合及全200个5ms cell运动门通过时为条件H1。两套实际完整3005 development帧保持原coarse/dense/meta/summary四文件逐字节同一，1997起点/401397派生点经共享guard接纳，独立SciPy/原201球逐点核验max差8.881784197001252e−16；其余H0不补值。原共享guard在新tuple同一Packet上退出1已保留，登记后两构建各5项通过，原Packet二进制/身份JSON逐字节同一。旧源/guard/trajectory/rollout/candidate/window/Producer相关105项、全新Release工作区3包build/test/result共791项通过。完整源码757成员、两份输出各7成员已封存并实际恢复，从恢复读者重放一致；只回收自身已验证重复export缓存，旧证据/FAIL/baseline不动。

这只交付源资格与共享forecast接线；Runtime/ObservedNominal/Known重标/非age0/非对齐和执行资格继续拒绝，所有旧tuple/floor、39/42、5mm、50ms、Tc与运行禁令保持。单元窗口20次仍为原ROBUST_GAP_NECESSARY_SET_EMPTY，无命令或solver诊断；固定新球最小41.575mm>5mm，不称完整任务或着陆成功。原30秒任务的两次视觉失效触发5m粗恢复符合原合同，本轮没有改其恢复高度/门或延长旧预算。完整观测→owner/NMPC→接触、5mm可行性、未见controller/非对齐/像素上游/公平contact仍待完成，GOAL ACTIVE、landing_success=null。

下文原H0/未登记措辞指原Producer与当时捕获；新的派生offline tuple以SYSTEM14.79为准，旧统计源/数据/资格记录不改。
当前完成状态：2026-10-18最新完成：g=.005固定495校准与500独立预测测试及两个全量原始误差审计均结束；五scene各100/100 joint inside、全部支持门通过，统计FAIL=0。artifact da020f2b…5dc67a未改，test index SHA e5f96d2e9870e68174ac86e597b27d9db83b9a05c6cb5658a27ed809e988d692。313例四进程完成后，同一原驱动恢复并按原seed顺序汇总全部500；原监督继续完成raw500和结果封存/实际恢复。原handle4476、36447均已终止，不再poll/重启。完整耗时账本实际读取995病例两构建的1195990帧成本，逐项与原receipt一致，按串行前缀/四并行/串行续接分组；源码和两账本封存/实际恢复，并由恢复读者重新核SHA/全部统计与超时身份通过。该统计只适用于canonical exact-odometry、有限episode/201格/原支持集合；不是未见controller、真实安全概率、完整上游或WCET。Producer仍H0/未登记，5ms连续条件数学不自动给H1；新球最小41.575mm仍超过原5mm必要半径。完整观测→一般窗口→四态→NMPC→接触、未见controller/非对齐/完整上游/公平contact仍未闭合，GOAL ACTIVE、landing_success=null；全部原门/FAIL/GT及运行禁令保持，无stage/commit/push。

下文为各次构建/运行捕获记录，旧运行中或未完成措辞描述当时状态；当前以本段和SYSTEM14.78为准。
## 结论与范围

截至2026-10-18，原development构建、回归、独立重放与封存恢复结果保持。原495 calibration已完整结束：五scene各99、全部支持门与逐病例实际恢复/独立重放通过，原批次退出0，完整索引SHA为`e7b08b5a1613285e79d306aecf926ceea8bdde9ecf50251fca73e93d406b1e47`。rank99 artifact SHA为`da020f2b387ec39bfebaac7d4099ac5bc864f79dc43ca6589e073ecd375dc67a`，两成员355,592B literal已实际恢复。新增独立495原始误差核验退出0（545.539250s），五scene rank99及804个全局界与原结果一致，结果自身封存并实际恢复后才启动固定500 test。500 test仍在运行，尚未完成全量测试及独立原始事件核验；H0、未登记runtime、landing_success=null、完整GOAL ACTIVE。

这些结果验证development均值源、495校准统计及其独立原始误差一致性。固定500 test尚未结束，H=0，source_runtime_registered=false；没有运行controller或plant，landing_success=null。有限仿真统计不代表真实安全概率、连续时间覆盖、执行资格或窗口可行性，不转移旧49.232mm球、不覆盖任何旧FAIL。

## 接口和假设

Producer逐帧读取严格递增的同一episode观测：图像时刻、相对位姿、原机体位置、可见标志和identity。其内部执行冻结的原6DoF观测估计与接纳状态，平移只替换为选中的 `g=0.005` Singer滤波；姿态、角速度和角加速度保持原输出。Exporter另行解析`split/scene`作为数据组织标签，但不传给Producer模型。代码没有GT/profile/未来输入、控制命令或plant接口。

每有效帧输出21个50 ms锚和201个5 ms稠密均值；每帧同时记录原状态、age、accepted count、support、`H=0`及分段耗时。模型假设是原五个canonical development scene、20 Hz、30 s、原接纳/噪声/失效合同和image-time对齐观测。这里没有生成新场景或更改原输入。

验收标准是：3005帧及所有原有效/无效、接纳、支持状态逐帧一致；冻结g=.005选择输出的21点均值逐浮点相同；独立SciPy/SO(3)重建所有201点最大差≤`2e-9`；两个独立Release构建的非计时输出逐字节相同；全部结果能从字面档案真实恢复并核验成员SHA。C++回归另验证g=.020父Producer仍与原Singer输出一致，姿态/角通道不变，identity/时钟拒绝不消耗滤波历史。

## 实际验证结果

development观测CSV的SHA-256为`08615019eb2c1993fdece5937a5d425cf27a550add0a5144a5ee3577422e4a08`，source proof为`c70fab895cc89c5a50222d88d0a47b0d54df5ff480223b1c91211ef1d16c9af5`，父manifest为`554a08fa1edccb92f78508061dd86d747a5b0b121862b91b2a945c7b7fee9306`。被冻结的g=.005筛选预测文件SHA-256为`47071c5d57b66dcf1906cc2780d26ad718988498f84728bf0e9d85395f1a407c`。

两套独立Release中的测试各2项、均通过。两套`process_noise_source_test`和`process_noise_source_export`二进制SHA相同，分别为`7b7c9af4edf15e0d1b484a8196e4164b37ff2c3b610044af4032e66053516330`和`9b8f4743153a8deb5708ba54e91b460c00b6e119fa22e45298372e8c24e80b70`。

两次export各处理3005帧、2727个有效起点、57267个粗点和548127个稠密点；1997个supported起点按scene为398/399/400/401/399，五scene每个episode都超过50%支持门。与冻结筛选输出的1,145,340个粗点浮点值全部精确相同，最大差为0；独立SciPy/SO(3)重建的548127个稠密点最大差为`2.220446049250313e-16`。primary/secondary的`coarse.bin`、`dense.bin`、`frame_meta.csv`和`summary.json`逐字节相同，时延CSV按预期单独保留。

每套3005帧through-output统计如下。它包括本离线CSV读取/解析、Producer、均值写出和成本记录；不包括传感器生成、像素生成/检测、视觉与上游同步、controller、plant或真实周期调度，不可解释为完整闭环50 ms资格。

| 构建 | 阶段 | mean ms | P95 ms | P99 ms | max ms | >50 ms |
|---|---|---:|---:|---:|---:|---:|
| primary | input parse | 0.003015 | 0.004947 | 0.007653 | 0.015938 | 0 |
| primary | Producer | 0.246783 | 0.295630 | 0.374927 | 0.499251 | 0 |
| primary | through output | 0.271260 | 0.326707 | 0.427029 | 0.545960 | 0 |
| primary | through cost record | 0.272410 | 0.328016 | 0.428578 | 0.548273 | 0 |
| secondary | input parse | 0.002782 | 0.005157 | 0.006996 | 0.035978 | 0 |
| secondary | Producer | 0.246613 | 0.298050 | 0.416469 | 0.520653 | 0 |
| secondary | through output | 0.269534 | 0.329439 | 0.467866 | 0.576930 | 0 |
| secondary | through cost record | 0.270564 | 0.331214 | 0.469178 | 0.579097 | 0 |

两套development输出共10个成员、195,061,089字节，封存在`build/contact_singer_process_noise_calibration_20261017/development_exports.literal.tar.xz`，归档SHA-256为`b3b9257be206d8446f5c0413fa4f8c7f5dd4b998200c014a69ceea8145a5c5a5`。全部成员实际恢复至独立目录、fsync、重读并逐字节/SHA核验；之后从恢复副本再次执行独立重放，结果相同。

## 2026-10-18 五场景完整流水线与协议冻结

生成器仅在原development seed上验证，primary/secondary共10次601帧输出，与冻结原CSV各scene子集逐字节相同。两套generator ELF的SHA-256均为`fdb12ed22f962621f79b8c42ef29f7405145d55f2ce862cac5237635817a3f78`。两个构建及实际恢复副本独立导出的五场景`201×4` scales文件均为`d267e04589359c93ea670cc9bc40b51ca202e4bf34cb4b50304e8bc2e5ee5d22`；每坐标有限且严格为正，support为398/399/400/401/399。独立传感器最大差`2.220446049250313e−16`，重新构建KF/预测最大差`1.326716514427062e−13`，稠密Singer/SO(3)最大差`2.220446049250313e−16`，均低于原`2e−9`数值核验门。

`run_episode.py`在原五development sensor输入上，实际运行两套exporter、核全部coarse/dense/meta/summary字节、独立保存所有valid/unsupported起点的201×4误差，再完整封存和实际恢复复算。五病例共135个literal成员、raw tar `217,507,840 B`，档案总计`70,174,192 B`。每病例原始和恢复缓存只在完整写出/fsync/重读SHA及独立结果逐字段一致后回收；当前完整数据从以下档案恢复，不能将receipt当payload：

| scene | 支持起点 | literal档案SHA-256 |
|---|---:|---|
| static | 398 | `635bb128c932efa0fc52e27ccd5803d4cc9850b674b5a952c9ab1e8a977800da` |
| constant | 399 | `68f9bcc36c798b6614a12718079861599a850deeb784437decc91595ad6c65d2` |
| heave | 400 | `a98092f46697b92e96fc42226735649842eddac0adadf4d31b3e74d36b5abb91` |
| rollpitch | 401 | `432406604894a632bf539ac4ab1695fc33bca9d62a1645ddbf591e354fa8661d` |
| combined | 399 | `bbddd99ac1dd70f8672d7d9deb36c819a7683fc8c74f3ef4fc871a2d4a07a1c7` |

每套新流水线共3005个完整帧cost，所有原始样本及聚合统计在`development_pipeline_timing.json`。两套through-cost-record的mean/P95/P99/max分别为`0.263468/0.311661/0.459577/0.566033 ms`和`0.268886/0.314038/0.496116/0.569950 ms`，均0次>50ms。五病例包含两次独立误差评价、literal压缩/全恢复、第三次独立重放、记录和缓存回收的外层完整进程wall为`25.587222/24.908003/24.826727/24.453989/24.189770 s`，不能把这些离线成本称为controller完整上游周期或WCET；也不覆盖旧23次同步输出长尾FAIL。

最终统计/流水线保护12项、两套Producer各2项、原流式观测4项+估计器11项各两套、复用literal codec4项均通过。覆盖原seed身份/唯一性、rank99、全部201×4联合事件、95/100覆盖边界、所有episode支持门、冻结前cal/test拒绝、test封存门、已有输出保护和源码/运行依赖SHA变化拒绝。没有重跑全工作区colcon构建；此前全工作区ENOSPC失败不改为PASS。

前瞻协议SHA-256为`a513534ec76f673410b599828853cc51c3f14bc510e091bb075f178ad505cd4d`，冻结184源码/合同、58运行依赖、两套ELF、profiles、development尺度和seed/工具链。原195成员协议literal SHA `25b1a52f5cd14d8a33422bd163aa4a0acd110557c90af1ae2d994dc10cc07c71`已实际恢复后才生成495病例。当前校准artifact及495独立原始误差结果均已封存/实际恢复，500 test由原顺序进程按这些前置门启动，artifact禁止改变。工具链与所有原开发/操作FAIL仍按原索引保留。

模型的development 50ms最大位置误差仍为21.715703mm，高于原5mm必要余量；冻结校准流程不构成原窗口可行性证明，不能据此开放一般窗口或COMMIT。

## 保留的失败与下一步

所有首次失败及修正后的运行记录保留：两次编译接线错误exit 2；首版clock测试错误假设初始化状态而exit 1，修正为双Producer历史对照后通过；独立reader首版把CSV列数读成30而exit 1；一次未缓存SciPy矩阵指数的独立重放被中断exit 130；优化reader后原始与真实恢复副本上的独立重放均exit 0。失败日志、命令和退出码均在证据索引列明，未覆盖输入或删除FAIL。

新增保留的失败包括：development reader首版只读601帧、随后误用全局tick、随后误读全局timing frame三次exit1；一次zsh保留变量导致退出码包装失败；误选恢复目录exit1；统计聚合误将支持失败吸收到5个覆盖失败额度的复现exit1，按原合同修正后12项通过；相关stream回归因项目根目录已有受保护dirty CSV而拒绝exit1，改为空工作目录后4+11两套通过，原dirty文件SHA保持`66849a504907f8bb9065392c0c9170564d3dc5c234e0e0c7de2f2c5173ce2440`。所有失败命令/日志/退出记录均保留；没有替换失败输入或放宽门限。

固定500 test及其完整独立原始事件核验尚未结束。development 50ms位置误差21.715703mm与原5mm必要余量的兼容性、完整观测到接触闭环、未见controller、非对齐/完整上游与公平contact仍未取得资格；待验收工作见[下一步计划](../plans/NEXT_DEVELOPMENT_PLAN.md)。完整离线GOAL ACTIVE。

2026-10-18补充：[独立原始误差读者](CONTACT_CALIBRATION_TRACE_AUDIT_VALIDATION.md)已完成495全量score/rank99及804全局界核验，退出0；结果literal已实际恢复并逐成员核SHA后才生成500 test。它直接读取literal errors.bin，不以原score作为统计输入；病例本身此前逐一实际恢复，本次统计核验使用内存解码。完整500核验仍未结束。校准完成元数据检查命令退出0，原184/58及读者9项SHA、实际恢复成员和Git保护均核对通过。

完整命令、配置、环境、源/二进制/输出SHA、失败日志和实际恢复凭证见[证据索引](CONTACT_SINGER_PROCESS_NOISE_CALIBRATION_EVIDENCE_INDEX.json)。


2026-10-18并行执行修订：用户要求加速测试，已按[执行约定](../reference/CONTACT_FROZEN_TEST_PARALLEL_EXECUTION.md)启用4个独立病例进程；调度前186例完整，保留下一例1610100087给同一原驱动，余313例并行。原驱动PID794375/start78347503在调度期间为T，只有当前原子例自然完成后才派发；没有启动第二个cohort。进度读新RUN/state.json（原test_state在恢复前不推进），新handle4476，原顺序handle36447/监督783203继续持有。并行结束后恢复原驱动、由原代码有序汇总全部500并执行独立raw500核验；不把当前部分病例称完整通过。原184/58/读者9和artifact冻结SHA保持，统计FAIL与操作FAIL不覆盖、不重生成。所有原始wall样本保留，但并行资源条件单列，不用于串行基准或50ms控制资格。调度保护4项及实际恢复源码的同4项均通过；新源码/协议11成员literal已实际恢复/fsync/核SHA。GOAL ACTIVE、H0、landing_success=null，所有运行禁令保持。
