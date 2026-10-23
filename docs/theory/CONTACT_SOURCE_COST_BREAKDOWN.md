# 固定251帧因果源成本侧账

本诊断承接 SYSTEM_OVERVIEW §14.128，只剖析现有 lossless/current-state-Taylor 源，不改变物理模型或引入算法候选。完整离线目标、50ms门、原初态、物理门和控制资格均不由本诊断放宽。

## 输入和数值不变量

唯一真实输入为 contact_lossless_proof_source_20261019/inputs/frames.json 的 episode0、tick/id 0..250，共251帧。保留100帧冷启动、193目标、200..246失效、247重捕获和250重建。原输入SHA为658647d5600a9eaa2eb9bd4fcce577280bd896348e3bbe628bbeabf0fa09128e。只取数组前缀，禁止快照热启动或删慢帧。保持 --current-state-taylor-cbor-proof、原proof节奏100/300/400/600；193仍proof=false。

生成独立测试驱动，只将EOF合同从原五场景3005改为episode0/tick250/frames251；原驱动和ELF保持原样。250/252、乱序、重复时钟、非有限观测和无效重捕获必须拒绝，不得把旧驱动的不完整流异常当作251成功。新驱动摘要应为251帧、ready121、轴初始化7、yaw重捕获1。

所有算术、LP、原约束行/RHS/稳定单位盒、噪声、频域、先验、容差、迭代限制、证书、顺序、重试和失败记录保持原样。不新增193证明事件。先运行关闭细分计时的251驱动，再运行相同驱动的计时版本；二者必须分别与原流前缀逐条有序、非计算耗时字面一致。原前缀截止frame_timing id250，共42101条。只允许原20项明确计算耗时键的数值字面不同；H_s、time/origin、所有身份/版本/status/failure/计数和物理数值不在白名单。原归一化前缀SHA为f994b4903208db9d32c7f668c35c95a6117e5f96d6b0956487473095f2574835。未知字段增删或记录变化立即失败。

## 测量构造

仅在冻结源的隔离副本加入RAII侧账，不修改生产源。使用steady_clock整数纳秒、嵌套作用域和调用计数，逐帧保留完整树。树节点记录inclusive与直属child之和，其差为exclusive residual；跨层inclusive禁止相加。构造成本在调用点包完整对象初始化，不能只量构造函数体。旧结果已有的prepare/solve/certify、scan/pivot/basis等耗时可作为明确标记的嵌套指标，不能与新父项相加。

固定分项覆盖：parse/校验/重置、append与观测双面生成、Axis初始化/forest节点/FixedLeaf完整构建/QuerySlot建立及prime/nominal拟合、contract系数支持/RHS生成与应用/phase、全部当前p-v-a支持、QuerySlot检查与证书/Session回退/后端抽基与prepare、Session cache/factor/scan/pivot/certify/native后端、参考合并与200cell连续包络、证明记录构造、journal规范化/编码/写出/flush，以及frame_timing自身flush。记录实际支持/缓存/回退/后端/失败/prime/变动行/包字节等计数。没有单列的工作留在父residual，不伪称I/O。

原through_frame_json_flush_s起于getline之后，止于frame输出flush之前的原测量点，不含frame_timing自身输出；保留此字段。新增完整帧侧账止于frame_timing自身flush结束。侧账保存在内存，EOF后单独写入文件；其编码、写入和fsync成本单列并由外层总wall覆盖，不插入原wire。getline等待、启动、终结/销毁与侧账落盘不混入原字段。

父进程沿原CBOR收集方式保存全部wire，运行时只解码trajectory包，避免在线解码证明改变反压。增加read/wait、压缩/write、trajectory parse、snapshot、最终close/fsync等互斥阶段侧账。外层启动collector至完全退出，涵盖最终报告/CSV/sidecar写入；重叠的父wall、子wall和CPU不求和。实际观测发布→窗口→交接→NMPC→命令采用仍未测，禁止设为零。

## 验收和停止

1. 构建前冻结原源/输入/依赖SHA与本理论/BUILD；执行前再冻结生成源、ELF、collector、reader与完整命令SHA。
2. 原→control→profile全部42101条非计算耗时记录字面一致；摘要、251侧账身份/完整性、树包含和非负性独立通过。失败保存最小首差异，停止归因及推广。
3. 独立读者不导入producer或collector，重算所有251帧、冷启动100、193、失效/重捕获及全部>50ms样本；禁止只报ready、核函数或均值。计时器的开销由control/profile对照披露，不宣称profile性能代表无侧账性能。
4. 此轮只定位一个实测主要成本，至多据此提出/实施一项最小改动。禁止重启固定K6/三段Bernstein、失败单调dual缓存、同基逆矩阵或无限参数/求解器搜索。若数值身份或账目失败，先修诊断；若候选没有实质端到端改善，保留反例并停止候选。
5. 50ms周期门仍适用于每一个完整样本，包括初始化、超时和重捕获。任一超时即不合格。旧源已失败，新3850端点支持尚未在线计算，本诊断无论归因结果如何均H_s=0、source_gate=false、full_goal=false，不接正式cal/test、不声称可采用命令或着陆成功。

独立读者还应核对完整包数/字节、计时白名单不屏蔽物理字段、损坏/缺帧/非有限/负时间/嵌套重复求和拒绝路径。所有失败、原始输入与历史证据保留。
