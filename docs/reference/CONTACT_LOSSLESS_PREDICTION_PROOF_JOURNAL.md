# 因果预测证明日志的无损编码

2026-10-19，编码前合同；标量核与194前缀现已实现并通过独立表示/数学/后置GT核验，完整源验证尚待完成。完整Taylor源已通过数学/GT，但source时限失败；同基逆复用已按负试验拒绝，不继续调该策略。此模块只改变记录的表示和搬运，保留所有原证明、轨迹字段、失败、输入、模型调用和预算，不以删日志或只计CPU制造通过。

## I/O与格式

stdin仍为原逐行JSON观测，时间/坐标/单位/因果顺序全部不变。默认stdout逐行JSON保持；仅新增显式开发模式 `--current-state-taylor-cbor-proof`。输出首先为8字节ASCII magic `CPJCB001`，随后每条记录为1字节tag、4字节little-endian无符号payload长度和payload；长度必须在1..16MiB。该上界须先核覆盖冻结原流最大记录，超界安全失败，不截断内容。

| tag | payload | 内容 |
|---|---|---|
|0|nlohmann CBOR对象|bootstrap、cap、RHS、支持、phase及其它全部数值证明|
|1|原JSON字节，不含行尾|setup、frame、frame_timing、summary等实际轨迹/计时记录|

采用已安装nlohmann_json3.10.5内置CBOR，不新增依赖。证明对象若有非有限浮点，编码前只按原JSON dump语义转null；其它类型/值不变。默认JSON仍走原路径。规范定义为decode后的完整JSONL必须逐条等于同一对象原dump，包含原行尾和字段顺序；不能抹去原JSON已保留的异常、status、无效dual记录或reason。解码器tag0使用相同nlohmann解析/序列化，tag1逐字节恢复；所有物理时间和H_s必须完整保留。

## 边界和安全

魔数、未知tag、零/过大长度、截断头/体、非法CBOR/JSON或记录类型不符均拒绝，保存已收到的原始前缀及原因。不得补字节、补timestamp、跳过失败记录或当成完整流。原求解失败/超时语义、初始化/prime、频率预算/噪声/5mm/Tc/39与42维约束不改。记录编码不更新估计器、source资格、控制权、previous command或plant。

原生source through-frame-flush计时包含本周期所有证明编码/写出及帧flush，不能只测CBOR函数。collector按长度搬运tag0原bytes，保留完整压缩日志；仅为轨迹和计时消费解析tag1。另存原样周期样本和父接收/压缩/写入结束计时，写出/最终close/fsync边界明确。source测试不是像素/窗口/NMPC/采用/plant的完整50ms验收；不得隐藏初始化、compression、最终收尾或deadline miss。

## 验收与恢复

先单元测试全部数值/嵌套类型、负零、非有限→原null语义、empty/边界值、所有坏帧拒绝。独立重建reader须检查完整字段和原时间白名单，不仅检查摘要。对已合格194前缀先冻结ELF/输入/协议，保留全部37112记录；解码后所有非计算时间字面完全同原，全部新计时tokens另存。再执行原独立数学/后置GT回归；原默认JSON入口不得改变非计算时间结果。

前缀有效且有实际成本收益后才做完整3005默认/编码模式、数学后GT/全H0审计、隔离构建/重放及实际恢复。恢复必须真实写出/fsync/重读校SHA，原始二进制/解码流不能无凭证回收。记录在不同介质的cache/链接必须有持久恢复入口，不能假定/tmp或RAM跨重启存在。不生成新cal/test/controller或登记源；若仍时限失败，保留负结果，另处理真实数值/初始化和联合连续窗口，不搜索codec阈值/噪声参数。

实现前补充：日志对象必须含字符串record，tag与上述四个轨迹类型严格对应，不接纳CBOR binary/discarded等非原JSON值。先用不构造DOM的SAX检查最大64层容器深度及有限浮点，再解码，避免坏日志触发无界递归；原冻结流另核最大深度。writer仅修改自己的记录副本，将原JSON语义的非有限值转null，不动模型。tag1要求原canonical dump字节；解析失败或EOF不修改上一条已输出记录。仅magic后干净EOF在framing层可返回结束，source完整性仍须由调用者检查setup/frame计数/summary，不把空流当任务通过。

完整源执行前存储补充：空间不足时，新完整decoded可按既有冷流方案持久保存为已冻结旧完整JSONL base加逐记录的计算时间literal覆盖层；仅允许既有显式时间键白名单，所有物理时刻、H_s和其它字面必须完全相同。原生decode时同时形成实际完整decoded文件及覆盖层；native encoder从完整恢复的decoded再生wire，并按同一preset1流式压缩，必须与原wire压缩bytes/SHA完全相同。先实际写出/fsync/重读恢复decoded与wire并核SHA，才可回收自己的重复/临时新输出；旧base、原始输入和全部FAIL不回收。源码、ELF、converter、覆盖层、base身份、准确命令、退出码与恢复凭证必须持久封存，恢复命令显式物化完整文件，不能把/tmp存在性或逻辑链接冒充交付。此存储过程不进入native计时，完整收尾成本单独记录。
