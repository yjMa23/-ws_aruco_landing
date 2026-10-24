# 已置位且已屏蔽异常下零邻点的逐位等价完整执行合同

2026-10-25，拥有/参考重叠唯一执行26.455644ms>25停止后、实施前冻结。本次不改拥有/线程/重叠安排、QR、原P/q/rhs/box、误差球或门限，只考察向外邻点原语中明确可证明等价的一种零输入路径。原固定ELF/输入/失败保留，不重跑它挑快样本。

## 当前本机事实与范围

当前固定x86_64/GCC11.4/glibc2.35环境，已留libm.so.6完整SHA及nextafter反汇编：零分支0x2d170..0x2d190构造朝目标符号的最小次正规数，执行SSE mulsd以置denormal operand、underflow、precision状态位，不写errno，再返回构造值。非零次正规路径另可能写ERANGE，不能沿用零路径处理。父最终1100证明中仅严格正权重乘零A/rhs就保证至少39948次源级零邻点评估；不承诺编译后libm实际调用次数，不含初始/试算/strict/native认证/物理参考，调用数不是耗时或性能资格。

## 等价判据

现有normal内部整数推进保持不变。仅当输入binary64幅值位型为0（含±0），且本机CSR满足 `(csr & 0x1932)==0x1932 && (csr & 0xe040)==0` 时，返回朝指定±∞的相同最小次正规位型。0x32是已置denormal/underflow/precision三个状态位；0x1900是三对应屏蔽位；0xe040要求原RNE且FTZ/DAZ关闭。原mulsd在此不会触发未屏蔽异常，所有可能新增状态位已经置位，不改变errno/x87状态，故整数返回保留全部可观察浮点状态和结果。不是只检查C++ FE_ALL_EXCEPT：它未必包含denormal位，也不是忽略已置位但未屏蔽的重复异常。

任何状态位/对应屏蔽位不足、其他舍入、FTZ/DAZ、非零次正规/边界/NaN/Inf均保留原std::nextafter；不手工raise异常，不改CSR/errno，不用缓存结果跳过应触发的SIGFPE。固定libc/架构以外禁用此新增路径，回标准库；不添加运行时调参或未证兼容层。最终安全仍为全部原非负权重/rhs/box残差逐步向外认证，返回位型完全相同，不减少外包宽度或截负。

## 验证、完整门与停止

先对±0/两方向、全部64个CSR状态组合、四种舍入、FTZ/DAZ组合，比较原libm与新原语的结果binary64/完整MXCSR/errno及x87状态。状态不足必须回原路径；用隔离子进程分别取消denormal/underflow/precision屏蔽，保留既有已置状态，确认与原调用一样SIGFPE，不能用错误无异常快返回冒充等价。原所有指数边界/随机bit/NaN/Inf/normal及区间认证、旧源/旧安全门/拥有生命周期和参考失败前缀回归、两树隔离构建及全仓791必须过。

然后冻结源码/ELF/库/input/flags及所有旧保护身份，唯一新必要事务。原SHA407112a9…ff0ca、275/P/105486行/spec/171观测/版本/噪声频域物理先验/旧参考、origin1009.65/[155,160]ms、12owner/24/1100/550保持。原726全部非计时字段/类型/binary64须同，617负项证明、upper77/native26/lower12/phase10、7530分解/11329试算和native/raw/POINT/MIX/物理包络/原完整200cell参考全部重核。全局1e−9/连续50e−6/5mm/.5mm/upper129/native30/完整core25ms和父450ms/CPU1s父3s不变，两复制Fraction+80位完整报告一致。任何异常等价、数学、几何、完整成本失败STOP/CLI锁定，不调条件/掩码/平台/线程/安排/精度/门限重测，不接完整源/cal/controller。算法失败非物理不可行证明。

当前完整26.455644ms仍差1.455644ms，postjoin1.070502ms即使免费仍25.385142ms；不能只省输出。零调用数和旧libm有异常置位工作只说明明确可消除的重复义务，实际节省未知，只能由一次完整含准备/全部查询/strict/主线程参考/包络/编码实际flush、父导入/DOM/fsync/退出的事务证伪，不能以微基准/只报kernel/删初始化或慢样本宣称25/50ms通过。

通过也仅必要开发，后续完整六轴200cell新窗、原因果源初始化/更新/长失效重捕获/全部支持包络编码实际输出观测→发布50ms、真实交接/命令采用/可达性、原约5m/30s/5mm/Tc100/39或42/solver/接触/GT合同、实际命令plant接触反弹连续驻留恢复及五场景/独立未见controller/失配非对齐/公平baseline仍须独立验收。新完整窗/发布交接采用未执行null，旧110−假定50=60<Tc100，source/adoptable/fullgoal=false；仅离线，不SITL/Gazebo/在线/实机/Land/Disarm，不push/reset/clean/删证据，不以WAIT/拒绝COMMIT/安全退出代成功。

## 当前验收状态

唯一完整27.268933ms>25失败并停止，不调条件/掩码/平台/门重测。候选数值函数不变，仅实验根CMake显式启用编译域宏，默认路径恢复原neighbor及原owned程序的生成代码；所有原输入/冻结ELF/失败与小回归保留。详见[验证与证据](../results/CONTACT_ZERO_NEIGHBOR_EXECUTION_VALIDATION.md)。
