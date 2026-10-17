# 冻结Singer的前瞻联合校准与独立测试

## 问题、I/O和边界
继承CONTACT_SINGER_PREDICTION_SOURCE完整合同和其prospective_protocol.json SHA 3ef3a3265eb446d5b4837476fac10d439a07a2a677aab53d84c6586991d4b873，冻结T=.25、j=.02、原config2姿态/接纳，全部development scales不变。当前仅显式离线仿真，不发控制/不推进plant/不启SITL；GT仅sensor_generator生成带噪观测及独立评价。producer独立进程输入只有对齐observation CSV，不接收GT/profile/score或artifact。Sensor generator和evaluator可以读取只读canonical_profiles.csv（父原五development episodes），这些运动参数不进入producer。
输入cal每scene99共495、seed=1210000000+sceneIndex*100000+replica1..99；test每scene100共500、seed=1310000000+sceneIndex*100000+replica1..100。controller1410000000命名空间100seed仅保留，本模块禁止生成。五scene/profile、原噪声std(.01,.01,.015)m/.003rad、exact-image-time-odometry、20Hz/30s/601tick、原15s loss模式均保持。每seed std::mt19937，首原uint32%31为dropout phase；其后每tick按原顺序生成6个bounded uniform噪声，不按available跳过采样。Python用RandomState的同一MT19937整数流独立核全部观测/可见性，GT解析式与四元数运算另核，比较预算3e-12仅数值重放，不放宽任何门。
输出每episode全部601观测/元数据、所有valid起点21格完整p/v/a/q/w/alpha预测、全部21格四通道误差（含unsupported）、支持/失效/接受计数、完整timing和命令/配置/日志/退出/SHA。联合事件事前规定21格，201点连续均值是冻结Producer内部确定性计算，不是本模块事件；grid_export只记录本实验实际评价的完整21格，明确不宣称重新验收201连续域或控制采用。原Producer仍原样计算201点，计算成本计入，不把结果改为CA或丢接纳帧。H保持0，新的统计artifact描述finite-grid simulation joint event，不能与旧proof混用或称真实安全概率。

## 统计与时序冻结
同原supported：valid且UPDATED且age<=1e-9、init/reinit/rejection后接受计数>=20（missing保留计数）。每episode最小支持fraction .50。误差四通道是p Euclidean/m、v Euclidean/(m/s)、SO3测地/rad、w Euclidean/(rad/s)。每scene正scale[21,4]从冻结父development选定均值直接读取。score_i=max_{所有supported起点,21格,4通道}(error/scale_scene)。每scene校准99个score取rank99=max，b_scene=q_scene*scale_scene，全局b=逐坐标max_scene。alpha=.01、rank99、支持门及测试门不变，不回看旧held-out调参。
必须完成全部495cal、逐case封存/实际恢复/独立重放，再冻结calibration_artifact.json及SHA、封存/实际恢复此artifact并独立核rank/bounds之后才允许生成第一条test观测。后续test100/scene每episode joint所有supported点均在global b内，scene empirical coverage≥.95，每episode支持≥.50。不改cal artifact/model/scales/seed/noise/门；所有test FAIL保留。coverage是本仿真经验结果；99%有限样本解释只在episode exchangeability和同源假设下，绝非真实安全概率。不把test变好当source/连续/全执行资格，尚需单独登记/验收，H0。
每scene每tau四通道交付supported/all-valid count/mean/RMSE/P95/P99/max、每episode score/最坏点/四通道违反与分时域覆盖、无效/不支持和恢复分类、全部逐帧耗时及mean/P95/P99/max/50ms。GT误差只用于离线evaluator。校准artifact和test结果是冻结字节，失败不能重拟合或换seed。

## 可恢复存储与完整证据
当前空间不足以同时保留全部raw展开，使用纯字节可逆codec封存每episode的完整实验I/O，无数值截断。每case所有文件按相对路径排序构造literal tar（普通文件、mode、SHA、byte count），tar长度为8的倍数。令u为little-endian uint64序列，d_i=u_i（i<20），d_i=u_i xor u_{i-20}（i>=20）；把d字节矩阵[N,8]转置为[8,N]后LZMA preset3。文件头SJCLZ001 + uint64原tar长度 + 32字节SHA256原tar；解码逆transpose，再按offset20,40,80,...做prefix xor，得到原u；严格核原tar长度/SHA、每member size/SHA/type/path。整数XOR/字节置换无损，独立原字节SHA比较，既不依赖浮点重算也不替换失败输入。
codec只在旧development字节上验证/测大小，不能选择任何模型或统计参数。每case归档写入/fsync/重读SHA后完整实际恢复到新目录、每文件fsync/重读，再独立从恢复观测重建Singer平移/预测/误差/score和原raw比较。只有成功且全字节一致的自身scratch/restore缓存才回收，manifest明确archive/member/原路径/SHA/实际恢复凭证。任何工具/模型/支持/coverage FAIL的原case展开保留或按完整literal档案恢复，不删FAIL字节。原所有dirty/staged/baseline/FAIL/archives一律不动。
新档案优先HOME；若空间低，允许本用户新建/var/tmp同名persistent store作为第二位置，完整绝对映射/SHA写入索引，不用RAM作唯一副本。保持保留空间，ENOSPC也须记失败和原部分文件，不用空exit当0。恢复只需Python标准lzma/tarfile与已有numpy，不依赖原数值libm重算。whole cohort不是同时全展开；逐完整episode有界实际恢复，不能假称全数据同时落盘。

## 实现/验收
两个独立空目录C++17构建新sensor_generator与grid_export；原Producer/Filter/估计器/stream/控制/plant代码均不改。先在原五development完整重放，grid_export的coarse.bin与父原源字节同一，验证输出精简只影响记录201内部字段、不影响21点/元数据，所有timing边界另列。C++/Python新测试覆盖角色/seed/profile/格式拒绝、codec随机/长度/损坏/路径/真实数据roundtrip、rank与joint事件及sensor RNG，失败完整保留。前瞻每episode一次正式生成/预测（非择快）；第二独立构建在同一已冻结观测重放，全部预测与支持元数据字节同一，成本另存，独立数学重放全部病例。完整495/500数量、支持、覆盖门独立退出码，不把工具成功当统计PASS。原8source+7Singer+两套4stream/11估计器及相关独立数学、父隔离三包791回归；源码/依赖/ELF/环境/命令/日志/退出/SHA与所有新旧FAIL封存，独立review。

完整goal还包括一般窗口/四态/NMPC、未见controller、非对齐/上游、执行/失配和公平contact，本模块不替代它们。原Tc/39/42/50ms/52mm旧球/5mm空集/禁令/GT保持，GOAL ACTIVE，无stage/commit/push。
