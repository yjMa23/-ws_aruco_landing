# 选定过程噪声预测源的离线资格接线

## I/O、前提与边界
输入是已逐SHA认证的原canonical图像时刻观测(20Hz、30s、NED/FRD、exact odometry)；g=.005/T=.25 Producer保持原6DoF门、均值和H0输出。新增派生Producer返回原Frame和另一个只供OFFLINE_SIMULATION_JOINT的Packet：仅原valid/UPDATED/age0/accepted>=20/support及200个全5ms cell运动域通过时，派生四channel H=1。原Producer自身H0不修改，runtime/ROS/非对齐/执行资格仍为空。

前置事实绑定：a513534e…cd4d原495/500协议与两独立raw审计，artifact da020f2b387ec39bfebaac7d4099ac5bc864f79dc43ca6589e073ecd375dc67a，原完整test index e5f96d2e9870e68174ac86e597b27d9db83b9a05c6cb5658a27ed809e988d692、SOURCE_TIMING_LEDGER完成凭证、PROCESS_NOISE_CONTINUOUS_ENVELOPE的已实际恢复数学。所有201×4原球逐binary64复制，不按场景/测试输出缩球，旧artifact/proof/floor保持。controller保留100seed不生成，已看cal/test不用于选择模型/参数。

离线调用方须先核原完整源/协议/ELF/输入及资格/derived proof SHA；编译身份只标识已认证进程边界，不是密码学签名或输入合法性证明。生产者不读取profile/GT、未来观测或独立评价。相对位姿加图像时刻已知机体位置的原虚拟惯性观测合同保持，不虚称像素闭环。当前raw Producer和所有原统计档案保持，四个共享guard/trajectory文件添加独立tuple后，其工作树SHA会有意变化；历史184源以已封存实际恢复快照为准，不再声称修改后仍同一。

## 连续与运动域推导
复用CONTACT_PROCESS_NOISE_CONTINUOUS_ENVELOPE的原50ms粗cell曲线、201实际锚、5ms条件传播和200个全cell充分门；不把SO3重基为另一个均值模型。派生Packet只发送原201锚和其原球；区间消费继续由共享ContactPredictionGuard/ContactCandidateRollout按原真实全运动界与时误差传播，不插入新线性均值或延长H。

canonical五profile的全时域真实界用Decimal70独立解析：speed≤sqrt(vx²+vy²+vz²)+|Az fz|，acc≤|Az fz²|，R=|Ar fr|、P=|Ap fp|，omega≤R+P，alpha≤|Ar fr²|+|Ap fp²|+RP，逐场景严格小于原2/5/3/1；不是将GT相位/速度送进控制。资格是固定模拟201联合格事件+真实运动假设下的连续数学消费合同，不是实船概率或全域形式化浮点证书。

## 共享接线与失败处理
新tuple独立绑定artifact/qualification/proof和四个全局最小球(41.574988864853495mm、0.11989290353566628m/s、0.017066594689297117rad、0.04533633961407236rad/s)。旧52mm及旧Singer门均保留。shared guard仅给新tuple开放显式offline joint；Known、Runtime、ObservedNominal、交叉tuple、缩球、非age0和超H仍拒绝。trajectory仅增加同proof的estimated-nodes字符串，不将known_synthetic置true。forecast把实际当前state/actual previous/generation透传，保留全部20原endpoint；原39/42、5mm、50ms、Tc及安全门不变。

验收先保存旧guard对同一新源Packet的实际拒绝、源码/ELF/原Packet字节，再登记并在同一输入上通过。普通C++覆盖身份/时钟历史、原H0/新H1分离、域/非法末端、所有201原球、旧proof交叉、0球/Runtime/Known/ObservedNominal/非对齐拒绝；actual shared guard、trajectory/general input及candidate仍按原半径门排除，不把WAIT叫着陆。两空目录实际构建/完整原3005 development帧，原coarse/dense均值字节必须与冻结Producer相同；逐原帧/201球独立重算并封存/实际恢复。相关旧guard/trajectory/Producer/source/window回归及文档同步后交付。接入完整5m粗恢复/任务/owner/NMPC/独立接触、未见/异步/像素上游/公平矩阵仍必做，GOAL ACTIVE。
