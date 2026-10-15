# 控制器开发的独立规范仿真观测源

2026-10-13，编码前冻结。目标是为观测安全接近和缓存恢复提供独立development数据，不能借旧五held-out或原calibration调控制器，也不能在实现前读取新的controller test。该模块不改估计参数、不重新拟合统计球，不宣称controller或真实概率资格。

输入为现sensor-only canonical五profile、原33物理、30s/0.05s/601帧、exact image-time body odometry、bounded uniform三轴位置sigma=(.01,.01,.015)m和旋转向量sigma=.003rad。每轴noise=sqrt(3)*sigma*(2*(raw_mt19937+.5)/2^32−1)，先抽dropout_phase=raw_mt19937 mod31，再按原draw顺序每tick六draw。短/长loss保持tick%300的120..128与200..246、每31周期丢前两帧，不能为提高可行率改noise/dropout。静止、匀速、升沉、rollpitch、combined的原canonical参数完整继承prospective generator；GT仅传感器仿真和独立评价。

预注册五个development种子1100000001/1100100001/1100200001/1100300001/1100400001，各一episode，split=development，episode前缀controller_development；与原120/995所有development/calibration/test种子及身份必须无交集。该数量只用于开发接线，不能估计正式成功率。新独立controller test在完整控制协议冻结后另预注册/生成。全部新输出到新空目录，旧数据/FAIL/冻结baseline保持。

输出config/episodes/observations和用现DeckMotionEstimator的已选inertial config2得到的predictions/origin_gate；原21点0..1s和所有invalid/unsupported行保持。config独立声明source role及旧canonical配置身份，不复制旧source_config_sha来冒充原995输入。完整每tick输出与C++工具argv/env/exit/log/source/library/input SHA保留。

复现验收包括：实际新Release工具生成5×601=3005观测并replay；独立重算mt19937 dropout/noise生成及刚体truth，仅独立评价器访问truth。核对所有canonical参数、旧noise/时间/缺失模式、全部种子/身份分离，逐值检验旧估计器复现和支持门；旧legacy generate三个源文件逐字节回归。新21节点导出及四统计球使用须先完成domain等价/原artifact SHA/连续推导核验，不能直接拿旧五test derived-proof标签为未知来源授权guard。原artifact及realH0/runtime/execution=false保持。

后续接近模块复用原native、RelativeDescent的原速率/高度、39连续coverage；候选采用前按原控制绝对/增量界并扣同一current/previous误差球，不能放门。H0启动只记录既有initial-cache推进，不授权新下降/不重置actual；warmup原long-loss2s内无合格源则有限abort。新fresh源生成当前.05s及原H内contingency，非法/空/过期不补stamp/mean；旧缓存只消费此前独立完整覆盖的未到期区间并核实际state落入tube，长失效到期有限RECOVER/ABORT。规划/保留未使用的完整候选与所有负样本；完整共同窗口/终端与接触续段仍按GOAL验收。
