# 逐周期观测估计与可信预测处理验证

2026-10-16，GOAL ACTIVE，完整离线未ACHIEVED。仅原五development的ROS-free同步离线回归，无新calibration/未见controller或runtime资格。理论、I/O、时钟与验收见[合同](../reference/CONTACT_STREAMED_OBSERVATION_PROCESSING.md)，独立空目录构建见[说明](../guides/CONTACT_STREAMED_OBSERVATION_PROCESSING_BUILD.md)。

## 已实现与实际检查

原循环运行前装载的预测已改为：每tick只从原当前Observation更新原DeckMotionEstimator/config2，实际predict并执行原连续201点/四球build，再进入原native/Coverage/GNSS粗恢复。封存Source的旧预测只供独立对照，不参与重建；formatter只取其认证bounds/proof。原approach/coarse源、生产核心ccd7678…、冻结baseline、噪声/门限、全部旧FAIL不改。

完整3005帧的21/201均值、原四球、H0/年龄/支持计数/20端点和全部拒绝状态逐项同原；独立Python比较57545行、1611260数值，差0且整个coarse CSV字节同一，SHA66849a…。污染旧预测字段不影响输出；时钟/身份拒绝不推进估计历史。3项新stream检查、原投影1项和原DeckMotionEstimator 11项共15项通过；空目录再次构建同源码、重复上述检查和完整静态30s实际任务，也完整恢复并独立核验。重复不是新cohort。

五原任务均30s/600周期，30960实际小步、313次视觉续接后实际采用。四数字文件steps/native/全部attempts/metrics逐字节同父完整恢复全量数学数据；原源counter与误差球亦完全一致。新GNSS/阶段/非时间事件、逐周期机会与时间另行独立重算。五案各完整恢复到新目录后再次独立读取，未借原actual目录。原完整Coverage/strict Decimal/native/执行数学按字节身份复用，未谎称本轮重执行全数学。完整轨迹、误差/39/42及场景RMS/P95/max沿父同SHA派生文件交付，当前全部时间样本在all_processing_periods.csv。

## 周期与一般机会

3000决策API含原测量转换、估计、预测、连续包、一般机会、native、完整/前缀Coverage和粗恢复诊断，mean/P95/P99/max=3.136808/9.819219/10.117605/11.459049ms，0次>50ms。再计事件输出和独立actual plant评价，mean/P95/P99/max=3.494132/10.190596/10.500984/11.817168ms，0miss；均保留3000逐样本。估计/预测与连续包各自max=.031559/.284610ms，完整分位数在aggregate_verified.json。不与不同运行环境的父13.19ms作加速比较，也不是WCET资格。

一般机会使用当前实际x/actual previous，保留全部20原端点，逐值独立核验39821个eligible端点；原精确时间覆盖剔除保留，不扩H或加epsilon。60000个端点必要gap宽仍为负，原球不减：eligible表示源覆盖，不代表可达、witness或接触安全。没有激活一般窗口owner/NMPC/COMMIT；原.5m TestHeight未达到，任务均MISSION_BUDGET。接触前任务不是着陆成功。

## 边界、FAIL与复原

测量仍使用记录图像时刻body原点的exact-odometry惯性域；不包含随新actual相机重新采样的FoV/像素检测或噪声生成。CSV装载/启动/封存不在周期；原同步publish/receive不代表真实零计算延迟。非对齐compute/adoption lag、完整像素上游、连续/执行残差、未见controller和实际first-touch/rebound/finite-settle仍待验收，仿真校准不是实机安全概率。

首次CMake父作用域未导入GTest的configure FAIL及随后link FAIL、错误回归程序路径导致的包装器FAIL全部保留。最后一项未启动child，原empty log和补充退出事实保留；共享RUN launcher现会记录OSError/退出127。仅对已完整封存/实际恢复的父88MB历史日志RAM副本及本模块自身已验证数据副本回收；canonical数据和所有FAIL字节不变，缓存可按索引恢复，不假设重启存在。

RUN build/contact_streamed_observation_20261016；whole-case需父base+全部delta+manifest，metadata实际程序/生成器/配置/命令/exit/log/SHA与原输入恢复链见[索引](CONTACT_STREAMED_OBSERVATION_PROCESSING_EVIDENCE_INDEX.json)。本模块未注册包根CMake；父原代码逐SHA同一，旧33/571/604资格仅复用、不冒称新colcon。仅包README等文档同步。未stage/commit/push，GT边界与SITL、在线接管、真实动态接触、正式采集、实机禁令保持。
