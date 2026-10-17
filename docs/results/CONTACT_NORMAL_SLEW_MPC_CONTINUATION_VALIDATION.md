# 法向slew/接触速度续控离线验证

2026-10-16最新离线：法向slew/接触速度QP从原5m完整运行，事前可达候选选Tc+.50s，首触5mm/s、反弹后达到采样驻留。两份完整轨迹及311次实际采用同一，独立物理/80位KKT/原27物理回归通过；连续100ms仍未证明，原3个plant+记录超时未修复，GOAL ACTIVE。

本模块仅静态已知合成/FULL开发输入。旧捕获合同仍FAIL，新物理阶段采样条件成立而连续条件UNRESOLVED；完整目标未ACHIEVED。理论/构建先于相应代码，所有变体与失败保留，无stage/commit/push。

## 输入、算法与修复

原frozen_inputs.json含原ACK、三种旧输入字面文本、actual previous/forecast来源及SHA；原5m输入、Tc、39/42、.1N/1s/100ms/物理均保持。QP明确耦合实际推力box/slew、当前四足gap/法向速度和终端g/v/T；原固定中点不可行保留，精确有理数Farkas严格余量.011802657977957803，只证明冻结线性QP。一次计算事前全部16候选的原最大下降前缀/80位独立KKT与governed充分witness，N10..17有效，选择Tc+.50并锁定。每实际更新至多一个OSQP，不warm start/重试；不足3步只消费有来源的上一实际计划尾部。无接触力或GT终点反馈。

原空前缀实现与边界未解析的两条任务保留。边界修复只补原数值precontact STATIC/零rate/严格支持域的单调无根证明，原固定预算/深度/符号根/RHS不动；同一失败输入原15299成功步逐字节相同、下一步原事件定位通过。原27实际轨迹57数字文件SHA和27原summary对象同一，独立完整恢复重积分56085步；112数学文件输入完整，早期缺inputs_manifest/golden的失败不隐藏。

## 完整执行与独立重放

两套原5m完整最终轨迹各15550步、311采用完全相同：682文件字节相同，39求解/summary文件仅四个原计时键不同。原600forecast/全部request/38 solver（计时除外）保持；第一原ACK测量/previous/source同冻结，确认前14570步/291ADOPT同父。8 SOLVE + 2 TAIL + 10 PRELOAD；首触1015.0500000000009、5mm/s，峰值总Fn .7474249121346157N，含驻留四足总冲量 .057499963554772465Ns。反弹后采样settled_at1015.205。原capture_Tc1014.55零时间误差门仍拒绝，所有完整主GTest exit1。新首触物理窗内，但continuous_dwell_upper=.44424999999995413不排除也不证明100ms，连续/新物理完整资格false；landing_success=null。

新两轨迹和旧geometric从恢复数据独立46650步/1318首触后步/49421点通过原状态/力/能量/动量/事件预算。新状态误差≤1.399e−13、能量≤2.099e−12J；每个实际QP重建矩阵、原primal/dual/KKT和80位独立解，16候选、真实cache/尾部来源/采用全核。KKT差≤1.302e−11。1014.9s预测根的CPP/NumPy同一时间而检查预载数量差1按原1e−10时钟预算显式单列，不伪称预测序列逐位同一；实际采用/窗/速度原门仍严格。原负path495步/terminal15448步未过滤。

## 耗时与回归

所有耗时原始样本保留，单位ms；全周期包含实际plant与记录，尚不包含完整观测估计预测上游。

| 任务/口径 | 样本 | mean | P95 | P99 | max | >50ms |
|---|---:|---:|---:|---:|---:|---:|
| actual / controller_API | 306 | 0.720655 | 4.506689 | 13.482944 | 27.168438 | 0 |
| actual / through_actual_plant_and_recording | 306 | 6.629839 | 10.185815 | 19.087620 | 32.843015 | 0 |
| actual_after_event_fix / controller_API | 312 | 0.691333 | 4.234898 | 13.583635 | 24.445428 | 0 |
| actual_after_event_fix / through_actual_plant_and_recording | 312 | 6.656143 | 9.972448 | 19.553373 | 30.048439 | 0 |
| actual_after_prefix_fix / controller_API | 312 | 0.642541 | 4.006014 | 13.486704 | 25.261552 | 0 |
| actual_after_prefix_fix / through_actual_plant_and_recording | 312 | 6.633230 | 9.570304 | 19.186201 | 30.831020 | 0 |
| reproduced_actual / controller_API | 312 | 0.646239 | 4.053872 | 13.500199 | 24.726509 | 0 |
| reproduced_actual / through_actual_plant_and_recording | 312 | 6.562483 | 9.552374 | 19.142779 | 30.497717 | 0 |

上表新0miss不能覆盖父旧默认3次完整plant+记录超时/max210.708249ms，根因仍待修复。中间边界FAIL仅推进到15299成功步，另保留原失败行；其306周期未假装完整312周期。

两空目录各17控制/边界+3原数学+10时钟、旧8+新6 Python；独立全量后再30+14相关回归通过。原15550行clock与golden字节同父。原package源码/依赖未变，复用父已隔离3包build/install前缀重新colcon build/test/test-result，791 tests/0 errors/failures/skipped；这不叫新空目录package。新normal模块由两新空目录单独验证。

## 封存、失败与范围

四条case各727完整逻辑成员按原base+delta封存，全部成员逐4MiB实际写出/fsync/重读；两个最终case另同时727全恢复并独立数学重放。原27fixture完整112同时恢复；失败元数据较早111成员档案保留。所有命令、env、退出码、未截断日志、冻结模型、源码、.o.d依赖和两套实际ELF在EVIDENCE_INDEX及metadata内逐SHA。父134档案和Git保护SHA另复核；历史parent源码按各自封存snapshot，不能拿当前改后源码冒称旧SHA。

固定中点单测/status3、漏include构建、旧二进制误跑（15项、不计新17项通过）、空前缀算法、未解析边界、独立预测根计数、读者作用域/变量名、缺manifest/golden、部分失败行统计器等全部FAIL日志保留。错误独立读者源码有冻结snapshot；最终完整重放和后置回归为最终源码。旧基线/dirty/sole staged/原生产/common/所有FAIL保护，无Git写操作。

23.4s视频：`build/contact_normal_slew_mpc_20261016/video/latest_normal_slew_contact_v2.mp4`，SHA `ef94b18a043f8597f53c9b9c6a384c82db81cc4feae60f0884f8984555acf3cd`；351帧、960×540、15fps、完整解码验证，首触/采样驻留字幕按实际时间，不插值状态。仅离线实际数据回放，不是SITL/实机录像，旧视频/初版视频保持。

下一步：连续正驻留及参数外/失配验证、原3完整时限FAIL、完整观测→不确定性窗口/owner/NMPC→接触、未见独立controller/非对齐时延/完整上游、公平五运动/三成本/冻结基线contact矩阵。仿真校准不是真实安全概率，所有运行禁令/GT边界保持。GOAL ACTIVE。
