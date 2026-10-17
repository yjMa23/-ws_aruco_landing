# 实际采用命令的首次接触、反弹与驻留失败

2026-10-16，完整离线未ACHIEVED，GOAL ACTIVE。本轮只验证原静态/FULL known-synthetic development输入的ROS-free实际执行；没有将观测源转标known，也没有解除任何运行禁令。[理论与I/O](../reference/CONTACT_ACTUAL_COMMAND_CONTACT_CONTINUATION.md)、[构建](../guides/CONTACT_ACTUAL_COMMAND_CONTACT_CONTINUATION_BUILD.md)、[证据索引](CONTACT_ACTUAL_COMMAND_CONTACT_CONTINUATION_EVIDENCE_INDEX.json)。

## 结果与验收

从原5m初态连续执行273次POSITION、18次真正绑定采用的NMPC及20次显式POSITION续控，未注入nominal末态或GT终点。原Tc=1014.55s不变，原20ms POSITION握手/ack不变，续控结束仍固定Tc+1s。首次物理接触为1015.3136605033707s，发生反弹；最长满足原驻留采样条件的片段82ms<100ms，故主GTest退出1。分类为ORIGINAL_WINDOW_MISS_AND_FINITE_DWELL_NOT_MET，landing_success恒null；不能称着陆成功或任务资格通过。

原完整固定偏置对照在原Tc处最小gap=9.72989278297795mm，与候选逐步预测一致，但1s末仍151.05480099185825mm、没有接触。新反馈与它从原初态至POSITION握手结束1014.57s的全部contact步字节同一，273次native请求CSV亦同一，prefix SHA1303e229…、native SHAb411659c…。首个governed续控命令也同一，修复效果来自其后的相对间隙/速度反馈，不能用首条输出冒充完整闭环。wn=8rad/s、.1N及1s在实现前记录，不因驻留FAIL再改参数。

首轮原native14.803820375204086→11.64165170520544N超过3N增量，evaluator正确拒绝。该原实际状态/request/previous已冻结并先做精确反例→边界修复测试，再从5m完整重跑。新实验所有POSITION实际采用经过同一原box/dt-slew及向内一ulp检查，原native算法/请求不改；NMPC绑定命令不做事后投影。原生产核心、原common harness、冻结baseline、所有旧FAIL均保持。

## 独立物理与收敛

固定偏置和新反馈两份15550步整任务分别完整恢复到独立新目录，再由Python从原最初13维状态推进；C++next不作为下步oracle。重新计算ADOPT/hold阶段的actual previous、源与采用身份、actual omega跳变冲量/功、原39/42、接触力/积分、最早closing事件、反弹、驻留及全体周期。新反馈另核当前显式预测source/point与相对反馈公式；控制器不读取Fn、contacted或settled。原接触数学源SHA78c1acd8…未改。

新反馈237个首触后宏步；最大状态/力/积分误差为1.651e−13、1.411e−11、4.826e−14，事件误差1.741e−13s，能量/线动量/角动量残差均在原预算内。最小signed gap=−3.60616028e−5m；原path39负值154步、terminal42负值15109步全部保留。触后原precontact gap门与柔性压缩的冲突仍按原值交付，未删负值或宣称触后零违规。

首次impact proxy与全过程四足reaction impulse分栏在actual_contact_diagnostics.json，后者含接触预载/支撑，不可当首次碰撞冲量。驻留仅为小步末端采样评价，不是连续区间严格证书；事件所在宏步的计时细节不能支持100ms连续资格。本例最终82ms片段不含首触步，故该限制不改变FAIL结论。

同一实际hold时间表从原初态另作h/2、h/4重放，共93300个完整小步，无controller重跑或搜索。原能量/动量/local-error及收敛门通过；主步到h4的最终位置差≤9.918e−11m，速度差≤1.100e−9m/s，总normal impulse差5.793e−11Ns、首触时刻差2.229e−11s。两分辨率仍有反弹、驻留失败。完整CSV/summary逐成员实际写出/fsync/重读SHA后封存，不以最终状态表替代全轨迹。

## 耗时与构建复现

原50ms控制门保持。新反馈312周期API mean/P95/P99/max=0.585369/3.242956/12.759628/24.500633ms；计至实际plant/I/O结束为6.245354/9.300778/18.503905/30.234953ms，两者0miss。分阶段与全样本在独立报告及原CSV，原固定偏置312周期亦单列。known预测预先装载/生成，不含像素、噪声、6DoF估计等上游，不能与上一观测模块拼成完整链路耗时，也不是WCET。

第二空目录按保存的完整-D配方实际构建三个目标，5项原失败/新反馈边界测试及3项原接触数学回归通过；完整静态任务再次退出1，精确复现相同首次接触/反弹/驻留FAIL。681份文件（含600原source及完整两种步文件）逐字节同一；39份完整solver/summary除列明的elapsed/backend/cumulative request/export耗时字段外全部一致。完整恢复数学按数值文件身份复用，未冒称第二次全数学重执行。新目标未注册包根CMake；父包33/571/604属于原源码资格，不冒称本轮新colcon。

所有旧新FAIL包含：初始浮点边界、原native增量拒绝、固定偏置NO_TOUCH、新反馈与空目录复现的驻留FAIL、读者NumPy bool导出错误、复现比较器遗漏cumulative耗时键、空间守卫封存失败；均按原输入/源码/binary/命令/日志/退出码留存。当前空间回收仅为实际恢复核SHA后的自身重复数据，完整canonical、原暂存计划、dirty和冻结baseline不动。索引列出base/delta、字面metadata及缓存恢复helper，缓存不代表完整档案。

## 未完成范围

当前观测联合球的一般鲁棒捕获集仍空；本静态显式已知源不能代替观测→窗口→owner/NMPC的闭合。仍须实际首触窗口/执行残差与连续驻留资格、动态/五运动/三成本和冻结基线公平接触比较、独立controller cohort、非对齐时延、包含像素生成检测等完整上游及必要消融。仿真开发/校准不是真实安全概率；SITL、在线接管、真实动态接触、正式采集和实机禁令保持。
