# 原生图误差的状态相关间隙收紧验证

2026-10-19。新test-only数学收紧器消费调用方COM/控制/previous及deck mean，用一般yaw/实际杆臂/姿态推导四足gap区间，保留原path39/terminal42。仅更新gap相关12个分量，其余逐值不动；原0..10mm/5mm/Tc/50ms/噪声/先验/球/执行门保持。H0、未注册proof或改变保护中的生产guard，没有新的控制/plant轨迹、cal/test或未见controller。

7项新C++及原uncertainty单元/独立参考回归通过；5项Python包含坐标时钟、角速度帧及损坏证据检查。原20连续source的8020固定时刻，加20增高5m和20 clock1ms检查，共8060构造姿态（全部非执行状态）。完整C++运行exit0/2.360467s，8060均合法。独立80位区间对32240足gap全验证；原39/42另由既有独立NumPy重算，最大差3.979040e−13，所有未改分量bit同一；16124次直接扰动刚体矩阵回归无违反，采样不承担集合证明。20个增高状态全部拒绝terminal；20个非零clock数学项均核验。

构造对齐姿态中旧core完整约束通过3835点，新core4101点（增加266）；五场景原30s内构造全约束通过137/802/596/552/468点。该数字没有实际可达性、首命令、采纳时刻或连续闭环含义；另存tau≥50ms必要过滤，但仍不是窗口。source旧41.575mm失败、混合支持器7/40批次>50ms及全部旧FAIL保持。构造姿态不是投影/重置真实plant，未输出任何实际命令。

输入消费前做了两处必要修复并保留生成历史：coasting→NED的参考时钟/加法舍入计入原生误差；原source第四球NED角速度转换为core要求的deck坐标，增加原守卫旋转项和数值PAD，未缩小旧球。原夹具缺角速度转换的id43实际断言exit1保留，初始data/aligned_inputs及生成器全部存档；最终frame_inputs8060项由独立80位核精确clock/原生world误差包围、原守卫frame合同和20父源字段，最大投影/均值角速率舍入7.340223e−16rad/s。第一次CMake悬空目录链接exit1、Python测试命名冲突exit1及封存脚本初始压缩/有理数字段读取的两次exit1也保留，修复仅操作/命名，不改算法或数据标准。

154成员39028548B已literal实际写出/fsync/重读，含所有旧/新输入/失败源码和实际数据；已校验的历史输入与原成功raw仅在恢复副本中回收，原数据及完整literal不动。恢复源新构建7 C++/5 Python和原uncertainty完整回归通过；冷8060新输出所有非时间字段（四足区间及原/新39/42）同一，恢复80位/NumPy/扰动全重放的非时间报告相同。原/冷/监督均自然终态。metadata及最终凭证actual restore见[证据索引](CONTACT_NATIVE_GAP_TIGHTENING_EVIDENCE_INDEX.json)。

原单点完整调用mean/P95/P99/max=33.242290/35.514600/49.788340/84.673μs，8060无50ms超期；另记输入/child parse+math+print/压缩fsync/整个子进程。32250原/冷时钟字段保存，初始/修正输入构造及独立核验成本有各实际日志；不是完整source/像素/窗口/NMPC/采纳/plant时限或WCET。原/冷数据、源、命令/退出/log、外置位置和完整恢复见[重放说明](../guides/CONTACT_NATIVE_GAP_TIGHTENING_REPLAY.md)。完整离线Goal ACTIVE，未stage/commit/push，全仓构建/测试在完整交付门仍待验收。
