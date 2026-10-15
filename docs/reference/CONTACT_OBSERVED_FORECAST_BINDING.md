# 观测forecast来源身份一致性

2026-10-13，修复前冻结。Source::forecast令request.trajectory.provenance=OBSERVED_CANONICAL_EXACT_ODOMETRY:<episode>，但packet.artifact_id=SIMULATION_JOINT_EPISODE_SUPPORTED_GRID；原candidate必须逐字段相等，故同源201点还未入guard/solver即InvalidInput。旧20/五任务未达terminal，不能把其数据PASS当作这个接口已通过。

修复仅在共享forecast构造处使用同一episode来源身份，统计artifact SHA/qualification/proof、原四球/均值/全部stamp/H/epoch/sequence、33物理和所有门不改。artifact_id用于该trajectory trace身份，统计集合资格依旧由独立hash/domain/guard校验，不把字符串当证书。旧failed request/source单独封存，不更改或将其重分类。

先实际负例：原adapter及固定原five source中first accepted frame，显式offline current COM=current mean+(0,0,-.202)、velocity=current mean、hover及原非零执行误差；固定原完整1s T，对Full要求原必要空集，不允许metadata前端拒绝；Nominal要求真实solver_called，所有raw/coverage/deadline FAIL保存。该fixture不推进plant、不替换原5m任务输入、无着陆/真实概率声明。修复后新空路径同源复测、独立复算request/node/packet/tube与旧39/42，确认除artifact_id外源与旧失败一致。相关已有source/adapter映射及直接guard/候选回归归精确snapshot，不使用旧binary扩大新资格。realH0/禁令保持。
