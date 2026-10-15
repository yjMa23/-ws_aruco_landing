# 共同离线任务的有限机会搜索

2026-10-15，实现前I/O与验收。复用原ContactWindowInput.maximum_opportunity_attempts=2、opportunity_search_offset及pending优先确认；复用Center原cold-gap seed/合法相邻history。只增加共同test runner显式默认OFF策略选择与完整搜索记录，不改共享控制数学、冻结baseline、原20端点或39/42/50ms等任何门。原13完整周期超时及全部历史FAIL保持。

## 问题与范围

当前三臂原控制周期13超时：FULL/TRACKING各五Center，TRACKING A-ATT ROLL/COMBINED，IMPACT A-PRED COMBINED。非延迟window数学入口原1s门不代表共同采用50ms资格；遍历全部端点和多次真实预留可能在返回前超出采用期限。本模块不修改这两个既有边界，而在共同任务显式使用已有每tick软预算，减少一次调用的未限量搜索。2次并不保证50ms或WCET，所有实测超时仍须拒绝并保存。

新增test-only CMake选择CONTACT_COMMON_BOUNDED_SEARCH，默认OFF，要求原一般端点生成与最长时域优先。开启时所有terminal任务的WAIT每tick最多尝试2个机会；COMMIT仍只重算已锁定绝对Tc，不重新选T。pending仍优先用当前反馈实际重算；搜索offset按原最后实际尝试端点推进。每tick从原源完整生成20端点，预算不是删除输入；UNTRIED不能称不可行，过期只由原物理now判断。有限wait/recovery/30s mission预算不延长，不允许长期WAIT规避失败。

Center同时显式打开已验证CONTACT_COMMON_COLD_GAP_RESERVATION，原nominal gap lower由当前已声明球/caps输入重算，合法history资格与失败清除不改。所有目标库继续独立原39/42验收；没有借seed或成本消融取消外门。三种目标库上的表现需本轮实际评价，不沿用FULL的0miss结论。

## I/O与记录

输入保持原共同5m初态、传感器/显式known输入、33物理、四球、控制误差、.05s控制/.005s独立执行及30s预算。GT仅显式离线输入/独立评价，没有新ROS入口。输出仍原WAIT/COMMIT/RECOVER/ABORT、原owner唯一命令与完整实际轨迹；增加SEARCH_ACCOUNTING覆盖本轮各规划调用，每条包含原全部20端点、TRIED/UNTRIED/NO_TRUSTED_HORIZON、实际attempt状态/原因/是否有solver、offset、attempted_times和expired_previous。明确不提供未试机会的feasible/missed/false-safe标签。

独立读者从每tick不可变source重建端点，核全部20输入未删、source/initial模型不变、最多2尝试、pending/锁定Tc与offset、自然过期及诊断身份。原完整actual/39/42/命令/cache/plant独立读者仍单独运行。不得用记录自洽替代执行验证；source、冻结baseline文件逐字节比较，任何负样本都保留。

## 验收与边界

先保存原源码/配置/HEAD/index/最新完整封存，再在新目录实施。实际三目标库各48任务→两类独立读者→相关window/已有有限预算回归→精确源码/对象/依赖/运行库与全数据封存、实际恢复核SHA→文档同步。完整mean/P95/P99/max与所有超时、每任务误差/约束/失败分类必须交付；目标为无新完整周期超时且原有效接触前采用/恢复仍独立合法，FAIL不得改断言或放门。不保证该开发域一定满足目标，失败须继续修复。

新独立调度核验至少保留20端点删减、错offset/过期、超过预算、TRIED标记篡改负例。旧默认OFF/恢复后预算行为保持，编译环境沿原pins，无新依赖。仿真校准及数据分离不改，本次同域development重放不算新heldout、不冒充真实概率。接触前结果不是着陆，realH0/runtime=false，全部运行禁令保持；GOAL ACTIVE，完整离线未ACHIEVED。
