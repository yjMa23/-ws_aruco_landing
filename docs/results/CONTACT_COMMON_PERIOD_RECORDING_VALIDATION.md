# 共同任务结束周期完整记录验收

2026-10-13。只资格化显式known-synthetic/FULL原48输入的接触前执行、恢复和本次完整周期实测；GOAL ACTIVE，完整离线阶段未ACHIEVED。[契约](../reference/CONTACT_COMMON_PERIOD_RECORDING.md)与[构建](../guides/CONTACT_COMMON_PERIOD_RECORDING_BUILD.md)先于实现。新开关默认OFF，原输入、模型、控制数学、门槛、冻结baseline和旧封存保持。

原组最终恢复ACK直接退出，25个结束当周期未计时；旧17,034周期的完整50ms资格已追加撤回，未补造旧耗时。新组在空目录实际2/2 CTest退出0，直接独立全量重放退出0，另独立逐tick审核全部17,059周期连续、唯一、无遗漏。补测是相同输入的新实测，不能计为新held-out样本或替代旧FAIL。

| 本次实际计时边界 | count | mean ms | P95 ms | P99 ms | max ms | >50ms |
|---|---:|---:|---:|---:|---:|---:|
| 完整controller周期，含25最终ACK | 17059 | .333308 | .195615 | 10.405726 | 42.327485 | 0 |
| window API | 525 | 8.995130 | 26.001279 | 30.732299 | 41.882285 | 0 |
| solver API | 500 | 7.011721 | 21.415422 | 26.436823 | 34.771742 | 0 |
| backend | 500 | 6.533251 | 20.782110 | 25.558771 | 34.010578 | 0 |

正常timer仍在controller/native/owner/采用/深复制/小记录后、下一actual ZOH之前；恢复入口包含原授权20ms缓存切换。任务后大型JSON导出单列，不计入该控制API边界；这些known输入不包含观测估计器及预测生成的全链耗时。已因模型或其他原因停止的early出口只补记录，不覆盖原失败原因。小once对象没有owner/plant引用，不能生成控制或推进物理状态。

实际176,712小步、450terminal、125恢复采用/1,200恢复步、4,275候选状态；500求解诊断全部raw0。全组25 RECOVERED_NO_TOUCHDOWN、15 PRECONTACT_MODEL_LIMIT、8 BUDGET_EXPIRED。恢复原path门负样本0；正常native/不可行场景49,890负样本、15未提交碰撞trial和全部旧超时/恢复FAIL保留，不能称全任务39通过。

完整旧档案SHA逐字节核验后，5,707个同名新旧raw文件比较：4,661相同、1,046不同；3,600共同输入、48实际轨迹、48native输出及15未提交trial共3,711物理文件全部逐字节相同。不同计时、诊断及event完整保存，没有替换或修改旧失败输入。独立source最大差2.220e−16、plant1.421e−12、metrics7.276e−12、nativefloat1.788e−7、reference2.220e−16均符合原界。

defaultOFF/ON各3精准GTest通过，独立计时脚本确认漏记、重复、乱序被拒绝且51ms超时保留。实际454源码snapshot、780编译依赖及10运行库SHA保存；本次只是测试runner改动，不扩大此前安全包571或观测消费者资格。

RUN为build/contact_common_period_recording_20261013：actual/independent命令、env、退出码、日志SHA、源码、库、48行误差/约束/失败与192行各边界耗时、请求SHA及周期覆盖核验均保存。持久标准档案97128712B、SHA f8c3bacd4e6f31d092ce964bab9fa4ad3790897f54f911e583a63f0f8572346c，含1606完整payload及4661原档案精确member引用。原档案SHA再核验；union manifest全部6267文件实际同名写入与重新读SHA通过，其中raw5707完整恢复，旧档案字节不改。附加metadata档案保存封存后的日志、恢复验证和最终报告。

所有actual足隙仍正，actual_touchdown=false、landing_success=null；本结果不是着陆、冲击/反弹/settle成功，也不是WCET、PX4或真实安全概率。观测20任务未到接管高度、统计宽球空捕获、剩余19未采用raw4、必要消融及真实命令接触续段仍未验收，原运行禁令保持，无stage/commit/push。
