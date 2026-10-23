# 冻结误差流独立统计核验的构建与执行

理论合同为[CONTACT_CALIBRATION_TRACE_AUDIT](../reference/CONTACT_CALIBRATION_TRACE_AUDIT.md)。实现位于`src/aruco_precision_landing_cpp/test/contact_calibration_trace_audit_offline`。只新增Python独立读者及测试，不修改正在运行的184个冻结源码/合同、58个运行依赖、cal/test生成器或artifact计算程序。

依赖为现有Python3.10标准库及原`contact_singer_calibration_offline/literal_codec.py`（其无损编解码内部使用现有NumPy1.21.5）；独立统计用struct与Python标量运算，不导入原episode evaluator或joint统计函数。不新增库、不运行ROS/SITL/在线/实机。所有临时/输出目录均在`/home`项目RUN内。

先执行纯单元测试并保存命令/退出/日志；单位夹具仅是非注册的误差格式样本，不生成新的calibration/test传感器数据。随后按原次序：固定495结束→`freeze_calibration.py`原artifact封存及实际恢复→本模块`--role calibration`对495个literal误差流核验→仅通过后执行原500个test→`--role test`对500个literal误差流核验。任何非零退出保留输入/输出并停止后续生成，不覆盖或重生失败seed。

从仓库根目录，设置`TMPDIR`为原RUN的tmp、`PYTHONDONTWRITEBYTECODE=1`、`OMP_NUM_THREADS=1`、`OPENBLAS_NUM_THREADS=1`。独立读者参数必须包含`--protocol`、`--artifact`、`--artifact-receipt`、`--cohort-receipt`、`--case-index`、`--role`及不存在的`--output`。cal/test数量严格495/500，不提供缩小cohort或换seed选项。原`run.py`保存完整argv/env/cwd/退出/log SHA。

读者只读取持久literal档案，从原manifest核成员身份；原/恢复缓存是否存在不影响读取路径。全部原误差和预测仍留在原literal，不复制或删除大数据。实际核验结果连同源码/命令/输入SHA进入独立证据索引，并以原无损codec封存和实际恢复核对；原calibration证据索引仅增加独立核验指针，不改原分数、档案或FAIL。最终同步SYSTEM、NEXT、handoff和相关构建说明。单位通过或原495未完成都不能称本模块实测完成。

## 原活进程的顺序续接

RUN为`build/contact_calibration_trace_audit_20261018`。`freeze_reader.py`必须先验证最终10项单元测试、五个原development literal误差流全部4020个maxima逐值一致，冻结读者/顺序执行器/合同/codec SHA，封存并实际恢复核验。`continue_frozen_cohorts.py`只等待指定原calibration PID及`/proc` start ticks；启动时必须核实际argv为原`cohort_runner.py --role calibration`。每次等候都重新读取真实进程身份，不用state/lock文件代替活性；PID复用、命令变化、缺失退出证据或原calibration失败均停止，不重启、不换seed。

原进程真正结束且外层exit0、495完整收据和索引SHA通过后，执行器只按以下顺序运行既有冻结命令：原`freeze_calibration.py`→本读者calibration全495原误差流核验→核验结果literal封存/实际恢复→原`cohort_runner.py --role test`→本读者test全500核验→test结果封存/实际恢复。每一步独立记录argv/env/cwd/exit/log SHA；calibration核验前后与test前后的artifact SHA必须相同。全部test已完成但统计门失败时仍独立复算并封存FAIL，最终非零退出；操作失败不继续生成。

此执行器是当前离线任务的一条顺序进程，不新建cohort、不重新生成原输入，也不自动修复或重试失败。运行期间续接先检查原校准handle和该执行器handle/PID，不能另行重复启动freeze或test。原495数据尚在生成时，所有校准/test读者实测结论均保持未完成。
