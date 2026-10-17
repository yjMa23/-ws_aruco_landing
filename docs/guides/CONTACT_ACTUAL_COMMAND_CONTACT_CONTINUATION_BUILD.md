# 实际命令接触续控构建与验收

先读[合同](../reference/CONTACT_ACTUAL_COMMAND_CONTACT_CONTINUATION.md)。新目录test/contact_actual_contact_offline，ROS-free C++17，复用contact_common_mission_offline数学、原native/PX4、ContactPostcaptureEvaluator和GTest，无新依赖。GCC11/Eigen3/OSQP1/OsqpEigen.11.2/acados及frozen profile均按CONTACT_STREAMED_OBSERVATION_PROCESSING/父构建固定来源和SHA。

生成器读取原common_mission_test.cpp并核冻结SHA，输出新harness及精确patch清单。主真实plant替换为原四足evaluator（同一初态/独立状态），新增capture耗尽→原POSITION确认/ack→固定force-bias续控分支。原源码与既有测试入口不改；新目标不注册包根CMake，不生成publisher。

新空build继承父RUN/input_contracts/contact_cold_common_execution_20261012_configure.process.json全部-D选项，显式给PACKAGE_ROOT、PIRMPC_PROFILE_MANIFEST、TERMINAL_LANDING_DIR、ACADOS_PREFIX及runtime目录；设置TMPDIR=/run/user/1000、PYTHONDONTWRITEBYTECODE=1、OMP_NUM_THREADS=OPENBLAS_NUM_THREADS=1。构建contact_actual_contact_test。完整命令、编译对象/依赖、源码、实际binary、输入manifest、退出/log/SHA保存到专属RUN。

先续控边界与原postcapture回归；然后仅一个已预登记静态FULL actual，保存原window/owner/candidate全诊断及新实际contact步。验收不得用再次搜索/改初态/扩大1s或改原Tc救援。独立读取完整恢复副本核全部ADOPT/实际步/原39/42/first-impact与过程impulse/反弹/驻留，并用原Python接触数学重放真实内部步；原力/状态/积分/能量/动量与收敛门沿原postcapture合同。主入口只有完整真实闭环及独立重放通过才作此scope结论，其余运动/成本/基线仍标未完成。

完成后在第二空目录按同配方构建并实际验证，相关回归和文档同步；所有旧新FAIL与canonical档案保护。数据封存后逐成员实际写出/fsync/重读SHA，RAM只作可恢复部分缓存。新控制law不是旧terminal证书或统计域放宽；未stage/commit/push，所有运行禁令与GT边界保持。

静态水平反馈修复仍在同一新目录完成；旧固定偏置原真实NO_TOUCH整任务完整封存/实际全量恢复后才修改。新增纯请求公式、原失败ack fixture与单测；生成器仅在已经POSITION确认的续控分支调用新请求，再经现有实际POSITION边界。原native/NMPC、actual initial/previous、source600、Tc和1s均不改。测试必须包含冻结ack的精确请求/previous、无接触反馈I/O、静态域/非法姿态/非有限/请求非正拒绝，并验证完整实际续跑Tc前状态/采用同一；不把首条governed输出同一当修复验收。全量独立重算和h/h2/h4、空目录复现仍必要。

追加contact_actual_schedule_replay目标，仅依赖原数学/evaluator，输入由完整恢复实际案例的initial、物理/接触参数和有序hold事件导出为数值文本。实际读取并核原固定static参数；每段输出原身份和13维状态/累计积分CSV及守恒summary。分别独立新输出目录执行h2/h4，按原验收门比较主完整轨迹最终状态/积分和两次重放；保存所有状态和输出/退出/SHA。主controller与压缩/构建不并行计时。

## 本轮可复现命令与预期结果

RUN为build/contact_actual_contact_20261016。完整空目录配置argv保存在document_reproduction_full_configure_argv.json（含继承的每项-D；不能只复制CMakeCache），configure_document_reproduction.py从父冻结配置和profile manifest生成同配方。所有命令均在项目根，环境固定如下；B可选新空目录，不能复用已经存在的actual输出目录。

```bash
export TMPDIR=/run/user/1000 PYTHONDONTWRITEBYTECODE=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
python3 build/contact_actual_contact_20261016/configure_document_reproduction.py
cmake --build /run/user/1000/contact_actual_contact_20261016/reproduce \
  --target contact_actual_contact_test contact_actual_evaluator_regression contact_actual_schedule_replay -j2
```

复现配置工具的reproduce目录须为空；已有本轮复现不能覆盖。更换到另一空目录时只替换该工具中的build及相应runtime输出根，所有-D来源/profile/依赖SHA保持。运行ActualContactControl.*预期5 PASS，ContactPostcaptureMath.*预期3 PASS。完整ActualContactContinuation.StaticFullActualCommandsDrivePhysicalContact预期exit1：首次接触在原Tc外、最长采样驻留82ms<100ms；这是需要保留的失败，不可把退出1改为0。运行器run_actual.py --binary ... --output 新目录 --filter ... 保存完整cwd/argv/env/log/XML/退出码。独立test_actual_contact_reference.py --case 完整恢复目录 --output 新JSON只检查数学/事实重放，其pass_不等于contact_acceptance。

构建/重放依赖仅前述已固定工具链与原Python NumPy/PyYAML；无新依赖。恢复必须按本模块索引的全部base/delta与manifest，restore_case.py完整实际恢复后才运行读者。seal_case_chunked.py的大案例先逐4MiB实际写出/fsync/重读全部字节，另有整数据同时恢复证明；h2/h4为字面完整文件逐成员恢复。原staged封存遇空间守卫后由resume_complete_staged_case_seal.py核全体tar成员的SHA、复用同一压缩字节完成，不能重新生成失败输入。historical_binaries/metadata的原路径为同SHA RAM别名时，用restore_cache_aliases.py和相应plan恢复；原持久archive始终不变。
