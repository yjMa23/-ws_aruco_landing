# 全频率外包络开发构建与复现

沿用Python3.10、NumPy1.21.5、SciPy1.8.0、mpmath1.3.0及原模块，不安装依赖。代码落于原 `test/contact_bounded_harmonic_offline` 内独立文件；原失败原型/档案不改。开始记录当前Git/dirty SHA，先冻结理论/本构建，再实现；运行前冻结完整实现/依赖/原20输入SHA。数据流为原20input→新外包络→无损逐通道输出→独立树/证书/GT评价。求解进程不读取profile。

```bash
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
MODULE=src/aruco_precision_landing_cpp/test/contact_bounded_harmonic_offline
RUN=build/contact_harmonic_enclosure_development_20261018
export TMPDIR="$PWD/$RUN/tmp"
python3 "$MODULE/test_lifted_enclosure.py"
python3 "$MODULE/run_lifted_development.py" --original-run build/contact_bounded_harmonic_development_20261018 --output "$RUN/development"
python3 "$MODULE/verify_lifted_enclosure.py" --run "$RUN" --output "$RUN/independent_report.json"
```

实际runner命令/退出码/原始样本均由RUN/run.py记录，目标output必须不存在。四病例进程只用于开发吞吐。逐通道xz保留全部分区与支持证书，故障保留首失败LP和已完成路径。通过原开发门后才另冻结新的cal/test，未通过则停止本候选，不改原noise/5mm/50ms/Tc/39/42。

独立读者与数学保护均通过后，执行原有界原型12项相关检查及相关源/guard回归；本Python开发模块不代替整仓构建与闭环验收。新数据优先直接无损压缩，存储不足不删除旧失败。全部源码/原输入/输出/命令/退出码/log及新证据索引封存并实际写出恢复核SHA，再由恢复读者重放。同步SYSTEM事实、NEXT待办及操作入口；不stage/commit/push。

前轮自身成功回归缓存已由原完整档案与原实际恢复收据逐SHA确认后去重；恢复映射在本RUN `own_previous_pass_cache_recovery_map.json`，原230份缓存须按archive/member恢复，不假定旧活目录仍含全部payload。原始档案、失败、baseline与当前源码不改。
