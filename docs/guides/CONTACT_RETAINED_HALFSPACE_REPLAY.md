# 保留半空间审计操作入口

原20首次完整运行已终态exit0；独立数学与单独development GT后评价均exit0；冷重放亦已自然结束exit0，恢复读者/最终归档待完成，不要向已有RUN重复执行生成命令。先核`actual_process_identity.json`、实际/proc的PID/start/argv、`original20_actual.exit.json`和`post_batch_supervisor.exit.json`。exit缺失只代表待核，观察超时不得触发重跑。原批次handle46759已终态，独立续接18060已终态、冷监督37611已终态；以实际状态为准。

当前RUN为`build/contact_retained_halfspace_20261019`，Python实现位于`src/aruco_precision_landing_cpp/test/contact_retained_halfspace_offline`。运行时使用Python3.10/NumPy1.21/SciPy1.8/mpmath1.3，OMP_NUM_THREADS=OPENBLAS_NUM_THREADS=1、PYTHONDONTWRITEBYTECODE=1，TMPDIR置本RUN/tmp；无新依赖。完整原argv/env由`*.command.json`保存，`*.exit.json`含退出、墙钟及log SHA；case树是JSON.xz，不要修改或覆盖。

原驱动只运行一次同20输入，节点8191/depth15、三个τ=.05/.25/1s保持。续接脚本依次执行原批次exit核验、新模块全部单元、相关回归、输出SHA冻结和独立数学读者；任一步非零保留全部FAIL并停止下游。独立核验的直接命令（仅在原批次和协议均已完整后，OUTPUT必须全新）为：

```bash
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export TMPDIR="$PWD/build/contact_retained_halfspace_20261019/tmp"
python3 src/aruco_precision_landing_cpp/test/contact_retained_halfspace_offline/verify_development.py \
  --run build/contact_retained_halfspace_20261019 --output OUTPUT.json
```

新目录冷重放必须从封存源/输入恢复同一repo相对布局，并核所有源/协议SHA；不能把旧协议的绝对或RUN相对路径静默指向另一套字节。原源/输入/20结果200成员原档案original_reference.tar.xz与original_archive_manifest/actual_restore已完整实际恢复。冷监督cold_after_math.py已在数学PASS后，从该恢复源/输入空目录实际重放20，逐文件核120数值xz/20输入与所有非时间摘要；所有计时另存。独立读者与最终metadata档案/实际恢复待补齐，当前不能声明模块交付已经完成。

理论、假设、输入输出与验收见[理论](../reference/CONTACT_RETAINED_HALFSPACE_FEASIBILITY.md)、[精确换基修正](../reference/CONTACT_RETAINED_HALFSPACE_NORMALIZATION.md)、[构建](CONTACT_RETAINED_HALFSPACE_FEASIBILITY_BUILD.md)；当前结论见[验证](../results/CONTACT_RETAINED_HALFSPACE_VALIDATION.md)及[索引](../results/CONTACT_RETAINED_HALFSPACE_EVIDENCE_INDEX.json)。点态value参考不登记源H1，不能开启新cal/test或控制链。

独立数学范围为20/120轴/219345精确证书、非零对偶历史行与所有future objective的70位包含/余项及60个预算；不证明完整浮点程序。单独GT后评价协议与两个新单元见CONTACT_RETAINED_HALFSPACE_GT_EVALUATION，原始errors.csv/report在development_evaluation；GT不进入冻结估计器/驱动。完整19单元、相关8+15已exit0。后续恢复读者重核、全部后评价/冷成本的metadata归档实际恢复尚待完成。

全部原/冷/数学与恢复读者均终态exit0，恢复19单元/GT60亦通过。最终恢复数学报告/progress同字节；恢复GT在evaluation_replay/repo中的同repo相对布局新RUN运行，不复制旧评价输出，完整errors/report均同字节。恢复与重放脚本、完整argv/env/exit/log、档案成员/实际恢复及最后收据见最终索引；历史pending文字只对应当时快照。
