# 原有界谐波数值失败复现与核验

依赖沿用原 Python3/NumPy/SciPy/mpmath，不安装新包。先记录 Git 状态、全部 dirty SHA、原源码/输入/protocol/归档 SHA、Python 与依赖版本。新 RUN 与原 RUN 分开，所有输出独占创建；原失败档案只读。

```bash
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
python3 src/aruco_precision_landing_cpp/test/contact_bounded_harmonic_offline/reproduce_failures.py \
  --original-run build/contact_bounded_harmonic_development_20261018 \
  --output build/contact_harmonic_numerical_qualification_20261018/reproduction
```

复现器使用原 RUN 冻结的模块副本，四个独立病例进程，逐例保存原输入 SHA、首次失败 LP 和全部已完成局部树。退出码 0 仅表示原 20 个操作失败被成功复现，不表示模型通过。后续数值策略试验、单测、原矩阵重放、完整 20 例与独立树/误差核验均分别保存命令、退出码、日志和全部耗时。

所有改动前先保存原源文件。修复后执行原两组测试及新的数值反例；原模型选择开发门不改，未过门不启动新 cal/test/controller。当前为 Python 离线模块；相关原 C++ 源与工作区验收不由本模块单测替代。结果、源码、原输入和诊断封存为无损 tar.xz，实际写出恢复并逐成员核 SHA；同步系统总览、下一步和操作入口。不 stage/commit/push。

本轮实际依赖 Python 3.10 / NumPy 1.21.5 / SciPy 1.8.0 / mpmath 1.3.0，完整 Python 版本写于 `initial_state.json`。固定数值策略复核和原输入反例（以下路径均在仓库根运行，新 output 必须不存在）：

```bash
MODULE=src/aruco_precision_landing_cpp/test/contact_bounded_harmonic_offline
RUN=build/contact_harmonic_numerical_qualification_20261018
python3 "$MODULE/qualify_failure_lps.py" --reproduction "$RUN/reproduction" --output "$RUN/new_lp_verification.json"
python3 "$MODULE/verify_failure_lps.py" --run "$RUN" --output "$RUN/new_independent_lp.json"
python3 "$MODULE/qualify_tree_budget.py" --original-run build/contact_bounded_harmonic_development_20261018 --output "$RUN/new_budget_proof.json"
python3 "$MODULE/run_fixed_channel.py" --input "$RUN/reproduction/controller_development_static_1100000001_tick100/input.json" --channel 2 --output "$RUN/new_static_channel"
# 上一命令预期 exit 1 / BUDGET_EXHAUSTED，保留全部树和 frontier。
python3 "$MODULE/verify_fixed_channel.py" --case "$RUN/new_static_channel" --output "$RUN/new_static_replay.json"
python3 "$MODULE/test_bounded_harmonic.py"
python3 "$MODULE/test_independent_replay.py"
python3 "$MODULE/test_numerical_qualification.py"
```

原 forced-depth 完整20矩阵已由四个静态前缀精确见证否定，未再次启动。新求界算法必须另写理论与构建，不可将上述单通道证据称20例开发门通过。原 C++ 八组110检查复用前轮原ELF实际执行，命令与ELF SHA在新RUN `related_regression.json`；它不代表本轮重新构建。全仓 build/test 的最近791项属于父源码资格，不冒称本轮新构建。实际封存/恢复入口为 RUN `seal_delivery.py`，逐成员写出/fsync/重读，不假定大型恢复缓存全同时存在。
