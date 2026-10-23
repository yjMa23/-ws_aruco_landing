# 因果有界谐波集合开发构建与验证

依赖：Ubuntu现有Python3、NumPy、SciPy/HiGHS、mpmath；仅使用现有系统包，不安装或修改依赖。版本、线程环境、输入、源码和命令SHA写入每次RUN。该实现是ROS-free开发数学原型，不是C++控制器或新生产源。

数据流：原SOURCE_QUALIFICATION实际恢复observations.csv + frame_meta.csv → 只截至每origin的接纳历史/原支持门 → 有界频率集合LP → 全证据和连续名义曲线/四球 → 单独进程读取profiles与GT评价。模型求解进程不打开profiles/旧cal/test；原5development不生成新观测。协议记录全部20origin及失败，不更换输入或追加样本。

在仓库根执行，RUN必须新建，所有临时数据留在RUN/tmp：

```bash
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export TMPDIR="$PWD/build/contact_bounded_harmonic_development_20261018/tmp"
python3 src/aruco_precision_landing_cpp/test/contact_bounded_harmonic_offline/test_bounded_harmonic.py
python3 src/aruco_precision_landing_cpp/test/contact_bounded_harmonic_offline/run_development.py --run "$PWD/build/contact_bounded_harmonic_development_20261018"
python3 src/aruco_precision_landing_cpp/test/contact_bounded_harmonic_offline/independent_replay.py --run "$PWD/build/contact_bounded_harmonic_development_20261018"
```

方法实现及单位测试前，先冻结理论/构建文档和开发协议；运行前再冻结实现SHA。四个独立病例进程并行，每条病例保留顺序的因果历史及完整LP证据；不与此前cal/test监督重复启动。独立重放检查所有节点覆盖、排除下界、叶支持界、构矩阵和噪声/频率余项，不能只比重复输出SHA。然后封存全部源码/输入/输出并实际写出恢复，恢复读者再核验；相关旧源测试按原数据回归，门/旧源码不修改。

验收数值与scope见理论最后一节；新增方法若未通过开发继续门，不启动新cal/test/controller。检查根README、包README、操作指南、SYSTEM事实源与NEXT待办并同步结果。不stage/commit/push；保留旧FAIL、原三统计源、四个共享已登记tuple及其原证据。
