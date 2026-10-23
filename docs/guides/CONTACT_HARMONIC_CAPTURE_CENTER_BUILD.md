# 捕获时刻中心的构建与核验

依赖沿用Python3/NumPy/SciPy/mpmath，无新增依赖。新映射读取父 `contact_harmonic_enclosure_solver_replay_20261018` 已完整20例的冻结恢复副本，逐成员SHA不变；不重新求LP、不改变模型/分辨率/预算，不改原结果。父及此前全部失败完整保留。

在仓库根运行，输出须不存在：

```bash
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
MODULE=src/aruco_precision_landing_cpp/test/contact_bounded_harmonic_offline
RUN=build/contact_harmonic_capture_center_development_20261018
python3 "$MODULE/test_capture_center.py"
python3 "$MODULE/run_capture_center.py" --parent-run build/contact_harmonic_enclosure_solver_replay_20261018 --output "$RUN/development"
```

父只读集合与新的名义参数/均值分开存储，通过parent SHA和case/channel身份绑定；新输出不复制或覆盖旧支持证书。先冻结理论与构建，后冻结实现/父所有输入与输出SHA。独立读者先检查父完整20数学报告，再验证新的偏移/曲线/精确四球及GT误差；父数学仍运行中时只能称映射结果，不能称开发门通过。输出与完整源码、父档案依赖、恢复映射封存并实际写出核SHA，原全频率读者无需重解LP。

计时单列映射/装载/序列化与父数百秒集合计算，不能把小映射耗时冒充全源或50ms控制时限。保持全部运行禁令，不stage/commit/push。完整离线其它检查不由本开发模块替代。
