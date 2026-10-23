# 导出球乘积捕获排除构建

依赖Python3标准库/NumPy，仅使用已有工具。输入是当前状态相关旋转模型原20例、三时域的冻结输出；输出是60份纯Fraction必要排除/UNRESOLVED证书，不读取GT、不运行控制器。

先记录理论/构建、原噪声与几何/42约束源码、父prediction_freeze和全部20结果SHA，再实现。运行：

```bash
export PYTHONDONTWRITEBYTECODE=1
MODULE=src/aruco_precision_landing_cpp/test/contact_bounded_harmonic_offline
RUN=build/contact_product_ball_capture_obstruction_20261018
python3 "$MODULE/test_product_ball_obstruction.py"
python3 "$MODULE/product_ball_obstruction.py" --run "$RUN"
```

driver用同一必要条件处理全部原始时域，不按结果换origin/τ。每份证书记录原半径、rigid diagonal下界、sin有理下界、原10mm门及严格余量；独立Fraction检查并核原源SHA。该排除只针对导出乘积集合，不赋真实观测不可能/完整任务失败结论。所有数据/源码/命令/log封存及实际恢复后同步文档，不stage/commit/push。
