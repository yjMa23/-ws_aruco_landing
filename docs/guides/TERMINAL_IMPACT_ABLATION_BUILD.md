# 终端 impact/tracking 消融构建与数据验收

2026-10-12，实现前登记。依赖沿原Terminal NMPC pinned acados v0.4.0 commit43354449192aa51557abda37d1bc17d907077354、CasADi3.6.7、系统C++17/Eigen/GTest、原venv NumPy，不安装或升级依赖。

新入口 scripts/generate_terminal_impact_ablation_ocp.py 复用原canonical builder与数学，仅按 [理论](../reference/TERMINAL_IMPACT_ABLATION.md) 对FULL/TRACKING_ONLY/IMPACT_CAPTURE_ONLY通道mask。原generator/config文件只读。每臂独立目录、独立binary/process，生成函数仍terminal_landing避免复制solver适配器；CMake复用原数学/guard和continuous full-duration执行，不更改full外层门。

环境变量：`PYTHON`为原pinned venv解释器，`ACADOS_PREFIX`为原acados源码/库目录，`CONFIG`为原terminal_nmpc_synthetic_development.json，`FROZEN_FULL_DURATION`为原六scene封存full_duration目录，`RAW`为全新外部大证据目录。必须显式设置`TERA_PATH`为原readiness的deps/tera_renderer/target/release/t_renderer（固定v0.0.34），`ACADOS_SOURCE_DIR="$ACADOS_PREFIX"`，`LD_LIBRARY_PATH="$ACADOS_PREFIX/lib:$LD_LIBRARY_PATH"`，以及原OPENBLAS_NUM_THREADS/OMP_NUM_THREADS/MKL_NUM_THREADS=1和PYTHONDONTWRITEBYTECODE=1；不触发自动下载或修改原依赖。

每臂顺序执行（所有完整argv/env/exit/log/SHA另存RUN）：

```bash
"$PYTHON" scripts/generate_terminal_impact_ablation_ocp.py --config "$CONFIG" \
  --acados-source "$ACADOS_PREFIX" --variant "$VARIANT" --output "$RAW/$VARIANT/generated"
"$PYTHON" src/aruco_precision_landing_cpp/test/terminal_impact_ablation_offline/qualify_impact_ablation.py \
  --config "$CONFIG" --landing "$RAW/$VARIANT/generated" --frozen "$FROZEN_FULL_DURATION" \
  --output "$RAW/$VARIANT/preflight.json"
cmake -S src/aruco_precision_landing_cpp/test/terminal_impact_ablation_offline \
  -B "$RAW/$VARIANT/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DPython3_EXECUTABLE="$PYTHON" -DACADOS_PREFIX="$ACADOS_PREFIX" \
  -DTERMINAL_LANDING_DIR="$RAW/$VARIANT/generated" -DFROZEN_FULL_DURATION="$FROZEN_FULL_DURATION"
cmake --build "$RAW/$VARIANT/build" --target terminal_impact_ablation_test -j2
ctest --test-dir "$RAW/$VARIANT/build" -R '^terminal_impact_ablation' --output-on-failure
```

preflight明确输出pass前不得运行该臂solver。其实际函数、Jacobian与Hessian的原值/mask一致性门为1e−9，有限差分沿原1e−6相对步长和3e−6+2e−5|fd|预算；不搜索/改变容差。新生成统一沿现有qualified EXACT/PROJECT/cond_ric0/原1e−8 stationarity与100迭代，C++原curvature guard启用；默认canonical生成行为不受影响。

独立checker使用原封存full_duration_collect.py的独立NumPy/长双精度物理公式（需与目录同根保存），并复核本臂inner数学。保存每条actual/source/request/result/command、动态与39/42、原外层拒绝与失败位置、actual小步、末态误差/normal/tangent/J/E/separation、全部耗时mean/P95/max及50ms/1s超时。原六first request逐字节比对；后继反馈只来自本臂真实执行，不替换旧失败输入。所有旧FAIL和新FAIL不重写。

结果不预设控制通过率，inner数学通过、full外层资格及precontact时段完成分别报告；无contact/rebound/settle证据时不得称着陆成功。新raw/build/归档放/var/tmp，仓库RUN只放小日志/命令/清单/报告。共享指南/README/总览/计划由主任务统一同步。
