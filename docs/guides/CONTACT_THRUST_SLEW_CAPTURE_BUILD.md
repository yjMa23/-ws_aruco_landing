# 推力slew必要捕获的复现与封存续接

先读[编码前合同](../reference/CONTACT_THRUST_SLEW_CAPTURE.md)、[验证和未完成项](../results/CONTACT_THRUST_SLEW_CAPTURE_VALIDATION.md)、[新索引](../results/CONTACT_THRUST_SLEW_CAPTURE_EVIDENCE_INDEX.json)和前轮两个索引。完整runtime现为两个持久分卷，须逐卷及按顺序串联核整体SHA；已从持久卷实际逐成员恢复。原RAM预备阶段/ENOSPC失败保留，不能混用不同阶段的凭证。

复用[前轮构建依赖](CONTACT_CAUSAL_RESERVATION_BUILD.md)：C++17/GCC11、CMake、Eigen/GTest、Python3/NumPy/PyYAML、原acados v0.4.0 commit43354449192aa51557abda37d1bc17d907077354和原TRACKING_ONLY生成库。无新依赖、模型生成或运行参数变化。所有工作目录须新空，不覆盖任一历史输出。

RUN的`before_configure/build`和`after_configure/build.command.json`为精确argv。继承前轮frozen-history配置，只替换-B；输入为原`frozen_v2/tracking_only`121请求。新三用例、全部原history和N1因果性测试：

```bash
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
cmake --build "$NEW_BUILD" --target contact_frozen_history_test -j2
ctest --test-dir "$NEW_BUILD" \
  -R '^(contact_frozen_thrust_slew_capture_test|contact_frozen_history_test|contact_frozen_reservation_causality_test)$' \
  --output-on-failure --no-tests=error -j1
python3 src/aruco_precision_landing_cpp/test/contact_frozen_history_offline/test_frozen_history_reference.py \
  --frozen "$FROZEN_HISTORY" --build "$NEW_BUILD" --output "$NEW_REFERENCE"
```

`independent_bounds.py`从原manifest核121输入SHA，并用独立Decimal/前轮100 Bound列表检查无误排除；`rk4_sampling_reference.py`为350条有限stress check。两个脚本属于本轮证据，不把该development数据声称新controller测试。新的reader先独立证明必要排除，再对其余120项创建只读symlink view重放；新目录必须为空，不允许用缺失result文件隐藏失败。

旧六竖直请求复用`contact_vertical_reachability_offline`原配置，将`ORIGINAL_OBJECTIVE_RUN`指向原RUN的`frozen_prior`（同原SHA），仅换新空-B。精确配置/构建、actual和`test_vertical_reference.py`命令见`vertical_*`。12相关测试的名称集合和真实构建target见`related_build_plan.json`；`related_actual`严格单进程执行，不能以CTest只注册当通过。包/22低层/完整共同矩阵本轮未重跑。

所有argv、相关环境、退出码、日志、源码/对象/依赖/运行库SHA均在RUN。before binary关联旧core/头文件快照及明确标记reconstructed的新测试回建源码；after binary关联编译前after_source_snapshot，不能把当前依赖盘点套到before旧对象。`compiled_runtime.json`保存各产物SHA，`compiled_source_provenance.json`区分来源。

验收仍是原请求、actual previous和原有序历史。原N6必须独立正分离、0backend/0witness/0命令，100原Bound正例不得误排除；20原门拒绝全部保留。完整离线尚未ACHIEVED，真实接触/着陆/真实概率均不由本模块证明。不stage/commit/push，不运行ROS、SITL或实机。


存储恢复：旧RUN/frozen的35份自身副本原路径现为RAM缓存；原字节均在旧final_metadata.tar.xz的run/frozen成员。先核旧metadata SHA，再用新RUN restore_prior_frozen_cache.py <缓存目标目录>恢复；不同内容不得覆盖，实际新空目录35份恢复已验证。旧runtime第二卷原路径现链接到新RUN/p2.bin，SHA不变，不能漏拷实体。少量metadata实体及最终metadata档案位于新build/contact_thrust_slew_capture_store_20261015；原路径/SHA映射见新索引。

persist_full_runtime.py及对应command/exit/log记录本次持久分卷和实际恢复。复制两卷后先核整体SHA，再按manifest恢复；reference view的链接在新空重放目录重新创建。新索引为普通JSON；ENOSPC临时链接阶段仅供历史审计。最终metadata收录完整脚本、命令/相关环境、退出码、日志、源码与存储映射，不能把小证据恢复范围冒充完整runtime恢复。
