# 首次严格下界支持事务构建

编码前先读[理论](../reference/CONTACT_INITIAL_STRICT_LOWER_TRANSACTION.md)。依赖/版本/来源/安装沿[延迟族构建](CONTACT_DEFERRED_SUPPORT_TRANSACTION_BUILD.md)及所链原native/physical BUILD；C++17/GCC11.4/CMake3.22/Eigen3/GTest1.11/nlohmann3.10.5、pinned HPIPM/BLASFEO、Python3.10/Fraction/NumPy1.21.5/mpmath1.3.0，无新依赖。

最小共享改动：Frame.solve显式initial_lower默认false，复用原lower回调及requested/POINT/MIX/phase/失效门；physical执行模式新增显式组合，旧默认/旧deferred保持。新test/contact_initial_strict_lower_offline复用实际provider、无损日志、全六轴物理probe/独立读者；不改Backend/solver/控制器/线程数或原完整P。理论/BUILD冻结早于编码。

RUN=build/contact_initial_strict_lower_20261025 → /var/tmp/aruco_initial_strict_lower_20261025/retained_evidence/run_index；CACHE=/var/tmp/aruco_initial_strict_lower_20261025。全部构建/隔离/冻结/输入/raw/报告外置保留，不清理旧证据。

```bash
CACHE=/var/tmp/aruco_initial_strict_lower_20261025
HPIPM_PREFIX=$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados
export LD_LIBRARY_PATH=$HPIPM_PREFIX/lib:${LD_LIBRARY_PATH:-}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cmake -S src/aruco_precision_landing_cpp/test/contact_initial_strict_lower_offline -B "$CACHE/development" -DHPIPM_PREFIX="$HPIPM_PREFIX" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$CACHE/development" -j2
ctest --test-dir "$CACHE/development" --output-on-failure
```

先反例/初lower同叶且只一次/全证书/默认回归/拒绝门GTest和Python完整合成/坏轴/陈旧非有限/时钟/顺序/严格点伪造；复制contact源码/小fixture到CACHE/isolated/source空构建同命令、全部旧源和安全模块及全仓三包791零跳过。新worker/codec环境明确记录。原同输入SHA407112a9…ff0ca、源/ELF/原库/cache/flags/link/保护身份及所有前置通过后，才唯一实际原275/24组/1100端点/550连续。

新读者核12owner首组首upper后紧接同叶严格lower、原完整P/版本/POINT/MIX/phase/非负残差/实际族、全部物理/几何及完整时钟。原25ms/450ms/1e−9/连续50e−6/5mm/.5mm门固定，记录初L质量与额外phase，不用内核、后来点、日志压缩或删慢样本授资格。失败STOP不重试/调参，成功仍需完整窗/全因果源50ms/真实命令plant闭环。同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS/VALIDATION及EVIDENCE_INDEX，精确本地提交不push。

2026-10-25已终态：行为/数学/必要cell通过，完整core53.200142ms>25，固定候选STOP、run.py主入口锁定，不再启动或调参重测。原冻结执行前runner只作证据。两树28CTest/272GTest，新最终18Python及旧23+26+20+20+27/11模块、全仓791零跳过均通过。

```bash
export INITIAL_LOWER_BUILD=$CACHE/development
python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_initial_strict_lower_offline -v
python3 src/aruco_precision_landing_cpp/test/contact_initial_strict_lower_offline/verify_initial_lower.py --root "$PWD" --input "$CACHE/retained_evidence/frozen_execution/input.json" --actual "$CACHE/retained_evidence/actual" --output /var/tmp/initial_strict_lower_readonly_report.json
```

报告独占创建，已存在时选择新名，不覆盖历史证据。隔离source=CACHE/isolated/source/test/build=CACHE/isolated/build，原依赖/flags同命令；全部旧worker/codec路径见RUN/validate_old.py和regression_environment.json，完整colcon三包命令/环境/退出见package_*，无需节点。严格点质量是实际首点的精确值，不是未记录的中间Frame浮点L；后来证明行集包含审计只读同raw，不将后来λ当初始输入或性能结果。所有原输入/失败/冻结baseline/外置证据保持，下一只NEXT批量原行证书合同。
