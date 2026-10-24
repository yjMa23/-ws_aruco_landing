# 六轴物理插值与隔离事务构建

先读CONTACT_PHYSICAL_INTERPOLATION。沿用C++17/GCC11.4/CMake3.22/Eigen3/GTest1.11/nlohmann3.10.5、pinned HPIPM/BLASFEO与POSIX线程；Python3.10/NumPy1.21.5/mpmath1.3.0独立读者，无新安装依赖。src/.../test/contact_physical_interpolation_offline新增有限probe/物理曲率核/原输入准备和读者；复用既有原行Frame、demand Backend、原basis/PAD、chord解析极值、CPJ及原几何。原停止模块C++不改；仅将其Python端点读者的固定四符号协议参数化（默认仍原四组），新每线程两组显式同符号，覆盖新旧完整回归。

RUN=build/contact_physical_interpolation_20261024，CACHE=/var/tmp/aruco_physical_interpolation_20261024；所有新构建/隔离/输入/冻结/原始输出/报告在CACHE/retained_evidence，RUN是保留索引，不清理旧证据。原所有STOP/输入/失败/baseline/外置归档保持，源码盘不写大型文件。

```bash
CACHE=/var/tmp/aruco_physical_interpolation_20261024
HPIPM_PREFIX=$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados
export LD_LIBRARY_PATH=$HPIPM_PREFIX/lib:${LD_LIBRARY_PATH:-}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cmake -S src/aruco_precision_landing_cpp/test/contact_physical_interpolation_offline -B "$CACHE/development" -DHPIPM_PREFIX="$HPIPM_PREFIX" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$CACHE/development" -j2
ctest --test-dir "$CACHE/development" --output-on-failure
```

准备仅从原02df…49921f完整275P及原194前缀SHA/既有reference绑定全六轴模型/spec/interval/版本，无旧点/λ/最优值。主要数据流：一次DOM→原模型/两端点q常数预计算→12个隔离轴/符号线程各两个Frame组→完整CPJ流固定合并→每叶物理M/连续上界→新六轴位置区间→原四球/本cell几何及旧200cell比较→必要flush/fsync/退出。无在线/ROS/GT/控制副作用。

独立Fraction重核原全P/box/严格来源及端点q/pad；80位区间验证真实物理Aω²+|μa|、凹极值/原几何和全部成员；明确LP端点L不是物理轨迹下界。读者按owner边界处理同符号两组，检查全部12终态/无缺轴、线程时钟包含/主core完整性、失败退出/50ms未资格/未执行时钟null。必要门为理论固定24组/1100端点/550连续、每符号50e−6、5mm且改善.5mm、完整core25ms/父450ms；失败STOP。

先核心/异常/并行串行合成输出和旧四组读者测试，再复制contact*源码/小fixture到CACHE/isolated/source空目录、同文档构建/测试；旧11模块及全仓三包791/0跳过。记录工具链/命令/cache/flags/link/环境、预冻源码/ELF/库/输入SHA及保护身份。全前置通过后才唯一实际新本cell，保留所有失败/超时/慢轴/必要输出；后置两个复制源只读同raw，不再求解。交付更新SYSTEM/NEXT/HANDOFF/两README/OPERATIONS及VALIDATION/EVIDENCE_INDEX，精确本地提交不push。

## 已执行与只读交付

唯一原275实际已执行并STOP：24组/1100端点/550连续数学通过，同参考本cell4.992744821mm<5mm，但完整core64.759312ms>25、全join50.392507ms，外层240.575221ms≤450。该固定线程事务不能重跑或搜索线程/顺序；当前run.py入口已锁。执行前原runner/完整命令仍在frozen_execution供身份核对，不能将其再次执行当回归。

```bash
MODULE=src/aruco_precision_landing_cpp/test/contact_physical_interpolation_offline
RETAINED=/var/tmp/aruco_physical_interpolation_20261024/retained_evidence
RUN=build/contact_physical_interpolation_20261024
PHYSICAL_BUILD="$CACHE/development" python3 -m unittest discover -s "$MODULE" -p test_physical.py
ROW_CHORD_BUILD="$CACHE/development/chord" python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_continuous_row_chord_offline -p 'test_*.py'
python3 "$MODULE/verify_physical.py" --root "$PWD" --input "$RETAINED/frozen_execution/input.json" --actual "$RETAINED/actual" --output "$RUN/new_readonly_report.json"
```

输出取不存在的新名，不覆盖旧证据；所有线程/BLAS/LD环境按上节。隔离构建用CACHE/isolated/source/src/.../contact_physical_interpolation_offline为-S、CACHE/isolated/build为-B，先同CMake/build/CTest，再对应PHYSICAL_BUILD及ROW_CHORD_BUILD=isolated/build/chord的两组Python。实际两树24CTest/233GTest、新20/旧27 Python；旧11模块及全仓791无跳过通过。完整旧回归命令/显式新worker环境及全仓构建测试命令在RUN validate_old.py、regression_environment.json和package_incremental_commands/environment.json中，无节点。

两复制独立读者只读同raw报告SHA369ffd49…bc272；原四组读者原raw仍SHAa4625852…57b02。39376B迟到fixture保留child0但成本拒绝、全12慢轴/时钟及原身份，不冒充完整P。没有新完整窗口/source50ms/controller/plant资格，完整目标未完成。详见VALIDATION/EVIDENCE_INDEX。
