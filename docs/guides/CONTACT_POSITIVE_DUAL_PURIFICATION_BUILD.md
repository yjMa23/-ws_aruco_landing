# 非负双变量消元构建

先读CONTACT_POSITIVE_DUAL_PURIFICATION。沿用C++17/GCC11.4/CMake3.22/Eigen3/GTest1.11/nlohmann3.10.5、原区间/CPJ；Python3.10及既有Fraction/NumPy/mpmath独立读者，无新依赖。本模块不调用HPIPM，但旧耦合回归链接原pinned HPIPM/BLASFEO，不改solver/profile或物理模型。新test/contact_positive_dual_offline实现单次非基扫描/消元及稀疏残差核、83原生返回后处理probe/绑定准备/独立读者；原Frame/Backend/物理插值C++保持。

RUN=build/contact_positive_dual_20261024，CACHE=/var/tmp/aruco_positive_dual_20261024；全部新构建/隔离/输入/冻结/原始输出/报告存CACHE/retained_evidence，RUN仅保留索引，不能当缓存清理。

```bash
CACHE=/var/tmp/aruco_positive_dual_20261024
HPIPM_PREFIX=$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados
export LD_LIBRARY_PATH=$HPIPM_PREFIX/lib:${LD_LIBRARY_PATH:-}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cmake -S src/aruco_precision_landing_cpp/test/contact_positive_dual_offline -B "$CACHE/development" -DHPIPM_PREFIX="$HPIPM_PREFIX" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$CACHE/development" -j2
ctest --test-dir "$CACHE/development" --output-on-failure
```

准备先只读原物理插值的input/raw（SHA407112a9…ff0ca/7226a74c…68cce）并重核其独立证明，保留全部275模型及完整83 native upper与源axis/sign/group/leaf/版本/q/原dual/原界；不筛叶/改符号/加档案点。原始物理/旧源并不执行。数据流：DOM→原P/q/已付dual物化→按预冻提案消元→原残差认证→每项有效/失败/耗时完整CPJ→汇总/flush→父fsync/退出。83后处理含全部初始化/失败，≤10ms/外450ms及67/83稀疏紧致必要门；不是50ms源或窗口资格。

独立Fraction重建原所有行/box、λ'非负/≤n、精确rhs/残差/U与U0+1e−10，不重用producer残差计算，保留原native付费角色。新单元/异常/时钟/伪造负例完成后复制contact*源码及小fixture到CACHE/isolated/source，按同命令空构建/测试；旧11模块/共享读者及全仓三包791无跳过。前置通过才冻源/ELF/库/输入及保护身份，唯一实际83后处理；后置两复制源只读同raw。失败STOP不重测/调顺序/阈值/精度/选基，不接完整源。交付同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS及VALIDATION/EVIDENCE_INDEX，精确本地提交不push，全部旧证据保留。

## 实际停止状态与只读交付

唯一原83后处理已执行：83/83均7行非负、全部原行残差和U≤U0+1e−10独立通过，但完整core13.610764ms>10ms；核8.787111ms、核外4.823653ms全部保留，固定独立原语STOP/CLI锁定，不重跑或调排序/选基/精度。原执行前runner/命令仅供证据核对，保留在frozen_execution。

```bash
MODULE=src/aruco_precision_landing_cpp/test/contact_positive_dual_offline
RETAINED=/var/tmp/aruco_positive_dual_20261024/retained_evidence
RUN=build/contact_positive_dual_20261024
POSITIVE_DUAL_BUILD="$CACHE/development" python3 -m unittest discover -s "$MODULE" -p test_dual.py
PHYSICAL_BUILD="$CACHE/development/physical" python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_physical_interpolation_offline -p test_physical.py
ROW_CHORD_BUILD="$CACHE/development/physical/chord" python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_continuous_row_chord_offline -p 'test_*.py'
python3 "$MODULE/verify_dual.py" --root "$PWD" --input "$RETAINED/frozen_execution/input.json" --actual "$RETAINED/actual" --output "$RUN/new_readonly_report.json"
```

输出必须新名，原证据不覆盖；LD/线程环境按上节。空复制隔离源CACHE/isolated/source/src/.../contact_positive_dual_offline，-B CACHE/isolated/build同CMake/CTest及对应POSITIVE_DUAL_BUILD、PHYSICAL_BUILD=isolated/build/physical、ROW_CHORD_BUILD=isolated/build/physical/chord的测试。实际两树25CTest/244GTest、新20/旧20+27 Python、旧11模块及全仓791/0跳过，无节点。旧回归完整命令/显式新worker路径在RUN validate_old.py、regression_environment.json，全仓环境/命令在package_incremental_*，最初脚本次序/路径错误保留在独立before_path_fix，不重复使用错误日志标通过。

两复制独立报告SHAa1b8dfbb…3a48d，同raw，不重新消元或求解；16180B真实迟到/首原P证书fixture只是回归。后处理角色不代替实际发现，完整源50ms/完整窗口/真实接触驻留及总目标未完成，下一只NEXT。
