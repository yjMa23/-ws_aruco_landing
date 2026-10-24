# 原行对稀疏提案构建与必要审计

先读[理论](../reference/CONTACT_PAIRED_BASIS_PROPOSAL.md)。依赖/安装/版本/来源沿[首次严格L构建](CONTACT_INITIAL_STRICT_LOWER_TRANSACTION_BUILD.md)与原native/physical BUILD：C++17/GCC11.4/CMake3.22/Eigen3/GTest1.11/nlohmann3.10.5、pinned HPIPM/BLASFEO、Python3.10/Fraction/NumPy1.21.5/mpmath1.3.0，无新依赖。新test/contact_paired_basis_offline仅闭式初始提案/物理必要审计，不改共享Frame/Backend/solver/生产控制或旧安全门。

RUN=build/contact_paired_basis_20261025 → /var/tmp/aruco_paired_basis_20261025/retained_evidence/run_index，CACHE=/var/tmp/aruco_paired_basis_20261025。大构建/隔离/冻结/input/raw全部外置保留，不清理旧证据。

```bash
CACHE=/var/tmp/aruco_paired_basis_20261025
HPIPM_PREFIX=$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados
export LD_LIBRARY_PATH=$HPIPM_PREFIX/lib:${LD_LIBRARY_PATH:-}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cmake -S src/aruco_precision_landing_cpp/test/contact_paired_basis_offline -B "$CACHE/development" -DHPIPM_PREFIX="$HPIPM_PREFIX" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$CACHE/development" -j2
ctest --test-dir "$CACHE/development" --output-on-failure
```

固定流程：原完整P及单位盒的精确反向行/最紧原rhs→固定列主元QR选n对/数值缩放→按真实q求w→负项承载于反向原行→原P/box全残差认证→全1100提案/550物理插值/旧200cell同几何比较→CPJ编码/flush/fsync。原native/phase本次为0，不提供可采用资格；父严格L只由独立读者读取同q诊断，不能作为运行输入或免费种子。

先2/7维已知最优/负系数反向承载/非对称rhs/重复行/未配对原约束保留/单位盒及病态回退、维度/版本/非有限/过期/FTZ/RNE/溢出GTest；Python伪造配对/符号/残差/版本/时钟/全275合成及失败前缀。复制全部contact源码/小fixture至CACHE/isolated/source空构建同命令，完整旧源/安全回归和全仓791零跳过。所有前置通过，冻结源码/ELF/原库/flags/link/原输入及保护身份后才唯一原275/1100必要实际；不重跑旧Frame/source或新正式数据。

独立Fraction核全部原行/非负/残差/U及父实际严格点，80位区间核原物理曲率/全cell/几何；两复制源只读同raw。固定z/roll/pitch各≥50%父上界请求可由新U支配、完整主core25ms/外450ms，保留全部质量gap/回退/静态准备/所有慢owner。失败STOP不改基/缩放/阈值/精度重测，不接Frame/source/cal/controller；通过也只允许另冻一次现场必要开发，全1e−9/连续50e−6/5mm/.5mm/25/450仍要实际验收，后续全源50ms/窗口/命令plant目标不缩小。同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS/VALIDATION/EVIDENCE_INDEX并精确本地提交，不push。
