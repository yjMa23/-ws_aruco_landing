# 联合需求驱动发布必要事务构建合同

先读CONTACT_DEMAND_PUBLICATION_NECESSITY。C++17/Eigen3.4/GTest/nlohmann、pinned HPIPM/BLASFEO、现有Python Fraction/mpmath80位，无新依赖。不准备新C算子；复用原Frame/原发现backend/严格点/complete_signed/物理弦/Taylor几何。

新test/contact_demand_publication_offline；唯一共享改动为Frame的显式无发现proposal及直接复用其私有已缓存QR/完整负项展开/认证的小范围函数提取。旧solve/default与全部安全合同不变。新增当前联合请求→未来.16联合请求→本次完整200cell外包及物理交集→1088系数提案→必要证明/编码输出，所有成本保留。分区绑定仅从原193 assigned/population读ID，原275当前物理行/spec/版本仍来自原input，producer不接档案basis/λ/point或GT。

RUN=build/contact_demand_publication_20261025→/var/tmp/aruco_demand_publication_20261025/retained_evidence/run_index。先保存此理论/BUILD时间/SHA，再代码；2/7维proposal valid非tight/boxfallback/无LP/版本/FP/stale/order/deadline/失效锁存、全负项原行/残差及只读生命周期测试；新增whole-span曲率与200cell交集/完整run、n2解析零/不给失败恢复、系数提案标识、缺分区/重复leaf身份错误回归。旧eager/deferred/initial/completed/ownership/workspace/原源安全门覆盖，共享C++必须两空复制完整构建/旧全部相关reader测试/原791，不重跑旧停止真实输入。

冻结完整输入/旧保护/owner mapping/代码/ELF/实际加载库/原flags/独立读者后一次固定必要事务。独立读者逐query/全部条件模型非负证明、严格点/phase、1088系数上界与原p/v/a全区间曲率、200cell/同参考完整窗口/成本门重核。核心≤25ms、父≤450ms、最大owner≤10.290698ms、native≤60、新run≥160ms且比baseline增≥50ms、原所有数学/物理门均过才另冻完整原因果集成。decode费用单列且在父全计，未执行的观测发布/交接/采用钟null，静态余量不当可达命令。

失败STOP，不更改.16/时间格/行/族/秩/精度/预算/线程/门或重跑；保留全输入/输出/所有失败和小反例，算法失败非物理不可行证明。不接完整源/cal/controller直到必要门全过；通过后源新P/RHS必须独立逐步重建，全部初始化/长失效恢复和全支持/实际输出50ms与完整控制链另验。同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS/VALIDATION/EVIDENCE_INDEX，精确本地提交不push或清理证据。当前仅已先冻结合同，尚未实现或实测，完整目标ACTIVE。

## 已验收前置原语的复现（2026-10-25）

目前只有Frame::proposal及原193身份映射实现；完整必要事务执行器/窗口/成本实验尚未实现或运行。对应CONTACT_DEMAND_PUBLICATION_PRIMITIVE_VALIDATION/EVIDENCE_INDEX，原门和一次实际事务规则不变。

已用Ubuntu22.04、GCC11.4/CMake3.22、Eigen3.4/GTest1.11/nlohmann3.10.5及原pinned HPIPM/BLASFEO，无新依赖；原既有依赖安装/散列合同沿本指南引用的CONTACT_SUPPORT_WORKSPACE_BUILD及CONTACT_COMPLETED_FAMILY_BUILD。实际两复制的完整commands/flags/source/环境在RUN，保留-O2/-Wall/-Wextra/-Werror/-fno-fast-math/-ffp-contract=off、OMP/OPENBLAS1。可在仓库根使用两个新目录逐次执行以下操作（PREFIX为原已存在pinned acados前缀，不能替换库版本）：

```bash
ROOT="$(git rev-parse --show-toplevel)"
PREFIX="$ROOT/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados"
COPY="$(mktemp -d /var/tmp/aruco-demand-proposal.XXXXXX)"
mkdir "$COPY/source"
cp -a "$ROOT"/src/aruco_precision_landing_cpp/test/contact*_offline "$COPY/source/"
export LD_LIBRARY_PATH="$PREFIX/lib" PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
cmake -S "$COPY/source/contact_demand_publication_offline" -B "$COPY/build" -DHPIPM_PREFIX="$PREFIX"
cmake --build "$COPY/build" -j2
ctest --test-dir "$COPY/build" --output-on-failure
DEMAND_PUBLICATION_BUILD="$COPY/build" python3 -m unittest discover -s "$COPY/source/contact_demand_publication_offline" -p 'test*.py' -v
```

预期35CTest/352GTest及15新Python通过。两完整源分别复制；不要把旧build或共享native可变工作区当隔离。旧24模块的命令/所需全部worker环境见RUN/check_old.py及四份old*_pass.json，源目录与build目录对应。原全仓验收必须在bash里source /opt/ros/humble/setup.bash和原sensor workspace setup后使用RUN/package_bash/package_incremental_commands.json中的等效生产树命令，不能在zsh直接source bash脚本；预期791零错误失败跳过。

身份映射仅离线读取元数据，CLI参数--root仓库根、--input原完整input SHA407112a9…ff0ca、--output尚不存在的映射路径；prepare.py重核原独立报告SHA1248b0cc…17997及12流散列。不含LP/GT/旧基/λ/点/cap输出；原275恰分12owner，映射SHA7f68ab15…127021。无发现数学导出demand_proposal_probe严格synthetic=true，只用于单元夹具；不得拿解析oracle导出冒充第193帧现场支持/非空或源资格。
