# 零邻点异常状态等价执行构建合同

实施前读[理论/本机异常语义/完整门](../reference/CONTACT_ZERO_NEIGHBOR_EXECUTION.md)。依赖沿[拥有重叠BUILD](CONTACT_OWNED_OVERLAP_EXECUTION_BUILD.md)：当前x86_64/GCC11.4/glibc2.35/C++17/CMake3.22/Eigen3.4/GTest1.11/nlohmann3.10.5、原pinned HPIPM/BLASFEO、Python3.10/Fraction/NumPy1.21.5/mpmath1.3.0，无新包。固定平台外新增快路径禁用；标准库回退保留。

精准落点test/contact_joint_strip_offline/interval.hpp的neighbor零分支和必要xmmintrin依赖，新contact_zero_neighbor_offline放异常状态/子进程/完整probe与父读者；原normal路径、Backend/Frame拥有、12worker/主线程参考安排、solver/QR/生产不改。旧已停止执行二进制/源码/证据保持，实际新候选仅多此原语语义等价实现。

RUN=build/contact_zero_neighbor_20261025→/var/tmp/aruco_zero_neighbor_20261025/retained_evidence/run_index，CACHE同外置前缀。依赖安装/来源/完整HPIPM命令沿上一BUILD。

```bash
CACHE=/var/tmp/aruco_zero_neighbor_20261025
HPIPM_PREFIX=$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados
export LD_LIBRARY_PATH=$HPIPM_PREFIX/lib:${LD_LIBRARY_PATH:-}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cmake -S src/aruco_precision_landing_cpp/test/contact_zero_neighbor_offline -B "$CACHE/development" -DHPIPM_PREFIX="$HPIPM_PREFIX" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$CACHE/development" -j2
ctest --test-dir "$CACHE/development" --output-on-failure
ZERO_NEIGHBOR_BUILD="$CACHE/development" python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_zero_neighbor_offline -p 'test*.py' -v
```

新测试原libm强制实际调用，比较完整CSR（含denormal）/errno/位型及x87，覆盖全部64状态/四舍入/FTZDAZ/符号方向；隔离子进程取消三例屏蔽并保留状态，必须原样SIGFPE。继续原normal全指数/随机/非有限、2/7维全行证书、拥有/错对象/默认隔离/新代失效/陈旧乱序/FTZ/solver失败/超时及坏参考收齐前缀。共享全部相关旧读者/旧源11模块/原安全门、两树空复制构建和全仓791零跳过。

前置全过后原prepared重绑全275/spec/物理域/参考，保留绑定编码fsync全部成本；冻结源/ELF/库/input/flags/本机libm身份和旧保护身份后唯一新必要实际。两复制独立原全行Fraction+80位及原726非计时逐位同，完整25/450等任何失败STOP不调条件/掩码/安排/线程/精度/门重测，不接完整源/cal/controller。保存小真实失败/原P来源夹具、初始化/慢样本/全部旧证据，同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS/VALIDATION/EVIDENCE_INDEX，精确本地提交，不push。

本合同已唯一实测，完整27.268933ms>25且未见完整改善，固定CLI STOP；见[验证](../results/CONTACT_ZERO_NEIGHBOR_EXECUTION_VALIDATION.md)。仅本实验根CMake显式定义CONTACT_ZERO_NEIGHBOR_EXPERIMENT，默认无此宏；作用域隔离后实验probe ELF两树仍同原实测，默认原owned程序ELF同3848039，未回放真实输入。调用计数非耗时收益。全源50ms、新可达采用窗与真实命令接触驻留恢复及完整目标尚未通过。
