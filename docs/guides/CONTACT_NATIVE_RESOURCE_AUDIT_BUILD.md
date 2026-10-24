# 原生资源有限审计构建

先读CONTACT_NATIVE_RESOURCE_AUDIT。不新增C++求解器或依赖，沿GCC11.4/C++17/CMake3.22/GTest1.11、Python3.10标准库、原pinned HPIPM/BLASFEO；原native_support/export_native源码完全不改。新test/contact_native_resource_audit_offline只含原输入白名单准备、固定runner、两个只读数值/成本读者及小夹具回归，复用原Fraction/整数工具。

RUN=build/contact_native_resource_audit_20261024，CACHE=/var/tmp/aruco_native_resource_audit_20261024。源码盘余35MiB，新构建/空复制源/实际原始输入输出置CACHE；retained_evidence是外置保留证据，禁止作为缓存清理。源码/原生ELF/flags/link/cache/动态库身份/精确命令留RUN，原失败/输入/基准/归档不删除。

仓库根命令：
```bash
RUN=build/contact_native_resource_audit_20261024
CACHE=/var/tmp/aruco_native_resource_audit_20261024
HPIPM_PREFIX=$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados
export LD_LIBRARY_PATH=$HPIPM_PREFIX/lib:${LD_LIBRARY_PATH:-}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cmake -S src/aruco_precision_landing_cpp/test/contact_native_support_offline -B "$CACHE/development" -DHPIPM_PREFIX="$HPIPM_PREFIX" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$CACHE/development" -j2
ctest --test-dir "$CACHE/development" --output-on-failure
python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_native_resource_audit_offline -p 'test_*.py'
```

将native_support及其直接interval头、审计Python模块无缓存复制到CACHE/isolated/source/test，以同命令构建7原native测试；新Python两个复制源与三包791按原ROS/OSQP环境执行，不起节点。准备程序从02df…49921f白名单生成六模型/132组P/q metadata和export_native原有文本输入（首行数量、各请求id/n/m/phase及原row-major A/b/q），不含旧点/λ/GT。唯一实际runner显式计入输入编码、native初始化/prepare/solve/certify、输出/压缩fsync/退出，保留全部样本；导入前准备与实际运行范围分列。Fraction与独立整数有理算术各自读取原全P/固定L作后置评价，不进入执行输入。

先通过测试/隔离构建/全仓791并冻结协议/ELF/库/输入，才唯一132原语。prepare≥1ms且占total≥20%的预门不通过则STOP allocation-only，禁止调门/重测/接完整source；通过也只允许另冻同形状/版本数据重装及冷复位等价实现。同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS及结果索引，精确本地提交；CSV/build/install/log/大型原始证据不入提交，不push。

执行后结果：prepare1.549169ms/total47.236370ms=3.2796106%，低于预冻20%优先门，allocation-only STOP，未实现Workspace/复用缓存，原run.py入口锁定。独立只读核验使用reader.py和integer_reader.py（--root、--actual、--output）；完整历史执行命令/可执行/执行前源码在RUN/actual_command.json和frozen_execution，禁止改门重测。

新最终16 Python两树通过；一般有理点直接用整数分子/分母gcd约分，不假定dyadic，也不强转浮点。原native C++/profile/失败门不改，旧失败/输入/基准及22456B真实反例全部保留。后置只读raw状态校验增强不改变已有结果，最终复制报告仍须同原SHA；精确身份和范围见VALIDATION/EVIDENCE_INDEX。
