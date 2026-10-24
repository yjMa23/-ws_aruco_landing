# 整类当前支持构建

先读CONTACT_CURRENT_COHORT_SUPPORT；理论先于代码冻结。GCC11.4/C++17/CMake3.22、Eigen3、GTest1.11、nlohmann_json3.10.5、Python3.10标准库、既有数值读者的NumPy1.21.5/mpmath1.3.0与原pinned HPIPM/BLASFEO，无新依赖。模块test/contact_current_cohort_offline复用既有Frame、demand Backend、basis_direction、CurrentStateTaylor、CPJ日志和continuous_snapshot。

RUN=build/contact_current_cohort_20261024，CACHE=/var/tmp/aruco_current_cohort_20261024。源码盘仅22MiB，构建/隔离树/完整原始输入输出位于CACHE，retained_evidence永久保留；RUN保存源码、ELF、flags/link/cache、SHA、命令和证据索引，不清理旧证据。

仓库根执行：
```bash
RUN=build/contact_current_cohort_20261024
CACHE=/var/tmp/aruco_current_cohort_20261024
HPIPM_PREFIX=$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados
export LD_LIBRARY_PATH=$HPIPM_PREFIX/lib:${LD_LIBRARY_PATH:-}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cmake -S src/aruco_precision_landing_cpp/test/contact_current_cohort_offline -B "$CACHE/development" -DHPIPM_PREFIX="$HPIPM_PREFIX" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$CACHE/development" -j2
ctest --test-dir "$CACHE/development" --output-on-failure
export COHORT_BUILD="$CACHE/development"
python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_current_cohort_offline -p 'test_*.py'
```

实现顺序/验证：先公共方向/当前盒适配及held reference（合成边界、非有限、时钟、旧默认逐位）；再冷worker六组完整raw（严格点/有符号dual/族/残差/失败不丢）；再固定六进程父事务（输入白名单、启动/编码/输出时钟、错误拒绝）；最后独立Fraction读者绑定原P与原193所有实际q/pad/区间和36全cohort，重核非负性、残差外界、严格点、全局gap及完整窗口比较。没有档案点/λ现场初始化。

在空复制树按同命令隔离构建/单元，复用原ROS/OSQP环境全仓三包791；所有检查和预冻源码/ELF/库SHA完成后，固定原193实际只执行一次。任何失败不重试，完整输出保留。读者、回归夹具及文档可后置完善，同raw重新只读；不得重跑producer来修结果。按固定门写VALIDATION/EVIDENCE_INDEX并同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS；精确本地提交，不push，CSV/build/install/log/大证据不提交。

实际终态：固定原193仅32组/1294项，pitch第二组不紧后STOP；完整新窗口未执行。父汇总重复axis失败也保留，实际交付时钟缺失不补记；z单轴66.22ms已超25ms必要门。当前run.py CLI已锁定，只读reader.py/integer_reader.py/diagnose.py按--root/--inputs/--actual/--output参数核验原输出（整数读者不需root），禁止重跑真实193。修正后的execute函数仅用于合成完整1650/失败父路径测试。

最终20 Python需一起复制本模块fixtures目录；独立读者的既有NumPy1.21.5/mpmath1.3.0仅用于后置旧200cell几何，不在worker运行输入中。完整数学结论/缺失窗口/失败时钟/外置永久证据与SHA以VALIDATION/EVIDENCE_INDEX为准。完整源、观察→采用、命令接触驻留及全目标未完成。
