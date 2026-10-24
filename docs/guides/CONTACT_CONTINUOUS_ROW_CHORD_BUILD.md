# 联合未来原行弦证书构建

先读CONTACT_CONTINUOUS_ROW_CHORD。C++17/GCC11.4/CMake3.22/Eigen3/GTest1.11/nlohmann_json3.10.5、原pinned HPIPM/BLASFEO；Python3.10及既有NumPy1.21.5/mpmath1.3.0独立读者，无新依赖。

新test/contact_continuous_row_chord_offline复用Frame/demand/原basis方向/CPJ/几何。只增解析q/曲率/凹弦界及固定runner/独立读者；共享continuous_snapshot增原几何函数的校验入口，旧默认计算体/物理门不改。C++关键接口中文Doxygen。

RUN=build/contact_continuous_row_chord_20261024，CACHE=/var/tmp/aruco_continuous_row_chord_20261024。全部构建/隔离源/冻结源与ELF/原始输入输出/报告存CACHE/retained_evidence，RUN只symlink索引；不当缓存清理。源码盘满前的空理论草稿已保留；四个已结束原始归档155461472B仅原样外置，逐SHA/size/mode核对并保留原路径symlink，没有删证据。

仓库根：
```bash
CACHE=/var/tmp/aruco_continuous_row_chord_20261024
HPIPM_PREFIX=$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados
export LD_LIBRARY_PATH=$HPIPM_PREFIX/lib:${LD_LIBRARY_PATH:-}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cmake -S src/aruco_precision_landing_cpp/test/contact_continuous_row_chord_offline -B "$CACHE/development" -DHPIPM_PREFIX="$HPIPM_PREFIX" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$CACHE/development" -j2
ctest --test-dir "$CACHE/development" --output-on-failure
```

实现顺序：理论/BUILD→弦最大值/曲率/解析函数/非有限/坏时钟/舍入合成测试→独立全P端点与解析二阶余项核验→空复制隔离同构建、旧源/安全门及全仓三包791。模型白名单从原02df…49921f取全部94 z叶；旧参考只定义误差/作几何比较，不给现场点/λ/最优值。准备和每项输入保留SHA；前置通过后冻源/ELF/库/协议，唯一4cohort/376项，所有初始化/解析/失败/超时/编码/输出保留。

独立Fraction重核全部非负原行/box残差、严格点/版本，80位区间核解析q、端点pad、曲率、全94弦界和原/新本cell几何。两复制源读同raw报告须一致，不另求解或用GT。同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS及VALIDATION/EVIDENCE_INDEX，精确本地提交；不push，不提交CSV/build/install/log/大型证据。

## 实际停止状态及只读复核

唯一实际已于2026-10-24执行：376端点/188弦证明正确，但连续53.799/10.139µm、新cell5.039262mm及临界50.647008ms未通过50µm/5mm/25ms。当前row_chord_run.py入口锁定STOP，不能重跑。原预执行runner和命令仅供证据核对，保持在frozen_execution；当前只读使用：
```bash
RUN=build/contact_continuous_row_chord_20261024
RETAINED=/var/tmp/aruco_continuous_row_chord_20261024/retained_evidence
MODULE=src/aruco_precision_landing_cpp/test/contact_continuous_row_chord_offline
ROW_CHORD_BUILD="$CACHE/development" python3 -m unittest discover -s "$MODULE" -p 'test_*.py'
python3 "$MODULE/verify_row_chord.py" --root "$PWD" --input "$RETAINED/frozen_execution/input.json" --actual "$RETAINED/actual" --output "$RUN/new_readonly_report.json"
```
输出使用不存在的新名称，原始报告不覆盖。全部LD_LIBRARY_PATH/线程/PYTHONDONTWRITEBYTECODE仍按上节；27 Python含38844B精确失败fixture，无真实原输入执行。

隔离源为CACHE/isolated/source，复制test下contact*目录的.cpp/.hpp/.py/CMakeLists及<150KB的小fixture，保留相对路径；cmake -S其新模块目录 -B CACHE/isolated/build，使用同pinned HPIPM和Release配置，随后同ctest及ROW_CHORD_BUILD指向isolated/build的unittest。实际两树23CTest/221GTest/27Python，旧11模块和全仓791通过；完整命令/环境/exit在RUN对应日志和package_incremental_commands/environment中，无节点。

停止后的audit_failure.py按理论末节，只读原raw，先重跑独立数学读者，再枚举4脚×64必要误差盒角，给出固定表示线性预算floor及原计时嵌套账本。不得把LP外模型的角当物理状态，不能发表诊断小盒。两源读同输入/raw报告须一致；开发用小夹具覆盖包含关系、缺失字段及账本负差，不重新执行实际probe。此审计理论/BUILD追加在实现前另存audit_theory_before_code.sha256/.time。


只读归因已双源完成：原线性项floor5.009716mm；乐观端点盒5.029084mm；Frame29.588654ms自身超25ms。命令仍只读，输出另取新名：
```bash
python3 "$MODULE/audit_failure.py" --root "$PWD" --input "$RETAINED/frozen_execution/input.json" --actual "$RETAINED/actual" --output "$RUN/new_rejection_audit.json"
```
两审计同SHAa76f2ff3…a08d0，六新增单元合计最终27 Python；原C++与执行前冻结不改，未重跑原试验。下一合同见NEXT。
