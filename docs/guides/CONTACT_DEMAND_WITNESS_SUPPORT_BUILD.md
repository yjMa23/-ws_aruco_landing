# 按需严格下界支持构建

先读CONTACT_DEMAND_WITNESS_SUPPORT；新RUN build/contact_demand_witness_20261024。最小共享修改仅test/contact_row_cone_offline/kernel.hpp/.cpp：solve默认空lower函数保持旧路径，新Result保存lower_requests，懒请求模式省去强制首叶点。原21测试必须逐项通过；新模块test/contact_demand_witness_offline先加普通GTest再实现。中文Doxygen，C++17/Eigen3.4/GTest1.11/既有Interval、FE_TONEAREST/MXCSR保护、O2/禁fastmath/禁FMA保持。

后续本模块独立backend/probe复用当前query_slot与WitnessBank/native固定HPIPM，明确HPIPM_PREFIX=build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados，运行显式LD_LIBRARY_PATH指向其lib；无新增依赖/配置/重试。真实screen源只读原row-cone live input（全部原P/q/c/时钟，已无旧λ/点），实际前冻结源/头依赖/ELF/库/输入/理论；输入与评价读者分离，评价不进producer。raw所有upper/lower事务在判断失败前立即写出，单次无summary也保留前缀；初态构造与全失败/慢样本计费，screen外不claim源50ms。

新/旧合成与Python读者异常、完整空复制源Release严格按显式pinned依赖构建，真实必要门按理论一次执行。独立Fraction核原行非负/残差/严格点与670完整义务，不重用native QR；另一整数点核验不调用求解器。冻结输入不准追加旧oracle字段。全仓同已隔离生产树规定三包build/test/test-result，日志在新RUN，无节点。若真实必要门FAIL则锁runner、保留小反例及所有外置证据，不继续参数搜索/5500/source/caltest。同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS和结果索引，精确本地提交，不push。原静态/因果/旧STOP原语可复用，但不能将其资格扩大。

旧现场后端只做合成共享接口回归：配置另加CONTACT_ROW_CONE_LIVE=ON、LPSOLVE_INCLUDE_DIR="$PWD/build/contact_persistent_lp_design_20261023/dependency/headers_prefix/usr/include/lpsolve"、LPSOLVE_LIBRARY=/usr/lib/lp_solve/liblpsolve55.so（原CMake固定SHA f7c840303366f87ea113c44a8aa1d3eaeca9eafbec72d716d9c84e25636c1576）。仅旧7项单元，不运行旧真实STOP。新probe不链接LPsolve，仍只既有pinned HPIPM。开发/复制源采用同配置，显式LD_LIBRARY_PATH。


终态：唯一真实670数学全过、冷数学74.616491ms>25，固定配置STOP；run.py入口已锁，不能再实际回放/换profile/精度/次数。保留运行时原runner及读者在actual/frozen_source，后置literal/类型强化的v2同raw报告完全同一。

已复现Release命令：`cmake -S src/aruco_precision_landing_cpp/test/contact_demand_witness_offline -B NEW_BUILD -DCMAKE_BUILD_TYPE=Release -DHPIPM_PREFIX="$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados" -DCONTACT_ROW_CONE_LIVE=ON -DLPSOLVE_INCLUDE_DIR="$PWD/build/contact_persistent_lp_design_20261023/dependency/headers_prefix/usr/include/lpsolve" -DLPSOLVE_LIBRARY=/usr/lib/lp_solve/liblpsolve55.so`，`cmake --build NEW_BUILD -j2`；随后显式 `LD_LIBRARY_PATH="$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" ctest --test-dir NEW_BUILD --output-on-failure`。空复制源需复制整个test含相邻模块与fixtures，显式相同外部依赖，已完成85测试，不称库全部内置。

只读新Python：`PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_demand_witness_offline -p 'test_*.py'`。独立读者 `reader.py --source build/contact_row_cone_support_20261024/incremental_actual/input.json --input build/contact_demand_witness_20261024/actual/input.json --raw build/contact_demand_witness_20261024/actual/raw.cbor --output NEW_REPORT.json`，整数 `integer_reader.py --input .../actual/input.json --raw .../actual/raw.cbor --output NEW_INTEGER.json`，必须用新独占输出；不启动native。旧20需ROW_CONE_PROBE=NEW_BUILD/row_cone/row_cone_probe；旧现场18需ROW_CONE_LIVE_PROBE=NEW_BUILD/row_cone/row_cone_live_probe，只合成回归，无旧真实STOP重跑。
