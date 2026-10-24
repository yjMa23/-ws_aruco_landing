# 联合提案见证构建合同

先读CONTACT_JOINT_PROPOSAL_WITNESS。精确修改query_slot.hpp/.cpp新增只读numeric_point getter及单元；persistent_axis.hpp/.cpp增加默认空ProposalSink、同步ProposalView及单元。默认路径无新点复制/新记录/新求解，旧数据与所有失败不改。新增test/contact_joint_proposal_witness_offline的mean.hpp/.cpp、mean_test.cpp、export_proposals.cpp、runner/独立reader及CMake；新export沿原capture194 main，使用当前源码，仅显式hook模式增加另流。

依赖沿用原GCC11.4/C++17/CMake3.22、Eigen3.4/GTest1.11/nlohmann3.10.5/OpenSSL3和pinned HPIPM/BLASFEO acados库。显式HPIPM_PREFIX与原capture配置相同的build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados，核实际头/库/ELF/ldd SHA，不安装依赖。Release、O2/禁fast-math/禁FMA contraction/FE_TONEAREST及MXCSR0xe040=0。新CMake add_subdirectory当前persistent森林模块，完整旧测试一起构建；源树空复制独立重建含相邻依赖/fixtures，外置pinned库显式声明。

RUN build/contact_joint_proposal_witness_20261024；算法前冻结本文/理论/四个共享文件。先复现getter缺失与RHS/append旧点不可直接读取、合成均值严格/仅numeric/盒/错维/非有限/期限/舍入/原失败/缺点测试。旧默认输出与新hook共享物理字段、支持调用数/所有旧FAIL须同原194；原producer/输入/source/capture SHA和非计算时间mask来自旧封存，不能随意新增屏蔽字段。新提案P完整输出仅100/193，collector在回调时过滤，源其他所有帧仍执行/计时。

全部源/依赖/ELF/输入/原报告先复制核SHA，再唯一一次新194 hook回放，保留完整原stdout和另流/失败/初始化及10ms/90%与50ms失败门。默认194回归也仅一次；独立scalar/时钟/旧完整reader按旧接口重核，不能用字段对比替代原行资格。完成共享原语旧C++/旧source Python及新测试、隔离构建；全仓按AGENTS规定环境build/test/test-result新日志，无节点。失败不参数搜索或扩大源/5500/caltest。同步SYSTEM/NEXT/HANDOFF/README/OPERATIONS与结果索引，精确本地提交排除CSV/build/install/log/大型归档，不push/删除证据。

实际运行环境必须显式 `LD_LIBRARY_PATH="$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"`，供HPIPM的间接BLASFEO依赖定位。首次测试未设此环境的六个加载失败与固定均值0.3断言误差均保留；按声明的逐项binary64均值核对期望，不改算法或门。配置/构建/ctest和export均使用新RUN路径；隔离树同样显式传该外置pinned前缀和环境，不称全外部依赖已内置。


实际终态：固定均值188<248且15.145288ms>10ms，runner已锁，禁止重复实际194或调参。代码/依赖/ELF与两次实际输入/输出在相应frozen目录可取；先核VALIDATION/EVIDENCE_INDEX。纯读者核验写新独占输出，例如：

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_joint_proposal_witness_offline -p 'test_*.py'
PYTHONDONTWRITEBYTECODE=1 python3 src/aruco_precision_landing_cpp/test/contact_joint_proposal_witness_offline/verify_integer.py --root . --proposals build/contact_joint_proposal_capture_20261024/proposals.jsonl --report build/contact_joint_proposal_witness_20261024/independent_report.json --output NEW_REPORT.json
```

原Release构建：`cmake -S src/aruco_precision_landing_cpp/test/contact_joint_proposal_witness_offline -B NEW_BUILD -DCMAKE_BUILD_TYPE=Release -DHPIPM_PREFIX="$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados"`，随后`cmake --build NEW_BUILD -j2`及显式上述LD_LIBRARY_PATH下`ctest --test-dir NEW_BUILD --output-on-failure`。合成/单元可重验，不运行实际export；空复制源须含test相邻模块与全部fixtures。已完成两树构建，不需为交付重复实际源。
