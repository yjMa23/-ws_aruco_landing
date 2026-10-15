# 实际恢复后再次提交：离线构建与复现

2026-10-13，最初runner方案在实现前登记，理论/I/O/失效/验收先见[契约](../reference/CONTACT_RECOVERY_RECOMMIT.md)。最终范围包含 `test/contact_common_mission_offline` runner/CMake 的默认OFF开关、新 `test/contact_recommit_offline` 测试/独立重放，以及首次实际失败后先补理论再实现的最小公共window DTO与循环扩展：默认0的软搜索budget/cursor、默认空的实际 `prepared_request` 取证。公共core这些字段默认保持原行为；原plant、冻结baseline、generator、数学/安全门和参数不改。

复用已存在 C++17/GCC12、CMake3.22、Eigen3.4、GTest1.11、Python3.10/NumPy1.21/PyYAML6、原 OSQP1.0/OsqpEigen0.11.2、PX4 native源码及 acados/HPIPM/BLASFEO 与已封存 FULL terminal_landing 库。所有版本按实际配置/依赖 SHA 再核验，不安装新依赖；使用与原共同任务相同 package/native/math/library，仅编译新 runner。

```bash
cmake -S src/aruco_precision_landing_cpp/test/contact_common_mission_offline \
  -B "$RECOMMIT_BUILD" -DPACKAGE_ROOT="$PACKAGE_ROOT" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DPython3_EXECUTABLE=/usr/bin/python3 -DPX4_SOURCE="$PX4_SOURCE" \
  -DCMAKE_PREFIX_PATH="$OSQP_PREFIX" -DACADOS_PREFIX="$ACADOS_PREFIX" \
  -DTERMINAL_LANDING_DIR="$FULL_GENERATED" -DCONTACT_CANDIDATE_RESERVATION=ON \
  -DCONTACT_COMMON_DEFER_TRACE_EXPORT=ON -DCONTACT_COMMON_REFRESH_HANDOVER_ANCHOR=ON \
  -DCONTACT_COMMON_FIXED_STEP_REFINEMENT=ON -DCONTACT_COMMON_FIXED_STEP_NOMINAL=ON \
  -DCONTACT_COMMON_SLEW_RECOVERY=ON -DCONTACT_COMMON_GENERATE_OPPORTUNITIES=ON \
  -DCONTACT_COMMON_LONGEST_HORIZON_FIRST=ON -DCONTACT_COMMON_CONTINUE_AFTER_RECOVERY=ON
cmake --build "$RECOMMIT_BUILD" --target contact_common_mission_test --parallel 1
ctest --test-dir "$RECOMMIT_BUILD" -R '^contact_common_recommit_test$' --output-on-failure
/usr/bin/python3 src/aruco_precision_landing_cpp/test/contact_recommit_offline/test_recommit_reference.py \
  --build "$RECOMMIT_BUILD" --prior-cases "$PRIOR_COMMON_CASES" \
  --output "$RECOMMIT_BUILD/independent_recommit.json"
```

`RECOMMIT_BUILD` 指向新的可执行 tmpfs 目录；记录真实绝对环境值到配置 artifact，但源码不硬编码用户目录。默认 OFF 的旧48测试仍保留原第一次 checkpoint 即结束行为；新 GTest filter 单独生成五正例+四负例，不重新覆盖原48封存。独立重放直接运行，避免 CTest fixture 意外重新采样；按当前精确 snapshot 再运行 owner/window/原机会恢复相关回归。

先完成 theory→准备正/负测试→最小 runner 分支→真实 solve/native/唯一消费/积分→独立全部重放→相关回归→专属报告。首次实际 FAIL 保留；只有实际修复引入的新 snapshot 才另开新 raw 目录，不能反复跑挑选计时 PASS。完整50ms采样时不并发编译/压缩/重重放，tmpfs环境与原磁盘组分开解释。

持久空间限制下，预计新增 raw<150MB、压缩25–55MB，实际量先报告再封存。共同源和已有库按完整 SHA 与既有持久 archive 重用；新增 actual/requests/log/失败/源码差异完整保存、恢复说明逐文件可验证。共享 SYSTEM/NEXT/README 由主任务同步；本模块始终接触前资格，旧锁/FAIL及真实禁令不撤销。

首次实际 raw749MB（完整 acados curvature/linearization），超过原估计，须以实际压缩尺寸安排持久封存，不能删失败降占用。新组 source 可 symlink 旧封存 source，逐文件 SHA/字节核验；actual和诊断不可symlink首轮失败。

有界搜索补充理论登记后，最小公共 DTO 新增 `maximum_opportunity_attempts`（默认0）和 `opportunity_search_offset`（默认0），只在 WAIT 显式非零预算时旋转原全端点并限制每tick最多2attempt；pending优先及COMMIT原锁保持。新 runner 记录20个 tried/untried和跨tick过期端点。追加默认/越界/旋转/pending单测；guide命令不变，新增协议仅新recommit测试显式设置，原48/default输入不变。并行purpose/proof接线已由另一模块落稳，搜索patch不覆盖其构造/guard/两delay调用；实际构建隔离完整源码 snapshot，独立记录scope差异。

有界实测HEAVE失败后，新增默认OFF `CONTACT_COMMON_DELAYED_REENTRY`，其余构建参数不变；新空组在命令增加 `-DCONTACT_COMMON_DELAYED_REENTRY=ON`。只复用原core前缀/receipt接口和原history门，recorded request必须实际保存 offset1/future x0，而不是创建时的offset0源请求；pending evidence深复制计时，receipt单独记录并把实际测量/原source身份和接受candidate封存。新组完整五正/四负再次实际采样，不能复用有界组四PASS充当新协议资格。

实际隔离构建使用GCC11.4（原“GCC12”泛称以此纠正）；源码snapshot需同时包含原 `results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/manifest.json`，或显式传原SHA核验的 `-DPIRMPC_PROFILE_MANIFEST`。首次snapshot遗漏该已有依赖的configure exit1保留，补齐后exit0，不依赖未记录的文件。

最终验证在 `validation_source` 的冻结源码上隔离构建，configure/build/9组actual/直接独立均exit0。完整命令不是上方模板的隐式环境：专属RUN中 `configure_validation.result.json`、`build_validation.result.json`、`actual_validation.result.json`、`independent_validation.result.json`保存实际argv/env/exit/logSHA，`validation_compiled_dependencies.json`保存779个实际编译依赖SHA。后续共享runner observed/scope接线不属于这次被测snapshot。

最终新继续分支的ack/timeout/manual出口在停止前关闭原完整周期timer，只有原新分支受影响，旧default48未改变。逐tick一次记录核验在 `termination_timing_audit.json`：2813周期含9末周期，0miss；此前delayed2804周期遗漏9末周期，原记录永久保留，不重建旧时间。delayed/validation18个actual/native文件逐字节相同，validation不是新增held-out输入。下一任务若要收齐旧default48出口必须显式默认OFF recorder再实际测量，不能用此九组资格追认旧48。

封存最终采用标准tar.xz/preset6（8MiB字典）和相似scene/tick相邻排列；不改成员名字/字节，没有自定义压缩编码。最初preset9因耗时和final guide范围纠正按父任务授权中断，实际−15退出、partial字节/SHA保留且不称有效archive。`build/contact_recovery_recommit_20261013/seal_raw_evidence.py` 的 `prepare`建立完整成员与外部source引用manifest，`pack --archive`打包，`verify --archive`逐成员SHA核查，`restore --archive --destination`在新目录恢复并逐文件核查；空间有限时按phase/scene小组逐次恢复并验证，只回收验证副本。对象文件可按完整SHA和对应source/config重构，原已有依赖库按精确路径/SHA复用；所有actual raw/失败/配置/源码/binary/XML/独立结果保留。原source从 `external_source_refs.json` 指定的既有持久archive恢复原字节，对3000个输入和四组12000个原路径逐个核验。raw源3000均与原封存相同，不把缺少原archive时重新生成的数据称作精确恢复。

最终archive185,186,932B/SHA789155e7fad31eeb7237388cb067905920aadc387c8679075dc3dd2468ca1c8f，完整成员真实write→另read SHA验证exit0。持久路径和全部命令见专属RUN，第二次ENOSPC partial/log/exit也完整保留。同名cache恢复命令是 `/usr/bin/python3 build/contact_recovery_recommit_20261013/restore_raw_cache.py --destination "$NEW_EMPTY_RECOMMIT_CACHE"`；恢复全部科学数据及source，但不恢复可重构的CMake对象。完整规范archive树可直接标准 `tar -xJf`，原3000source再按member/SHA从旧archive取原字节。
