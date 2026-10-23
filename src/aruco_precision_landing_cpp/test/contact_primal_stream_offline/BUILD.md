# 完整行可行见证与连续原始流构建

先读docs/theory/CONTACT_CAUSAL_JOINT_SUPPORT.md。当前阶段仅test-only数值内核和固定电池准备/独立核验；不是新source登记或完整闭环交付。实现前冻结该理论/本BUILD及三份独立设计review，之后再写代码。

落点为本目录：joint_support.hpp/.cpp（typed phase/support结果，复用原Session/native/Interval）、joint_probe.cpp（固定case协议/真实原始尝试输出）、单元测试、准备工具和独立Python读者。完整原物理行由既有rebuild_rows恢复，只加只读快照observer以避免复制其RHS逻辑；旧CLI默认输出/数学必须逐字回归，原共享源及旧测试覆盖不能省。模型声明/版本与每个消费witness分别输出，不逐query回显整个A/b。

依赖复用C++17、Eigen3.4、nlohmann_json3.10.5、GTest1.11、OpenSSL3和原固定HPIPM/BLASFEO私有prefix；不安装或升级。Release/-O2/-fno-fast-math/-ffp-contract=off；原ROBUST100/1e−9保持。私有prefix为build/contact_lossless_proof_source_20261019/frozen_source/repo/vendor/acados，运行显式LD_LIBRARY_PATH为该lib；HPIPM SHA dd5db38c0066b727e06eb3e1b43f7e34a4f995f865d2b40f86c8504557126bf1，BLASFEO SHA9c3e3365a6ae952069e1d17af46e5d35430657f17d18c4583d917170893e9426。系统编译器、cmake、Python及独立LP发现/精确算术依赖在执行前逐版本/SHA登记，不从其他前缀偷链。

```sh
cmake -S SOURCE/contact_primal_stream_offline -B NATIVE \
  -DCMAKE_BUILD_TYPE=Release -DHPIPM_PREFIX=PINNED_PREFIX
cmake --build NATIVE -j2
ctest --test-dir NATIVE --output-on-failure
```

数据流：原194观测及原capture/完整模型/七端点输入→既有逐次行重建+只读case快照→固定120小屏→独立完整行/方向/非负/精确残差/紧致性→门过后固定1088phase/15340支持→独立数学→门过后三对完整成本→门过后同参考200cell窗口。准备输入本身不求解，不给producer旧λ/primal/L/逆；独立LP仅在评测侧发现可行下界，原完整行逐Fraction重核。

量化门及停止以理论为准，不在运行后改：120全过；全1088phase和15340支持全过且直接LS≥90%；三对完整outer各≤80%control、cold100及193各必要业务≤450ms；完整窗≥160ms/假定50ms后≥110ms。它们都不替代完整因果源50ms和真实可达采用门。任一FAIL停止，不调顺序/solver/precision/seed、不补正式cal/test。

测试覆盖：QR非有限/rank/box/完整行拒绝、base/refined坐标错配、负原λ/微负、零q、坏基/循环/solver失败/一次fallback、重复/错版本/append未升RHS/乱序/非有限/stale/超时不可采用、受损数值证书与缺漏计数。所有实际失败/部分前缀/命令/环境/退出/输出SHA保留。输出RUN为build/contact_primal_stream_20261023，所有新结果独占创建，不覆盖旧源/ELF/FAIL；共享rebuild的旧普通行重建/相关Python与GTest一并回归。

交付按文档在冻结小源码链+固定私有库的等效隔离环境重新构建/测试，证据实际写出/fsync/重开逐SHA/size/mode恢复；系统依赖明确外置，不假称干净机。最终全仓colcon和完整五场景离线观测闭环仍是全目标未完成项，不运行SITL或实机控制。

独立120查询下界用prepare_lower.py生成，仅供评价，工具不接收或读取新producer输出。固定84个future从旧direct_future/endpoint的已证lower_point_exact按模型、符号、tau和原direction逐字SHA绑定，再对当前完整A/b与unitbox逐Fraction复核。其余36个current PVA各仅一次scipy highs-ds，presolve=False、maxiter=100、primal/dual/ipm三tol均1e-9，完整原行保留且bounds=[-1,1]；重复同一unitbox不改变可行域。独立raw.x仅作既有lower_vertex候选：固定按归一化距离/原行ID排序，先全行贪心独立基，再枚举最近n+3面中的n面，逐Fraction解和全行复核。传入重建的upper固定为精确Σ|q|，不消费新producer上界，也不调候选集或重试。若旧函数已得到足够精确的可行binary64点则直接保留其精确有理值；零q仍执行本条固定独立LP。

工具先独占写method_before_execution.json，包含所有输入/旧报告/数学helper SHA及实际scipy/numpy版本；每条LP返回或抛异常后，先把完整raw/status/elapsed独占写入lp_raw/并fsync，再进行精确重建。attempts.jsonl保留全部120条成功或失败；失败留缺L，固定覆盖结束退出1，不调用第二配置、不向producer提供oracle seed。lower_witnesses.json直接供verify_joint.py的--lower-witnesses使用；其中“下界齐全”不证明新候选紧致性或source资格。解释器启动及最终写出需外层receipt计时。工具与方法须先由主任务登记冻结，之后才允许实际36次LP；即使producer数值失败也可完成独立评价保存反例，但不能据此进入完整电池。

```sh
python3 SOURCE/contact_primal_stream_offline/prepare_lower.py \
  --inputs RUN/inputs/screen.jsonl --output-dir RUN/independent_lower_once
```

当前结果为STOP，见CONTACT_CAUSAL_JOINT_SUPPORT_VALIDATION/EVIDENCE_INDEX。只读重核已存失败：

```sh
PYTHONDONTWRITEBYTECODE=1 python3 -B -m unittest discover \
  -s SOURCE/contact_primal_stream_offline -p test_stopped_fixture.py -v
python3 -B SOURCE/contact_primal_stream_offline/verify_joint.py \
  --inputs RUN/inputs/screen.jsonl --raw RUN/first_screen/raw.jsonl \
  --lower-witnesses RUN/independent_lower_once/lower_witnesses.json \
  --output NEW_REPORT.json
```

第二命令预期exit1、certificate120/120、tightness117/120；输出必须新路径，不覆盖原报告。需要原外置complete模型/capture/七端点direction/report按工具内固定SHA准备，不能把缺依赖或单fixture通过写成完整重放。无需也不得重跑已停候选的完整battery/成本/新source。新52组纯合成/保留fixture可用test_*.py独立运行；test_probe_contract.py采用--binary/--run专用入口，仅37玩具/零q/transport异常，无实际120。旧test_rebuild_rows.py需要专用binary+原prefix argv；通用discover的首失败已保留，不改旧测试掩盖入口。
