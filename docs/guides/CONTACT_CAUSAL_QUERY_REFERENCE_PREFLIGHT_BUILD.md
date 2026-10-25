# 完整查询与端点共同参考有限前置核验构建

先读CONTACT_CAUSAL_QUERY_REFERENCE_PREFLIGHT；两文件在代码前冻结。新增test/contact_causal_query_reference_preflight_offline，仅实现端点共同参考小核及同P/同参考完整窗口的独立数学核验，不实现/运行新完整producer，也不重跑已STOP策略。先冻结新RUN/外置证据/代码前合同、所有原输入/源码/失败/基线保护SHA；原24actual由原EVIDENCE_INDEX.json核，不覆盖旧日志。

C++17仅复用原Interval和GTest，提供固定H端点中点/割线参考、参考差外向区间小函数及有限六轴probe；不改旧Axis/QuerySlot/solver/默认源/安全门，不使用GT或参考作实际状态。普通C++单元先覆盖正常/非对称/舍入/非有限/逆序/溢出、固定H/时域/导数错误与非零参考差；两个初始空build完成全部CTest。依赖为现有GCC/CMake/GTest/nlohmann_json（若probe需要），不新增安装。

Python独立读者复用原Fraction/80位证书/物理函数/几何核；先测参考舍入及精确常数平移、三次连续多项式端点/重根/负判别/内部驻点/退化/边界、不能用两个时间区间重复相加、原物理A/J/全部模型和200cell/延迟窗口不变、错输入/版本/非有限/时钟unknown不填0。仅从原两端已证区间生成固定参考，C++probe和Python系数逐位同；公平baseline由原绝对current p/v/a与J直接重建完整多项式，候选由同P原端点/物理界重建，全部四球/5mm/完整窗口都核。报告原与新共同参考两对baseline/物理窗口，注明旧参考/1650current及全部cap/RHS费用没有预付给新source。

新完整性能算法已由常数平移不变量判定不能仅靠此参考达到85%门；该有限审计只给数学必要机会和明确未付业务，不调参或执行完整事务。两个独立源码复制同报告、禁止Popen/native LP；C++probe只做6轴标量参考，不是预测源或性能通过。相关旧证书/源安全回归及原三包791，小真实夹具与全部错误保留。同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS及VALIDATION/EVIDENCE_INDEX，精确本地提交不push。理论不能解释联合工作/全部时钟费用就不推广新完整算法，source/adoptable/fullgoal=false。

## 已验证环境与复现

Linux x86_64、GCC11.4.0/CMake3.22.1/GTest1.11.0/nlohmann_json3.10.5，Python3.10/NumPy/mpmath沿用现有依赖；具体版本/路径见RUN/delivery_dependencies.json。FE_TONEAREST且FTZ/DAZ关闭，C++17、-fno-fast-math、-ffp-contract=off，未安装/升级依赖。新模块有自己的CMake目标，不注册生产运行入口。复制完整仓库test目录保留相对header/Python依赖；两个新目录各按以下命令构建，不覆盖既有证据：

```bash
cmake -S "$TEST_COPY/contact_causal_query_reference_preflight_offline" -B "$REFERENCE_BUILD"
cmake --build "$REFERENCE_BUILD" -j2
ctest --test-dir "$REFERENCE_BUILD" --output-on-failure
PYTHONDONTWRITEBYTECODE=1 REFERENCE_BUILD="$REFERENCE_BUILD" \
  python3 -m unittest discover -s "$TEST_COPY/contact_causal_query_reference_preflight_offline" -p 'test*.py' -v
```

REFERENCE_BUILD需是不存在的新构建目录。预期reference_test、reference_probe；各1CTest/11GTest，交付17Python。Python的3个probe用例需要REFERENCE_BUILD，缺失不能静默跳过。输入/映射/原actual路径由原全轴位置EVIDENCE_INDEX.json定位；取本RUN已保留的六轴PROBE_INPUT（独立读者还会重新推导并核一致）后：

```bash
"$REFERENCE_BUILD/reference_probe" --math-only "$PROBE_INPUT" > "$NEW_PROBE_OUTPUT"
PYTHONDONTWRITEBYTECODE=1 python3 "$TEST_COPY/contact_causal_query_reference_preflight_offline/audit_reference.py" \
  --root "$REPO_ROOT" --input "$ORIGINAL_INPUT" --mapping "$ORIGINAL_MAPPING" \
  --actual "$ORIGINAL_ACTUAL" --probe-input "$PROBE_INPUT" --probe-output "$NEW_PROBE_OUTPUT" --output "$NEW_REPORT"
```

输出路径必须未存在。已执行包装器RUN/read_once.py完整记录probe输入生成/ELF校验/独立核验/编码fsync，之后Popen禁止；probe只有六轴标量数学，不能用它运行预测/控制或旧LP原型。两个完整读者同SHA63f1b79b…9dfd1e，原参考110/160ms与新共同参考95/160ms分列；原160ms没有进一步延长，联合族工作减少不记任何参考收益，reference-only完整性能方案STOP。相关两目录各705旧回归、原三包791全过，无跳过。原错误/初始构建/失败用例/旧源副本/原输入/冻结baseline及15544B实际夹具保留，当前源/命令/完整目标均未资格化，后续唯一入口见NEXT。
