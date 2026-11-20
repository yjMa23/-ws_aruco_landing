# Physical forecast 证据的无损列式表示

本文定义纯存储格式，不定义新物理模型、LP、可行见证、下界或资格。原数学 schema 仍为 `physical_forecast_v1`；原 P、query、证书、诊断与全部 binary64 数值不减少。Source 实际调用、world/end 接线、完整独评与50ms结论另行验证。

## 接口、落点与数据流

C++17头文件 `test/contact_observed_static_offline/physical_forecast_codec.hpp` 提供命名空间 `aruco_precision_landing_cpp::observed_static_offline` 的 `nlohmann::json pack_physical_record(nlohmann::json record)`。Python模块 `physical_forecast_codec.py` 提供 `unpack_physical_record(record: dict) -> dict`。均无IO、全局状态、数学运算或浮点类型转换。异常为C++ `std::invalid_argument`、Python `ValueError`。

Source::emit **先**加原 tick/episode/frame_id/axis_generation，再对Json调用pack，最后仍由原journal::Writer写CPJCB001。本组件不修改sensor_source.cpp、verify_source.py或shared journal；接线由它们的owner完成。非physical_bin记录的值完全不变；没有encoding的旧Python记录原样返回。默认false路径无physical_bin，因而没有格式或计算改变。

## 严格v1域

原physical_bin顶层必须有 axis,bin_count,index,key,model_id,observed,original_rows,queries,record,revision,rows,samples,schema（13键），允许原envelope四键 tick,episode,frame_id,axis_generation。拒绝其他顶层键、原始输入已有encoding/query_fields/diagnostic_fields、record/schema不符或queries非数组。codec不校验这些数学字段的数值意义，它们逐值保留。

每个原query必须恰有以下9键，按ASCII升序固定为：

`[derivative,diagnostic,linear_upper,query_pad,rows,sign,tau,upper,weights]`。

query缺键/多键均拒绝，不能推导或重造tau/sign/derivative。diagnostic必须为对象；允许键集合为 backend_attempted,cached,native,pivots,purification,reported_upper,stop,total_s,used_fallback。这些键可缺失，值可为null。native/purification及其他值内部作为原JSON值整体保留；不扩展递归白名单，不改变包括dense failure primal/dual在内的诊断。未知diagnostic顶层键拒绝，需显式新格式评审后才可扩展。

## 编码映射

仅physical_bin增加三个顶层键：

- encoding = `physical_bin_columns_v1`；
- query_fields = 上述固定9键数组；
- diagnostic_fields = 本bin所有实际diagnostic键的并集，ASCII升序、唯一，可为空。

顶层queries由对象数组变为9列tuple数组，每列原值保持。仅diagnostic列改为 `[mask, values]`。设diagnostic_fields为D=(d0,...,d(n-1))，mask是非负整数（不能是bool），第i位为1当且仅当原diagnostic含di。values按所有置位i递增顺序存原diagnostic[di]。例如D=[native,purification]，空对象→[0,[]]，{native:null}→[1,[null]]，{purification:null}→[2,[null]]。因此missing与null不同，null与false/0/-0.0亦不同。当前n≤9，mask≤511；只使用整数位运算。

解码严格要求physical_bin/schema/encoding版本、顶层键域及必需键、query_fields的固定顺序/唯一性、diagnostic_fields升序唯一且属允许集合、每行9列、diagnostic列恰2项、mask类型与0≤mask<2^n、values是数组且长度等于popcount(mask)。所有mask的按位或必须恰好覆盖diagnostic_fields，拒绝未使用列、未知高位/索引或多余值。任何未知版本拒绝，不能降级猜测。解码后删除这三个编码元数据并恢复原queries对象。

JSON/CBOR词法重复键必须由既有journal严格parser在构造dict/Json前拒绝；Source producer原生Json对象天然唯一。对象API无法回溯已被宽松parser覆盖的词法键，所以不得用默认宽松parser把外部文本先变成对象再宣称重复键已验证。本组件负责列名/索引/mask等仍可观察的重复与结构错误。独立测试CLI对外部JSONL也使用拒绝重复键的parser。

## 双射与binary64保持证明

令R为严格原域。每条query的固定列名与顺序唯一，故9列tuple可唯一恢复query键值。每条diagnostic的键集合由mask唯一恢复；每个置位值按严格递增索引恰使用一次，所以missing/null和各原值不混淆。并集唯一/升序/全部使用使wire域规范化，不存在额外空列表示。顶层其余字段逐值保留。因此unpack(pack(r))=r，对规范wire w亦有pack(unpack(w))=w。

映射只移动JSON节点，既不做加减/比较取整，也不把float/int/bool互转；嵌套数组顺序不变，所有有限binary64值（含负零、subnormal和相邻ULP）保持原位模式。shared CPJ/CBOR与gzip的既有无损性通过全流回读单独验证，而不由哈希替代数学。数值结果是否满足原1e-9及完整约束仍由原独立数学reader重算。

## 构建与TDD验收

沿用仓库工具链：C++17，系统CMake≥3.16、g++、nlohmann_json≥3.10.5、GTest；Python3标准库。没有新依赖，不链接Source或其18数学库。隔离构建目录为 `build/contact_observed_static_20261028/endpoint_recovery_20261107/physical_forecast_storage_probe_20261109/v2/build`；CMake工程仅构建新纯codec GTest和JSONL pack工具。原convert_prediction_journal以原二进制/运行库SHA闭包复用，shared journal不改。

执行：

```bash
cmake -S build/contact_observed_static_20261028/endpoint_recovery_20261107/physical_forecast_storage_probe_20261109/v2/cmake_project -B build/contact_observed_static_20261028/endpoint_recovery_20261107/physical_forecast_storage_probe_20261109/v2/build -DCMAKE_BUILD_TYPE=Release
cmake --build build/contact_observed_static_20261028/endpoint_recovery_20261107/physical_forecast_storage_probe_20261109/v2/build -j2
ctest --test-dir build/contact_observed_static_20261028/endpoint_recovery_20261107/physical_forecast_storage_probe_20261109/v2/build --output-on-failure
python3 -B src/aruco_precision_landing_cpp/test/contact_observed_static_offline/test_physical_forecast_codec.py
```

先测试后实现，保留C++缺头文件/实现和Python缺module的真实RED，再GREEN。GTest/Python至少覆盖missing与null、任意嵌套native诊断、全部envelope、负零/ULP/subnormal、非physical记录身份、未知版本/键/重复列、行长/mask/高位/popcount、不可变输入。

完整实际验收将原prototype28的14723 bin+1 begin补相同Source envelope后流经新C++pack→原converter encode→CPJ→gzip，再由原C++converter完整decode→Pythonunpack。对每条恢复记录逐typed JSON/所有float64位比较，完整CRC/EOF/SHA核验，非bin记录保持；pure_fixture_result仍单列、无Source world/end造补。保留原54.3MB CPJ/15.8MBgzip、旧预算和全部失败，新产物仅在v2。记录新bytes、CPU、工具/源码闭包，并复算完整functional+完整strict+资格prefixraw/gzip峰值，保留134个active帧、原112GiB/2GiB floors及25%经验余量。尺寸目标不作为成功前提；只有实际字节/结构完整往返才能声称codec通过，实际Source/数学/降落/实时仍需后续真实验证。

## 当前纯组件实际结果

隔离GTest4项、Python6项及CLI7例（含重复词法键）通过，缺实现RED与原54.3MB测量均保留。完整14724记录链可由下列命令在新的空证据目录/复制后的独占工作区复现；现有脚本使用xb/x，不能覆盖已封结果：

```bash
python3 -B build/contact_observed_static_20261028/endpoint_recovery_20261107/physical_forecast_storage_probe_20261109/v2/run_codec_probe.py
```

本次同一14723bin+begin实际完整typedJSON/1,985,457个float64位模式往返通过；begin原CPJ帧逐字一致。列式CPJ为29,284,632B，gzip为14,807,750B，原CPJ54,329,547B与gzip15,758,700B未改。未把约20MB猜测当验收门，也未为此加第二层表示。

原134个active available帧、完整functional与完整strict、25%经验余量及112GiB/2GiB floors/scratch均保留的条件表，当前aggregate余3.330GiB、ROOT余0.369GiB、EXT余5.230GiB。这些仅是基于样本与旧Source增长外推的条件算术，仍未准入。实际Source/world/end/admit/新数学reader及完整两case仍待测。视频仍预算1GiB；若以后以现有流式renderer、明确VBV maxrate/bufsize、完整合成编码/解码与keyframe QA数量像素上界实际证明0.5GiB，可另外释放0.5GiB，但本组件未改renderer/预算配置或画面/时长。
