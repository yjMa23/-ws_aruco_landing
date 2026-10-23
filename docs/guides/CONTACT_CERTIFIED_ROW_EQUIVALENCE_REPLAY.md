# 固定等价行筛选的具体执行协议

此文是实现后的CLI/schema补充。原理论7683cec8…ca56e、原BUILD1b657270…eb008、实现前协议9ddcd667…fe10a及两设计审查保持原字节；不回写已冻结文档/协议。此补充自身及全部实际源码/ELF/工具在首次真实执行前另冻。当前数据仅已见development，不是未见资格。

工作目录为仓库根。构建沿BUILD命令，实际target为`equivalent_rows`、`equivalent_rows_test`、`row_probe`；两个CTest为15组GTest及SHA/不可采用字段self-test。只链接系统OpenSSL3.0.2、json3.10.5与测试GTest1.11，不链接/调用HPIPM或其他solver。旧Problem及Interval仅复用头定义，不修改共享代码。依赖前提为Ubuntu22.04/GCC11.4/CMake3.22.1/Python3.10，具体系统文件SHA与ldd另留收据，不称干净机资格。

## 固定数据及I/O

```
row_probe --self-test
row_probe --battery IDENTITY_REPORT_JSON < ORIGINAL_BATTERY_JSONL
```

仅第二条能构图：identity文件必须逐byte SHA=d655a469…2f895，含已资格2182个原case literal SHA；每case还核原完整little-endian binary64 A/b SHA。输入固定SHA6708c64e…1edce1b12，末summary及EOF再次核完整输入SHA，任何截断/多余/乱序/非终止行失败。没有自选子集或参数入口。`--self-test`只核SHA函数及H0输出，不消费真实行。

输出4365记录：2182组`equivalent_row_result`紧跟`equivalent_row_case_timing`，最后`equivalent_row_summary`。所有记录`proof_schema=contact_equivalent_rows_v1`、H_s=0、adoptable/source_gate_pass/full_offline_goal_pass=false。result绑定原id/literal/matrix/key/kind/frame/RHS/samples/三时钟，输出pairs/全部attempts/retained和parse、validation、construction_s。正栈完整流先于负栈，两者共享正面键；正负零按精确实数比较相等，但原输入bit与SHA不改。成功pop_order从1按整个case递增，失败为−1。

每attempt有sign/j/i/k、weights_valid/theta/beta、按列完成的residual区间、defect、has_bound/upper、accepted/reason/pop_order。权重失败时theta/beta为null、R为空、D=[0,0]、upper=null。区间失败保留已完成R与D前缀：每列先append R再加D，若D加法失败保留新R和旧D。只有完成最后T才has_bound=true，reason为IMPLIED或NOT_IMPLIED；局部权重/区间失败均不pop。所有失败均发表，无替换权重。

## 时钟、判定与停止

construction_s由核心在validate之前启动，包含全部完整输入有限性/形状/rounding检查、pair提取、全部栈尝试/失败、原ID映射与拥有结果结构的构造；不含调用方JSON解析/DOM编码/输出，后者由实际侧账和outer完整覆盖。parse_s、validation_s与JSON编码至result flush按互斥区间另报。第二timing包自身构造/flush与summary/EOF/父close/fsync不从完整进程/outer中消失，不把core20/10ms子预算称完整50ms。原0方向、phase义务及43重复矩阵全部保留，W/W'按原全部数量统计。

summary分别列frames/kinds/families与原门：两帧整数5W'≤W、六kind整数2*retained_rows≤original_rows、cold100/193 construction_s≤20/10ms。全部工程门通过native返回0；完成全部图但工程门失败仍输出完整summary，native返回1；协议/数值/I/O异常返回1且保留前缀。不能以exit0或单数学证明代替工程门，任何失败停止该固定结构路线。

唯一实际执行的完整父收集器为：

```sh
python3 -B src/aruco_precision_landing_cpp/test/contact_equivalent_rows_offline/run_rows.py \
  --binary FROZEN/row_probe \
  --inputs build/contact_primal_stream_20261023/inputs/battery.jsonl \
  --identity build/contact_exact_support_20261023/battery_identity_v2_report.json \
  --destination build/contact_equivalent_rows_20261023/first_battery --timeout 120
```

其中FROZEN为执行前收据中实际复制并核SHA的独占目录。outer从首次input/identity/ELF哈希开始，包含command fsync、startup、全部解析/构图/失败/输出/flush/父等待close/fsync/子退出。超时kill并wait回收，保留所有前缀；启动/哈希/open/Popen失败也写实际终态与已获哈希，已有目标目录拒绝覆盖。外解释器wrapper总wall另报。postrun输出哈希及exit收据时间另报，不扣轮询或慢样本。

独立数学与工程重核为：

```sh
python3 -B src/aruco_precision_landing_cpp/test/contact_equivalent_rows_offline/verify_rows.py \
  --inputs build/contact_primal_stream_20261023/inputs/battery.jsonl \
  --raw build/contact_equivalent_rows_20261023/first_battery/raw.jsonl \
  --identity-report build/contact_exact_support_20261023/battery_identity_v2_report.json \
  --output build/contact_equivalent_rows_20261023/first_battery/independent_report.json
```

读者独立逐操作标准库nextafter重放，并用Fraction核实际theta/beta非负、精确和1、每列残差、Σrho及上端充分性、全部栈决定/覆盖/DAG。D和T包的是已向外rho之和及相应b和，不能错误要求其下端也低于理想L1；理想L1只须≤已证上端。全2182原身份/前后依赖SHA、所有侧账和summary/gates均核。pass_math与工程prefilter_pass分开：图数学有效但工程失败是CLI exit1和STOP，仍不重新构图或重采样。

实际执行前先完成合成/故障、开发与隔离构建及独立源码审查，再冻结本补充/全部源/二旧头/ELF/读者/测试/工具和原输入身份。只运行一次真实电池；失败不换权重/处理次序/精度/门重试，不追加NNLS/支持电池/源/caltest。图通过也不授完整联合算法或闭环资格，剩余原始紧致性/连续窗/源50ms及全部离线接触驻留恢复验收保持。
