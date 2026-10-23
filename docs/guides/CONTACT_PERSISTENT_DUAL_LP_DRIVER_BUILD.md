# 持久事务静态驱动与独立证书核验

2026-10-23，先于driver/新读者代码，接续CORE_BUILD。原API旧FAIL及首core单元错误的日志/源码快照保留。core首失败仅为测试错误假定每个LP基都含n个原面；degenerate slack合法，原basis及其不完整face列表均须保留，不能补造独立下界。

`transaction_probe.cpp`读取原joint_case JSONL/单EOF，支持固定`--screen`（6/120/0phase）、`--battery`（2182/15340/1088）及仅合成测试`--synthetic`（6/120/0）。前两者在当前仍禁止执行，需实现/读者/隔离完成后另冻。原完整problem、stored A/b SHA、key/spec、frame100/193观测时钟、样本数、rhs_revision和query顺序逐项核验；不使用candidate/旧oracle/GT数据。每key持有Transaction，coordinates为去amplitude的当前spec序列化，case顺序作为事务revision。原A/b/q从当前完整case输入，driver不调整原cap/product/RHS，不冒称因果源已经实现。阶段因果重建仍另验收。

每个非零q/phase期限为从本次math开始的1s（静态开发中止门，不是源50ms），保存每次实际status/迭代/flags/raw库w/映射/canonicalw/row dual/原basis/证书及费用。更新、懒建及结果组装计math；完整parse/验证/hash/输出flush/case timing另记，outer及close/fsync由父收据覆盖，失败不删除。按实际frame累加cold/193 math，450ms为先冻的晋级门，1s并不放宽它。可采用/H_s/source/fullgoal始终false/0。

`verify_core.py`仅标准库及既有独立API读者的向外算子；独立使用原Problem+raw映射/非负w核完整B/C/U或phaseS/D、Fraction真实残差和原P严格点，重核numeric原顺序及最终期限。原producer point不能用作独立L；合成给解析严格可行点，真实screen沿既存固定独立lower_witnesses及原身份读者核，不新增LP/寻点。实际battery完整身份/独立L银行仍须专门接通并冻结，不因screen读者存在执行。

新增target `transaction_probe`，显式增加既存nlohmann_json3.10.5及OpenSSL3 Crypto，沿CORE_BUILD的显式lp-solve依赖/构建命令，产物在同native目录。新Python测试先仅用合成joint_case以及假raw异常/篡改，真实screen/电池输入不进入单元。必须覆盖完整EOF/额外记录/错序/非有限/时钟错位/matrix SHA/错误revision/输出失败，且重核原profile。隔离复制新模块、原Problem/Interval及所需独立reader模块后构建/测试，完整SHA/命令/系统库闭包留收据。开发与隔离通过前不冻真实执行；通过也不代表tightness/450ms/80%/窗口/50ms或完整离线目标。
