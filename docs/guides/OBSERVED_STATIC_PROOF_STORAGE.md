# 新连续证明的无损保存

## 当前实际结果与执行范围（2026-11-09）

第9次实际STATIC已自然结束，原独立评价完成且完整功能FAIL；不是仍在运行。Source全部411观测/234发布数学PASS，359及390已在这次真实闭环中通过，proposed接近PASS。首次ENTRY之后仍无终端命令采用、捕获、首触或驻留；strict未运行，本次目标视频尚未生成。当前已接入构建fail-fast及存储I/O组件，137项受影响Python检查通过；新预测精度数学仍在build目录研究，尚未接入或重新完整运行。详见[SYSTEM当前事实](../reference/SYSTEM_OVERVIEW.md)及[NEXT剩余工作](../plans/NEXT_DEVELOPMENT_PLAN.md)。

以下完整保留先前文档及历史快照；其中旧的“当前”、运行中、预算、次数或暂停状态只适用记录当时，不覆盖本节。


当前运行预算（2026-11-07）：用户明确要求扩容并新增一次完整STATIC；
Python总门与C++Source门统一为64GiB，scratch和真实磁盘余量仍各2GiB。
第7次新预检及独立评价共用固定24h上限；此前scope仍按原6h准入。
当前结果见[扩大预算运行](../results/STORAGE_EXPANDED_STATIC_RUN.md)。
下述12GiB及8GiB是原授权历史，不回写旧证据。

新证明使用无损编码，不改变任何区间、数学门或旧文件。本轮显式授权将原
run-root的聚合持久上限调整为12GiB；scratch上限和真实空闲空间底线仍各为2GiB。
旧预检、进程和证明中的8GiB记录保留原始历史含义，不回写成12GiB；所有旧FAIL
原样保留。新预检与授权见本轮renewal下
`acceptance_renewal_20261031_065801/{preflight.json,storage_authorization.json}`。

`proof_io.read_json(path, **kwargs)`按显式`.gz`后缀读取gzip或普通JSON。
`write_json(path, value)`只创建新文件，使用同一规范JSON编码、gzip6/mtime0，
流式编码后关闭压缩流、flush/fsync原文件，返回实际存储文件的path/bytes/SHA。
不创建原始JSON副本，不覆盖已有路径；编码中失败的残片保留且不能授予资格。

大型逐段缺陷证明在生成时保存完整无损payload及解压字节SHA/长度；独立数学
读者逐段恢复并核验原矩阵与余项，不用摘要替代证明。完整功能报告可引用新建
的`.json.gz`证明成员，引用必须按真实大小与SHA绑定。内层编码与数学复核仍由
原连续证明模块负责；本工具不解释proof、不设置任何PASS字段。

测试覆盖普通/压缩同一数据、非有限写入拒绝、独占创建、压缩损坏/截断拒绝和
完整解码相等；不运行完整任务。
