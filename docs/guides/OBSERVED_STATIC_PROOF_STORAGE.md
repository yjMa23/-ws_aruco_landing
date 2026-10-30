# 新连续证明的无损保存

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
