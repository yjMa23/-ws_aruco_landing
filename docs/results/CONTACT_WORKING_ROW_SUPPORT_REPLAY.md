# 固定工作行支持：证据复核与停止边界

主RUN为build/contact_working_row_support_20261023，模块为src/aruco_precision_landing_cpp/test/contact_working_row_support_offline；权威状态见同名VALIDATION/EVIDENCE_INDEX和SYSTEM §14.130。候选成本失败已停止，不为重试80%门再跑六点或3850。

执行前protocol_before_implementation、prepare_receipt、source_before_build、protocol_before_execution和cost_pairs_before_execution分别固定理论、原输入提取、构建源码、最终工具/ELF/输入和三对顺序。每次命令的.command.json/.exit.json/.log记录真实argv、环境、wall、退出和log SHA。首次work与六个cost_pair目录均有原native_raw/原stderr/outer_receipt。

数学读者只读已有证据，不导入producer/solver；以下OUTPUT必须是新不存在路径。当前固定成本FAIL预期返回1，同时报告pass_math=true、pass_screen=false，不能改成成功退出或忽略成本字段：

```sh
python3 -B src/aruco_precision_landing_cpp/test/contact_working_row_support_offline/verify_screen.py \
  --run build/contact_working_row_support_20261023 \
  --raw build/contact_working_row_support_20261023/first_work/native_raw.jsonl \
  --cost-pairs build/contact_working_row_support_20261023/cost_pairs_before_execution.json \
  --output OUTPUT
```

构建与单元测试按模块BUILD，使用原固定HPIPM/BLASFEO私有prefix和显式LD_LIBRARY_PATH；不得安装或换solver。source_before_build下Python是当时快照，实际执行工具以tools_frozen和protocol_before_execution的最终SHA为准，不能混称。当前C++与冻结编译源相同。run_screen只用于原冻结运行，不为本候选再采样；其outer不是父Python解释器启动wall，更不是因果控制链时延。

交付为build/contact_working_row_support_delivery_20261023。frozen_package_list固定351 payload，manifest与archive绑定；actual_restore_report证明352文件真实写/fsync/重读和SHA/size/mode。恢复树中小源码链在payload/repo/build/contact_working_row_support_20261023/source，运行库在payload/pinned/acados。系统依赖与原大证据是明确外置项，逐SHA核验后方可复核；不能在跨根恢复时暗用原树文件。原收据逻辑绝对路径保留，重映射必须另存映射及SHA，不回写原证据。

final_decision、封包后独立review、当前结果/主状态文档及恢复后构建收据由根索引引用；PRESEAL文档和主包保持原字节。文件恢复/隔离构建只证明交付身份与可构建，不赋50ms源、3850窗口、实际采用或plant接触资格。所有失败、原始输入和旧归档保留。
