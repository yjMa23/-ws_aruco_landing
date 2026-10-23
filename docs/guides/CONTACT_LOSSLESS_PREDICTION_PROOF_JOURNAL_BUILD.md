# 无损证明日志构建顺序

先核CONTACT_CURRENT_STATE_TAYLOR_SOURCE_VALIDATION及其879成员交付闭合凭证，再读CONTACT_LOSSLESS_PREDICTION_PROOF_JOURNAL。核与194前缀已实现，完整源验证待完成。使用原C++17、nlohmann_json/GTest和原Python标准库/lzma，不安装新依赖。配置仍用现有HPIPM_PREFIX指向封存的vendor/acados，不能误用未定义的ACADOS_ROOT替代。

1. 保存当前根C++/ELF及196源码身份与Git保护，交付bundle保持只读。先实现单独framing/CBOR编解码核和GTest，覆盖精确往返及全部截断/超界/坏magic/tag/类型拒绝；证明非有限语义与原JSON dump一致。
2. 将显式新模式接到source所有stdout出口，default JSON与旧--current-state-taylor/--rhs-only不变。源的数值函数和全部sink事件保持，不跳过或改写原求解内容。新增native解码工具输出完整JSONL；collector仅为tag1解析，不丢tag0。
3. 独立冻结194 producer及输入，用原全部记录重放。记录原始wire及decoded raw的bytes/SHA、每帧全部成本/父完成时刻/最终close，比较原37112记录的全部非计算时间字面。执行原194完整数学后GT，及默认入口相同输入回归。
4. 核前缀完整性和实际源成本是否改善；无收益则拒绝并保存，不推进完整矩阵。通过后再完整3005、全部20快照、旧默认字面、数学后GT、H0/非ready原因审计和完整计时统计。任何差异保存首反例，不改容差或省略事件。
5. 用仅交付源码/vendor的独立目录构建/重放，真实恢复所有新数据核SHA。更新README/包README/操作/SYSTEM/NEXT及源码版本边界。该表示优化不授予源/执行/控制资格；之后仍须解决初始化和可实际采用窗口、完整观测至接触及未见/公平/全上游50ms。

所有新输出用新RUN/标签，原始FAIL、旧球和baseline保持；本轮不stage/commit/push，不开启SITL/在线/实机。

完整源大文件可按理论补充的base+literal覆盖层保存，完整数学/GT验证仍消费实际物化的decoded原始流；两份新完整流都须实际恢复并核精确压缩SHA后才回收自身临时副本。不得仅比较摘要或省略新的原始计算时间。原目录/source_bundle是旧源码身份，重放旧版本使用原冻结目录，新模式使用新frozen_source，不原地改历史包。
