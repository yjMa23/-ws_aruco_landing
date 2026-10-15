# 消融原请求的全步 SQP 与共同执行前置资格

2026-10-12，实现前登记。只授权ROS-free合成离线。原TRACKING_ONLY/IMPACT_CAPTURE_ONLY九raw2、18 reported>50ms、所有历史失败及其输入保持；两集合并为19个目标（ROLLPITCH raw2为48.761ms，不在迟到集合）。原OCP定义、三臂生成库、100迭代、stationarity1e−8、KKT/动态/四元数/39/42/50ms门不变。

输入仍为原local NED COM p/v、FRD→NED四元数、上一实际thrust/rate、原source/physical33、epoch/sequence/固定T。新增fixture来自上轮封存的19个原目标及每个目标真实前序请求；不得由失败末态构造初值或替换输入。每目标独立solver先按原diagnose_once的reset-cold/adjacent MERIT策略真实重建全部已验证history，再只对目标调用现有solve(request,true)。该bool使nominal SQP z_next=z+delta_z，原cold/validated-history及curvature guard保留；默认false恢复MERIT。若原normal solve允许warm失败后的cold同请求复求，原行为不改，累计两次时间计入50ms且失败迭代不保留。

目标输出仍原strict full validated candidate或拒绝。TRACKING_ONLY内部24..41常正不会取代现solver full42门；inner raw0但full拒绝必须无candidate/无history/无命令，分别记内层数学和外层安全。接口不修改core、binder、window、rollout或生产节点。

成功须原输入字节/完整初值身份不变、实际raw0、原KKT≤1e−7、动态≤1e−8、四元数/原path39/full terminal42、curvature全部通过，并实际solve调用wall≤50ms。原MERIT同输入九raw2/其他raw0对照独立实测，原失败不重分类；新FAIL全部保存。全步无全域收敛保证，失败时不会改容差、调权重或注入候选。

模块资格只覆盖原nearcontact固定T数据。完整目标随后由主任务共同runner分别链接三臂已生成库，从同一共同5m初态/源、相同native/owner/执行模型/50ms采用门实际运行，统一使用显式FIXED；新任务输入定义与原19失败输入分开，不替代原证据。actual采用/连续执行/误差/39/42/失败/完整controller时限/独立重放全部必要。若inner松约束触发原full外层拒绝，拒绝是安全门结果，不混为数值失败或宣称触地收益。

原真实H0、联合EMPTY、SITL/在线接管/动态接触/正式采集/实机禁令保持。新数据仍合成开发域，不算独立heldout或真实安全概率。构建与量化验收见[构建说明](../guides/TERMINAL_ABLATION_NOMINAL_STEP_BUILD.md)；只有完整共同执行及整个离线阶段均验收才可报阶段ACHIEVED。
