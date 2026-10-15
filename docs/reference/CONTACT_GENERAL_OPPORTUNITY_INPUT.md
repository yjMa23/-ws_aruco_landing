# 从预测覆盖生成一般终端机会输入

2026-10-12，编码前登记。仅 ROS-free explicit offline known-synthetic。窗口任务原先要求调用者手工给绝对 T；本模块从当前完整预测网格与四通道可信时域生成全部合法未来 coarse endpoint，不输入运动相位或 evaluator 标签。

## I/O 与假设

输入为原 `ContactWindowInput.forecast`、明确当前时刻和原 guard purpose。输出为原 `ContactPredictionStatus`、原因及最多 20 个严格递增的原始绝对 endpoint。source/epoch/frame/whole suffix/age/OOD/scope 的验证直接复用 `ContactPredictionGuard.ingest`，request 验证复用原 solver validator；runtime purpose 保持拒绝，经验 marginal 不转标 deterministic。

设 origin 为 t0，四通道最小 H 为 Hq，packet 最后 tau 为 Hlast，已有 relative-clock 与 contact-time 误差之和为 d。只保留精确存在于 packet 与 rollout source 映射中的 coarse t，且 t>now，并满足 `[now-t0-d,t-t0+d] ⊆ [0,min(Hq,Hlast)]`。不外推、不插值、不放宽边界；nextafter 越界也排除。入口非法返回无 endpoint，合法但无覆盖机会返回空集合。当前只覆盖原 initial-node 0 同时采用网格；单周期延迟仍走已有独立协议。

这些 endpoint 是**待求解候选**，不是可行窗口或安全概率。每个候选仍须经原必要可达性、actual NMPC、预留、全部连续 coverage、owner 与 deadline 门。不得以生成 endpoint 数量统计 feasible opportunity 或 missed feasible rate。

## 选择与确认

首次 WAIT 仍按时间递增选择最早实际 Bound witness。下一独立 tick 若原 pending T 仍在生成集合，先实际重算该同一 T，再考虑其他递增候选；防止新增更早候选反复重置确认而永久 WAIT。pending 的旧 witness 不复用，输入变化或原 T 无效仍按原拒绝/清 history/重选路径。COMMIT 后仍锁定原绝对 T，RECOVER/ABORT 合同不改。

## 实现与验收

首次完整20端点升序开发实验得到24完整超时/0 terminal采用，原输入/原FAIL均保存。为独立检验控制可达时间对搜索成本的影响，新增显式默认false `prefer_longest_horizon`：入口排序/唯一性/端点验证之后，未锁定时按原时域反序尝试；仍有效pending优先，COMMIT绝对T不滚动。它只改变搜索优先级，全部20端点仍生成并记录，没有删除失败输入、改覆盖/求解/时间门或注入候选。较长时域可能增大预测不确定性，必须照原guard和实际coverage拒绝，不能推导安全优势。此策略仍为同源SYN开发验证，不称新held-out或一般实时资格。

test-only `contact_general_window_offline` 的最小输入生成函数，不新增 runtime publisher、预测器或参数。一般选择修复只改 `ContactWindowTask` 候选迭代顺序；所有排序/唯一性/精确端点入口检查仍先执行。新增测试先复现新更早机会导致确认重置，再验证优先 pending 和失效重选。

实际测试覆盖多 endpoint、H 截断/nextafter、时间球、stale、缺 exact source、NaN、未校准与 runtime 拒绝；独立 Python 直接按导出 wire 时刻重算列表。实际 task 搜索/确认测试及已有窗口/owner/预测/连续覆盖回归另运行，不把候选列表资格当作完整任务验收。新 RUN 保存 argv、配置、exit、log、源码/依赖 SHA；旧源、FAIL、冻结基线与禁令保持。
