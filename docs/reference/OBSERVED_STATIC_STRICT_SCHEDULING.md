# Observed STATIC 的真实墙钟物理调度合同

本文定义测试专用 `observed_static_offline::StrictPlant`。它包装已有
`actual_contact::Trace`，不改变原 Trace、Source、求解器、误差集合、种子或模型预算。
本文是本封装的编码前合同；构建步骤见
`docs/guides/OBSERVED_STATIC_STRICT_BUILD.md`。

用户于2026-10-30明确澄清：保留原固定Tc尾段，100ms仅用于首次消费的新窗口。
因此首次实际TERMINAL采用的原子结果截止取`min(period_end,Tc-.1)`；若减法
舍入使剩余时间小于原`.1`比较，仅向内一ulp。其后保留同一锁定Tc下原N递减
至最后50ms的语义，每次仍核新鲜度、覆盖、原执行球及box/slew，不重用首次资格
绕过这些门。首次资格由实际已接受的TERMINAL计数决定，不由事件自称。

## 时钟、状态与物理推进

模型使用 NED COM 位置/速度、FRD 到 NED 四元数及 FRD 实际角速度。模型绝对秒
从原始 `1000` 开始；生产任务末端仍为 `1030`。调用 `start()` 时记录
`steady_clock` 原点，之后目标模型时刻为
`min(end, 1000 + elapsed_steady_seconds)`。`start()` 前不积分。

一个独立线程持有唯一 Trace 和实际状态的互斥访问权。它使用当前实际 cache，
以不超过原 `0.001 s` 的步长追赶实际墙钟，不依赖 Source、NMPC 或读者返回。
线程与提交入口调用同一个推进函数。每一步仍调用原 `Trace::step`，保存其完整
接触、积分、身份、驻留采样和失败日志。失败不重置物理状态，保存原因并停止。

推进在 `1000 + n * 0.05` 的原模型网格处分段，保存该时刻实际历史 snapshot。
`sample(t)` 只接受精确原 50 ms 网格并返回已实际达到的历史值；不外推、不用当前值
覆盖历史。`snapshot()` 先在同一互斥锁内追赶当前实际墙钟，再返回一致副本。
`wait_until(t)` 等待实际物理时刻达到 t 或线程停止，不代替物理积分。
每个 50 ms 实际 hold 边界在完成原 step 后先令 `old=cache` 再存样本，对应原
`advance` 的周期末记忆语义；跨边界导致身份变化的旧求解结果必须拒绝。

## 实际采用事务

`StrictSnapshot` 含 `state/cache/old/time/cache_time/adopted/producer/stopped/failure`
以及实际 `omega`。`StrictExecutionBall` 含请求执行状态、实际角速度中心和原四球
`ContactRigidBodyErrorBounds`。单位分别为 m、m/s、SO(3) 测地角 rad、FRD rad/s。

`commit(candidate, requested, deadline, end, producer, terminal_ball)` 是唯一写 cache
入口。它在互斥锁内先追赶实际墙钟，然后逐项检查：

1. 当前 cache、old、adopted、cache_time、producer 与请求使用的实际身份完全相同。
2. 当前时刻未超过绝对 deadline，且 remaining hold `end - actual_time` 在 `(0,.05]`。
   deadline/end 必须有限并处于任务末端内；未启动、已停止、失败或过期均拒绝。
3. 原控制 box 为推力 `[0,30] N`、各 FRD rate `[-1.5,1.5] rad/s`；逐分量 slew 为
   `(3,.15,.15,.15) * remaining_hold/.05`。检查原始 candidate，绝不重新投影或裁剪。
4. TERMINAL 调用必须传请求执行四球。当前实际位置/速度、SO(3) 角差、实际 omega
   均须处于对应半径内；非法球或越界拒绝。其它 producer 可不传执行球。

通过时 `old = actual cache`，再采用原 candidate，cache_time 记实际采用时刻，
adopted 加一并记录 producer。拒绝保留完整实际 cache 身份，物理仍按旧命令推进。
相同数值命令也不能掩盖过期 adoption 身份。

验证和追赶积分本身也消耗墙钟。因此完整校验后再次追赶并重新核身份/执行球，
写 cache 前再读真实 steady 映射并重核 deadline、剩余 hold 和原 slew。
若此时物理cursor早于最终`gate_wall_time`，当前实现没有该真实采用点的状态证明，
明确返回`STRICT_ADOPTION_STATE_UNPROVEN_AT_WALL`。不写cache、old或adoption，
不把该资格不足记成Trace物理失败，后续物理继续施加旧命令。增加追赶次数不能
消除这项证明义务，也不允许把新命令回填到较早cursor。
`wall_time()` 是不推进、未截断的真实墙钟读取；snapshot 的 `wall_time` 与
`physics_lag_s=wall_time-time` 保留计算采样点和物理 cursor 的真实差，commit 另给
`gate_wall_time`。只有`adoption.time == actual.time == gate_wall_time`的已证实际采用
才能被读者接受；cache_time绑定该点。返回快照的wall采样可以更晚，非零观测lag仍
如实保留。禁止把cache_time改成尚未积分的未来时刻。
调用方必须把这些差及整体返回耗时写入 strict 评价，不能据离散物理时刻宣称零延迟。

当前真实墙钟局部实测不能证明新命令采用：原实现曾将新命令提前26.974us施加，
现以明确拒绝保留证据。reader的严格同刻采用正例仅为合成证据测试，不是实测
成功采用。真实strict仍可自然失败并完整封口；这不授予实时或安全fallback资格。

## 生命周期和边界

首次 `capture(Tc)` 同步传给原 Trace，并将物理末端固定为 `min(1030,Tc+1)`；
相同 Tc 允许重复调用，改变 Tc 仍由原 Trace 拒绝。若调用时物理已越过新末端，
保留实际停止点并记录失败，不回写历史或倒退状态。`contacted()` 和
`omega()` 均返回锁保护下的实际值。`stop()` 先追赶调用时的实际墙钟，再停止并
join 线程；`finish(reason, commands)` 停止线程后仅调用原 Trace 的终结记录。
线程异常通过 snapshot.failure 保留，禁止从外部状态恢复或重新 start。

本封装不保证操作系统实时性。实际迟到、旧命令保持、失败和 Source/NMPC 耗时必须
如实记录；线程推进与控制结果准时性分别评价。局部线程测试不授予功能、连续驻留、
strict 运行完成或实时门通过资格，不登记完整功能任务。

## 实现与验证顺序

先写真实物理推进、60 ms 迟到拒绝、cache 身份保持、原 box/slew 拒绝及执行球拒绝
测试，再实现一个互斥锁、一个条件变量和一个线程的头文件封装。仅新增
`strict_plant.hpp` 与 `strict_plant_test.cpp`，本子任务不修改 CMake 或生成器。
验收要求 start 前状态不动；阻塞调用时物理仍推进；50 ms 历史样本准确；过期或非法
候选不能修改 cache；墙钟点未证时保留旧cache且不伪造Trace失败；原完整接触日志
仍可读取。50ms边界用事前不同的old/cache核对记忆刷新，不依赖虚构成功采用。
