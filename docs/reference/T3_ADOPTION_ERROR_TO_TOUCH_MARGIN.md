# 同臂命令采用差与首触速度门余量

首组 32 条 `SEALED_FIXED` 的四分量总采用差、投影量和投影后采用差均为零。首组 A 的首触左态通过原速度门。四足中最窄的法速下侧、法速上侧和切速余量分别是脚 0 的 **0.0398591250 m/s**、脚 3 的 **0.0193177362 m/s** 和脚 1 的 **0.1482331405 m/s**。首足另有严格的 closing 门，脚 0 的向上速度扰动达到 **0.0101408750 m/s** 即耗尽该门。没有绑定的事前预测与独立观测对，也缺少从预测和命令误差传播到同一候选首触时刻、足号和逐足速度的界。名义窗口和鲁棒窗口都为 `UNKNOWN`。

适用域为冻结的 ROS-free `analytic_heave_roll`、seed 0 解析代理。采用时钟为绝对秒，epoch 20260923，模型钟为绝对秒减 1000。格号、足号和数组索引从 0 起，解压轨迹行号从 1 起。两臂均从历史 CENTER_RELATIVE 交接。第 2 组保持停派工。

## 原件与绑定

以 `build/contact_dynamic_causal_pair_20261201` 中的归档为输入。实算 `manifest.json` 为 `a0697105cea9a45b040248530c1132a9e534d9af1110c0b987d2ed9d6879591c`，`preflight.json` 为 `acc78c50da98e89409e0301ecbed7834723e0cc5be97877dafcfc2448e256f09`。manifest 的 artifact 字节数和摘要覆盖两个旧流、preflight、runner 和 source snapshot。门公式和模型参数从 snapshot 读取并比对 manifest 的对应文件摘要。历史 CONTACT_POINT 只核对封存身份。

管理树 `mpc_dynamic_ab_20261203/pairs/pair-{1,2}/spec.json` 各自的 `/prereg` 与对应 `/prereg_path` 原件的 JSON 内容一致，`/prereg_sha256` 与原字节一致。再按冻结 `encode` 核 `/permit_digest`。首组管理 spec 与发布 spec 逐字节一致。发布路径前缀为提交 `4d36aee40d6bfc7286c7c00e1fed10723518aca4` 的 `experiments/mpc_dynamic_ab_20261203/pair-1/`。

| 原件 | 原字节数 | 实算 SHA-256 |
| --- | ---: | --- |
| 首组 spec，管理与发布相同 | 6958 | `4534bc865b2f22d3966a70a0d66775f4623c0952d9d9f751cb431842c54482ed` |
| 第 2 组 spec | 5637 | `816108f062121d81839b3ba477d7cc6ba33c87c8a21460c91856ebe6ae5ee899` |
| 首组 prereg 原件 | 4477 | `c66ae6622a8539cd553e9f5bb1303406198023b8ac9b85ec608f6d03c8274f06` |
| 第 2 组 prereg 原件 | 3156 | `5a60a6731e29bcfcceb6493bfb97d0e14d433e9bba8599c531d19f504823bfe8` |
| `A/trace.jsonl.gz` | 203291 | `eda5fb34ec659f5622193855de4abf5a4a1e6b09621738665286da2e4679fba0` |
| A 解压流 | 877558 | `97c371be5f0bbee9a836d058635d1a1783b7239c8e1c2819a2a0451faf42d7ac` |
| `B/trace.jsonl.gz` | 159132 | `a0bfaeb17ff472a35549dea75fed75b723a1cd1190b2200075ce112d6f0a86bd` |
| B 解压流 | 691550 | `f618e1341df06910abb5f99221ff1c1e08c26c754ed42c8440ca566f240bf1d6` |
| `supplement/window-decisions.json` | 25155 | `80e97c5f8cd30f06355c5ec5fc8e64879c3de266396c334c01f738a1ec4971fb` |
| `supplement/observations.json` | 11768 | `ccff6d4115a5cf8551fad81928d2eb4b090f4c013cdf7e51080bef5f08847909` |
| `supplement/review.json` | 2947 | `989441bee762e3c08cc705a58f05f456a20304209ca61382918dccd9cbafb4b2` |

首组补证独审的 `/result_digest` 为 `aac0c56599c4236dea819a30318cb5726b0794c3a15798937558c7aced5c25ab`。它标识独审结果。两个 gzip 成员均通过完整性与边界检查，解压至各臂管理账本原流，A 另与旧 CENTER_RELATIVE 归档逐字节相同。A 的第 1–222 行包含 20 条 ADOPT、200 条接受 STEP，END 为 1002.000 s `ORIGINAL_DEADLINE`。B 的第 1–178 行包含 16 条 ADOPT、160 条接受 STEP，END 为 1001.800 s `FIXED_SEQUENCE_EXHAUSTED_NO_CONTACT`。补证的 36 条采用索引和首触物理量仅用于反查原流结果。以下证据同时保存全部输入实算 SHA、解压行号、JSON 字段路径和适用门量。[来源钉值](../../src/aruco_precision_landing_cpp/test/t3_adoption_error_to_touch_margin_offline/inputs.sha256) · [逐项复算证据](../../src/aruco_precision_landing_cpp/test/t3_adoption_error_to_touch_margin_offline/evidence.jsonl)

## 从登记请求到同臂实采

每组从 `/inputs/CENTER_RELATIVE/previous` 的 1000.950 s、`TERMINAL_U0:19` 开始，在 1001.000+0.050i s（i=0…15）取 `/inputs/CENTER_RELATIVE/schedule/i/u`。按该组 spec 的 `/prereg/first_tick`、`last_tick`、`roll_rate_bias_rad_s` 只改变 B 的登记分量。每格用前驱 a 和原 box [l,h]、slew d 计算 `clip(u_req, max(l,a−d), min(h,a+d))`，需要时按原 `nextafter` 向 a 收紧。推力 box 为 [0,30] N、slew 为 3 N，FRD 三轴角速 box 均为 [−1.5,1.5] rad/s、slew 为 0.15 rad/s。静态编码沿预计前驱，实采诊断沿实际前驱。冻结适配器原件 `permit.py` SHA-256 为 `43dcc06620c41c0c43459d0b575af605d2a9d78200c68192f778eb11d492828a`。只用其中 `inputs`、`encode` 及其只读依赖，四个 payload 与各自 `/input_sha256` 一致。

| 组/臂 | 编码字节数 | 实算 SHA-256 |
| --- | ---: | --- |
| 1/A、2/A，各自复算 | 4231 | `f21de8a273e5db5408fe7d23a310cb7344cf16eb2a8d8d8ecc3b40300f68bf16` |
| 1/B | 4230 | `e901c488c04ad4ce9ade088429e53f45af1c7e9e90c577bc3563aba1edb61231` |
| 2/B | 4230 | `e801882d88768a63dc7cb00f7484786e04c55515f09afe2bcd42b89d3b5725ad` |

第 2 组格 12 的 B 横滚冻结投影 −0.14298763176384655 减 A 的 −0.038495313517239546，得到 −0.104492318246607 rad/s。格 13 用本臂前驱恢复至 −0.03688873097732798 rad/s。这两条是静态干预与恢复检查。第 2 组的实采、触地与支撑均为 `NOT_OBSERVED`。

首组从第 1 行 `/previous_identity`、`/previous` 核前驱。对每个采用以组、臂、场景、seed、episode、epoch、精确绝对时刻、identity 和 old_id 配对，核 `/old` 等于本臂上一条有效 `/u`。原流没有独立的 episode 字段，采用组/臂、permit digest 和各自解压原流摘要绑定实际 episode。接受 STEP 沿同一身份和四分量保持，连续检查前后状态以及 5 ms 记录。完整且同边界的 `END ADOPTION_REJECTED` 表示未采用。缺失或截断为 `UNKNOWN`，取证器中止该绑定。

**首组 B 第 12 格手算**。B 的输入是归档 preflight `/inputs/CENTER_RELATIVE/schedule/12/u`，实算 SHA 为上表所列 preflight 值。登记偏置取首组 spec `/prereg/roll_rate_bias_rad_s=+0.04673091640127113` rad/s。原流 B 的解压 SHA 为 `f618e1341df06910abb5f99221ff1c1e08c26c754ed42c8440ca566f240bf1d6`，第 123 行 `/u` 与第 134 行 `/old` 同为 `[14.69914614057072, −0.03993591860529935, 0.00019855991418988813, 0.00035030655360588313]`，前驱 `SEALED_FIXED:31`。第 134 行记录 1001.600 s、epoch 20260923、`SEALED_FIXED:32`。四分量单位依次为 N、rad/s、rad/s、rad/s。

| 分量 | preflight 原值 | 未投影登记请求 | 冻结投影及按实采前驱条件投影 | 第 134 行实采 `/u` |
| --- | ---: | ---: | ---: | ---: |
| 推力 | 14.725105471079253 | 14.725105471079253 | 14.725105471079253 | 14.725105471079253 |
| FRD 横滚 | −0.038495313517239546 | +0.008235602884031586 | +0.008235602884031586 | +0.008235602884031586 |
| FRD 俯仰 | 0.00019759630430992488 | 0.00019759630430992488 | 0.00019759630430992488 | 0.00019759630430992488 |
| FRD 偏航 | 0.00038535298271614267 | 0.00038535298271614267 | 0.00038535298271614267 | 0.00038535298271614267 |

横滚请求为 −0.038495313517239546+0.04673091640127113，距同臂前驱 +0.04817152148933094 rad/s，未触发 0.15 rad/s slew。其余三项也在各自 box/slew 内。实采−请求、投影−请求、实采−投影均为 `[0,0,0,0]`。其余固定格也逐项为零。登记正脉冲和格 13 的指令恢复属于干预。命令采用差的观测面在 ADOPT，实物执行器跟踪需要独立测量。

A 第 178 行的首条 `SYNTHETIC_CAPTURE:36` 在 1001.800 s、已接受第 177 行首触后采用，`/old_id` 为 `SEALED_FIXED:35`，`/old` 等于第 167 行 `/u`。四条捕获的实采及前驱依次在第 178、189、200、211 行。从原 runner 的 feedback/ADOPT 可核来源为同刻 `KNOWN_MOTION_SYNTHETIC` 节点和当前状态，原始 `ADOPT` 只有限幅后的 `/u`。未投影请求无原件，四条只报告实采，三种差均空。

## 首触左态与原门

A 第 177 行为接受 `STEP`，其 `/event_provenance` 为 `ORIGINAL_EVALUATOR_EVENT`。区间为 1001.795–1001.800 s。左态时刻 1001.7999013725895 s，模型时间 1.79990137258952 s，`/event/foot=0`，`/event/left/contacted=false`。该步仍保持第 167 行 `SEALED_FIXED:35` 的 `[14.775562932954431, −0.0337119863809028, 0.00006504465853111318, 0.0005088654410998719]`。这条事件与格 15 直接由保持身份绑定。更早格仅关联同臂后续事件，捕获格仅关联此前已接受的事件。

**脚 0 手算**。A 解压 SHA 为 `97c371be5f0bbee9a836d058635d1a1783b7239c8e1c2819a2a0451faf42d7ac`。第 177 行 `/event/metrics/vn_mps/0` 为 −0.010140874982162035，`/event/metrics/vt_mps/0` 为 0.0016403358004458272 m/s。用同一左态 `/event/metrics/relative_velocity_deck_mps/0` 的 xy 分量 `[0.000029913348409020496, −0.0016400630261704011]` 取二范数，得到同一切速。代入原闭区间 `[−0.05,0.02]` 和切速上限 0.15 m/s，得 −0.010140874982162035+0.05 = 0.03985912501783797，0.02−(−0.010140874982162035) = 0.030140874982162037，0.15−0.0016403358004458272 = 0.14835966419955418 m/s，三侧通过。切速由同一左态计算，行级 `/metrics` 是随后步末采样。

| 足 | 左态 vn (m/s) | 左态 vt (m/s) | 向下至下限 (m/s) | 向上至上限 (m/s) | 切向增速至上限 (m/s) |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 0 | −0.010140874982 | 0.001640335800 | 0.039859125018 | 0.030140874982 | 0.148359664200 |
| 1 | −0.010119564451 | 0.001766859481 | 0.039880435549 | 0.030119564451 | 0.148233140519 |
| 2 | +0.000660953271 | 0.001321784426 | 0.050660953271 | 0.019339046729 | 0.148678215574 |
| 3 | +0.000682263802 | 0.001447966439 | 0.050682263802 | 0.019317736198 | 0.148552033561 |

以法速误差为例，脚 0 小于 −0.03985912501783797 m/s、脚 3 大于 +0.019317736197800306 m/s，分别足以越过对应闭门。脚 1 的切速增量大于 0.14823314051887768 m/s 足以越过切速闭门。达到边界仍在闭门内。脚 0 的首足条件 `vn<0` 是严格门，向上扰动达到其 closing 余量即违反。以上按显示精度写出的数值代表原式的边界。任一有向余量为负时，按原评价关系保留实录违规。

| 原门和出处 | 原符号、阈值与 A 的名义量 |
| --- | --- |
| 空中 `path39`，`terminal_nominal_model.cpp::path_margins`，`permit.py::safety` | 原归一化余量 ≥0。实录比较容差 `1e−10`。逐格保存 ADOPT 数组和保持期间空中 STEP 最小值及其出处。A 的空中最小 `0.00025060012395235155` 在第 176 行 `/metrics/path39/0`，B 为 `0.0013938010503517515`（第 177 行同字段）。 |
| 首触根、首足足迹、closing，原 `contact_postcapture_evaluator.cpp` 与 `permit.py::safety` | 首足 `g≤0`，实录 `−1.7659484985443896e−15 m`。足迹闭门 `abs(x),abs(y)≤1.2 m`，脚 0 的 x、y 为 −0.12495136756177339、+0.12065171743467 m，至最近 x、y 边分别为 1.0750486324382266、1.0793482825653293 m。原归一化行在 `/event/metrics/path39/1…4`。closing `vn<0`，余量 +0.010140874982162035 m/s。 |
| `terminal42`，`terminal_nominal_model.cpp::terminal_margins`，`permit.py::safety` | `/event/metrics/terminal42` 全数组保留。名义最小为行索引 0 的 −8.829742492721948e−15，按原 `1e−10` 实录容差通过。归一化余量为零是物理门边界。末三行为原名义冲击点代理，反解值约为 0.00786350 N·s、0.0000161709 J、0.000710004 m/s。 |
| 四足速度，`terminal42[24…35]` | 两侧法速行是 `(vn+0.05)/0.05`、`(0.02−vn)/0.05`，切速行为 `1−(vt/0.15)²`。左态三侧实量余量列于上表。 |
| 首足及四足冲击代理，原只读 `contact_dynamic_causal_pair_offline/audit.py:84` | 每足分别要求 J≤0.1 N·s、E≤0.005 J、v_sep≤0.02 m/s。脚 0 的三量为 0.0061572077254196085、0.00002714825724523649、0.0015214147465407461，分别余 0.0938427922745804 N·s、0.004972851742754763 J、0.018478585253459256 m/s。四足均通过，逐足值与余量见证据。 |
| 4 mm 支撑几何必要条件 | 同刻四足都需在 ±2 mm 内时，`max(g)−min(g)≤0.004 m`。左态极差为 0.009578573852146253 m，余量 −0.005578573852146253 m。该量单列于支撑几何，首触判定沿用原门。 |

`path39` 索引 0–19 为每足 gap/0.2 与四个归一化足迹边界，20–27 为命令 box，28–35 为前驱 slew。索引 36 为相对姿态范数上限 2π/3 rad 的平方归一化，37–38 为四元数范数平方区间 [0.25,2.25]。`terminal42` 索引 0–19 沿用足间隙和足迹，20–23 约束各足间隙 ≤0.01 m，24–35 为上表速度。索引 36–38 依次为水平位置误差 0.15 m、姿态误差 0.10 rad、角速误差 0.20 rad/s 的范数上限，39–41 为名义冲击点代理。保留原无量纲数值及其符号。 [冻结因果配对说明](CONTACT_DYNAMIC_CAUSAL_PAIR.md)

四足冲击用归档配置 `model`、`/event/left/packed[6:10]` 的 wxyz 姿态及同刻归档 roll 计算。令 n_B 为甲板向上法向旋到 FRD，a 为足点减去 COM 偏置，c=a×n_B，则 `m_eff=1/(1/m+cᵀI⁻¹c)`。以 ε=0.0001 m/s、恢复系数 e=0.15 算 `h=hypot(vn,ε)`、`s=(h−vn)/2`，继而 `J=(1+e)m_eff s`、`E=m_eff s²/2`、`v_sep=(h+vn)/2+e s`。脚 0 的 `m_eff=0.5279587344040789 kg`。冲击代理量与触后积分记录各有独立定义。 [原评价器](CONTACT_POSTCAPTURE_EVALUATOR.md)

B 的第 177 行步末足隙最小为 0.0002787602100703503 m，随后有效 END 到 1001.800 s 截止无首触。B 没有事件足速、足迹或冲击值。A 实录中只有脚 0、1 获得正模型法向力，1001.820 s 左右卸载，约 1001.830 s 反弹。首触至原截止覆盖约 0.200099 s，294 个记录的 quiet 采样均为假。A 的 100 ms 采样为 `NOT_MET`，1 s 为 `NOT_OBSERVED`，B 两项均为 `NOT_OBSERVED`。保留连续驻留 `UNKNOWN`、全程可达性 `UNKNOWN`、实时资格 `NOT_EVALUATED`。

## 预测断点和会改变窗口决策的证据

从发布原流的记录类型和 ADOPT 字段找事前发布。首组各 16 条固定采用的首个缺失字段是 `/forecast_available_abs_s`（原值 null），因此无法绑定决策时可见的发布。A 四条捕获该字段分别为 1001.800、1001.850、1001.900、1001.950 s，首个发布绑定缺项是 forecast publication 的发布 ID，原流也缺签发及目标载荷。捕获条目的联合推断更早断在 `ADOPT.request`。独立实现观测搜索因此无可用的同目标时刻键。第 2 组 32 条静态格最先缺 `ADOPT.u`。证据逐格记录这些断点、尝试和零配对数，格号来自采用时钟，原流未记录 `candidate_window_id`。首组 36 条采用共得到 **0** 条完整控制—预测—观测配对，触地时刻与状态也无已绑定的事前同义预测。

完整预测配对须统一场景、seed、episode、时钟域/epoch、模型和来源、发布 ID、签发/可用/决策/目标时刻、有效区间、参考原点及坐标系。满足绑定后评估 NED 平移 `p̂−p_obs` 和姿态 `Log(R̂ᵀR_obs)`，触地残差须对应同义事前事件预测。解析运动留作代理几何复算。没有与该候选同域绑定的历史 STATIC 或独立留出集，本次不池化。窗口动作 `NOT_OBSERVED`。

对同一候选的同一原门量 q，只有取得同域的 `[eL,eU]` 才可用 `[q+eL,q+eU]` 检查原门包含关系。比如四足法速需同时满足 `vn+eL≥−0.05`、`vn+eU≤0.02`，首足还需 `vn+eU<0`，切速需 `vt+eU≤0.15`。足迹、间隙、冲击代理用相同的原量区间检查。用归一化余量 M 表示的路径与终端门，则需每行 `M+eL≥0`。事件时刻、首足变化和路径覆盖都须在传播域内。当前各门的误差界来源为空，`UNKNOWN`。区间跨门只表明 `NOT_GUARANTEED`。实录违规依据已接受样本的原评价器。离散采样无法单独证明连续驻留。

**能改变窗口判定的外部证据**是同一候选、决策前已发布的预测及独立实现观测，连同经校准的预测误差集、命令/执行误差集和它们到同一原门的传播界。界须覆盖事件时刻、可能首足、逐足法切速及其它必要门的变化，并将全部原门包含检验在同一可用时格完成。首组实采残差为零和首触点余量为正，只约束已复算的子链。FRD rad/s 与首触余量 m/s 的比较需要上述传播关系。

## 隔离复现与交付

使用 Python 3.10.12 标准库、Git 2.34.1 和 GNU coreutils。在当前工作树根目录执行。所需外部只读原件由参数定位。检查从固定 Git 提交读取 blob，验证单一 gzip 成员及 JSONL 末端，只在当前 Python 进程内编译已钉值 adapter 的只读取证函数。不调用 `prepare`、`run`、`check` 或 runner，不构造 Episode。

```bash
root=$PWD
tool=src/aruco_precision_landing_cpp/test/t3_adoption_error_to_touch_margin_offline
management=/home/j/.devspace/worktrees/ws_aruco_landing-bfd6d961/build/chatgpt_codex
delivery=/home/j/.local/share/t3-mpc-delivery
adapter=/home/j/.local/share/t3-mpc-supervision/runtime/permit.py
scratch=$(mktemp -d /tmp/aruco-adoption-margin.XXXXXX)
(
  set -eu
  cd "$scratch"
  env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC timeout 20s \
    python3 -IB -m unittest discover -s "$root/$tool" -p 'test_*.py' -v
  for run in first second; do
    env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC timeout 20s \
      python3 -IB "$root/$tool/check.py" "$root" "$management" "$delivery" "$adapter" \
      > "$run.jsonl"
  done
  cmp first.jsonl second.jsonl
  cmp second.jsonl "$root/$tool/evidence.jsonl"
  sha256sum first.jsonl
)
```

两次原件复算与交付证据逐字节一致，共 110 行，SHA-256 为 `2e62f94e1505ada8650c9e6823fc3122659fc06cf8d77c6102ca519d84d7b9bc`。13 项非试验夹具覆盖错臂、错组、错 episode、错前驱、非精确时刻、登记干预、投影后残差、完整拒绝与缺行、压缩/END 边界、原流优先、缺界、数值容差和观测违规。验证只使用上述离线入口。

新增试验派工、启动、求解、plant 迭代、采样、仿真和实机均为 0。编号批次已用 1/3 组，已扣 2/6 次，余 4 次。科研资格 2/8。交付供 T3 独立本地复核，后续发表循普通流程，运行许可须由既有授权流程另行审查。
