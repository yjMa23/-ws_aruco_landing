# 实际首触进入动态驻留的瞬时诊断

问题限定为冻结 seed 0 两臂的合成模型归档。绝对钟以 1000 s 为 epoch 原点，1001.750 s 采用的命令是首捕获边界的 previous，1001.800 s 接受端点是计算状态。首根记录的左状态与原模型仅翻转 contacted 得到的同根右状态分别标记。截止 1002.000 s，100 ms quiet 要求给出最迟开始时刻 1001.900 s。所有物理量采用 SI。(R) 从 FRD 到 NED，(D) 从 deck-up 到 NED，角速度 (omega) 在 FRD。只使用当前合成甲板节点及其局部解析导数。GT、未来轨迹及归档后续观测均不参与请求。

## 瞬时区间与固定请求

令 (n=De_z)，(n'=\omega_D\times n)，(n''=\alpha_D\times n+\omega_D\times n')，甲板角量在 NED。足臂 (a_i) 从 COM 指向足端，(r_i=p+Ra_i-p_D)，(v_i=v+R(\omega\times a_i)-v_D)。对 (g_i=n\cdot r_i) 两次积法求导：

```text
gdot = n·v_i + n'·r_i
gddot = n·(a_COM - a_D + R(alpha×a_i + omega×(omega×a_i)))
        + 2 n'·v_i + n''·r_i
```

材料点投影的法速等于 gdot，因为去掉接触点法向分量不会改变甲板角速度叉积的法向投影。在固定已接触状态下，原弹簧阻尼和正则化摩擦由几何与相对速度决定。Newton–Euler 给出 (a=g e_z+(\sum F-u_T R e_z)/m) 和 (\alpha=I^{-1}(\sum a_i\times R^TF_i-\omega\times I\omega)+(u_\omega-\omega)/\tau)。因此每足及任意两足差的 gddot 是命令的仿射函数。逐系数符号选择合法盒端点得到精确极值，计算还记录原严格浮点 slew 收紧后的端点。最大/最小值各自可达于盒角，多个分量的独立极值未必能同时达到。

Hermite 三次多项式的终点给定位置和零相对速度，消去三次、二次系数得到初始 (a_z^*=6(z^*-z)/H^2-4\dot z/H)，其中 (H=1001.900-t)，(z=n\cdot(p-p_D))。预载深度按已验收参考的冻结公式计算，(L=2mg\sin(A_{roll})/\mu)、(d=L/(4k))，(z^*=(r_{DC}-S a_C)_z-d)，(S=\operatorname{diag}(1,-1,-1))。姿态采用当前切空间，(e=\log(R^TDS))，(\alpha^*=6e/H^2+4(R^T\omega_D-\omega)/H+R^T\alpha_D)。它是固定局部请求。用 Euler 方程反算伺服目标，以 COM 法向二阶导数反算推力，随后按原投影约束执行离线诊断。请求隔离于参考表；参考首行仅用于事后差额。期限、接触、签发、previous、有限性或几何不合格时具名拒绝。

原 quiet 门取总法载、姿态范数、甲板相对角速范数及逐足 gap、法速、切速、足迹。记录对侧进入 quiet 正 gap 边界及零 gap 所需平均闭合速度。固定状态下这些门的当前值由状态决定；命令响应描述局部导数。完整可达性需要处理状态变化、接触切换、采样持有及连续 quiet。

## 写入者诊断与复核缺口

两臂均在唯一首根后约 0.099 ms 到达 1001.800 s 采用边界，只有一个足端带载。原 quiet 在两臂均因 gap 和法速失败。41 点驻留参考在该时刻的命令落在两个实际 previous 的首盒内，但归档实际状态离该参考仍有进入差额。

| 归档臂 | 首根足（零起编号） | 对侧进入 2 mm 门所需平均闭合速度（m/s） | 原请求推力与 roll rate（N、rad/s） | 投影推力与 roll rate（N、rad/s） |
| --- | ---: | --- | --- | --- |
| CENTER_RELATIVE | 0 | 0.07564、0.07579 | 10.73488、0.81853 | 11.77556、0.11629 |
| CONTACT_POINT | 1 | 0.07736、0.07729 | 10.67101、0.83219 | 11.77840、0.11559 |

实际采用和投影均已用完正向 roll slew。原请求的约 23.37/23.77 rad/s² roll 角加速度投影后是约 5.81/5.86 rad/s²，两臂对侧与同列首触侧的 gap 差分加速度几乎没有增加，变化在 2.1e-6 m/s² 以内。降低推力改变了共同法向加速度，不能独立消除横跨足距的 gap 差。固定桥接请求缺少足够的首点差分控制余量，本阶段不提出后继物理试验。继续研究需先取得能更早打开 quiet 窗口的接触时机，或更小的首触横跨足距 gap 差及更有利的入射法速与角速，并独立建立状态变化和接触切换下的证据。当前结论仅约束冻结状态和这个固定请求。

CONTACT_POINT 写入者原响应与独立复算原响应逐字节一致。CENTER_RELATIVE 首次写入者在原评价器返回 18 点后发生 tuple 除法错误，未能留存返回值，见 `writer-attempts.txt`。两臂各 18 点的独立复算结果已核对，CENTER_RELATIVE 原响应、两臂 `arms.json` 和 `summary.json` 按原字节归档于 `build/contact_dynamic_support_entry_bridge_20261202/independent-recompute/`，来源为 `/tmp/entry-bridge-review.wBZfiO/work/build/contact_dynamic_support_entry_bridge_20261202`。同目录 `verification.json` 记录来源 SHA、重建的请求 SHA 和误差。两臂身份、冻结输入、命令盒、解析区间和请求逐值一致。CENTER_RELATIVE 原评价器与解析值的最大绝对差为 1.2168e−13 SI，投影减实际命令的足间隙加速度与足间差分诊断相对写入者的最大差分别为 1.3323e−15 和 1.9984e−15 m/s²，均通过原 1e−10 SI 容差。此次归档新增原评价器调用 0 次。连续 quiet 与完整可达性仍为 UNKNOWN，投影实际采用为 UNOBSERVED。主配对 0/1，候选搜索 STOP，研究计数 2/8，仍须独立本地复核和 ChatGPT 里程碑裁决。
