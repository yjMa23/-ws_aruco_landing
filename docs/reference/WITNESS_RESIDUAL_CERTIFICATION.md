# 见证残差区间紧化与局部验证

## 问题、输入和适用范围

本变更只修复离线系数可行见证的保守量。输入为同一不可变多面体 P={x:Ax≤b, |x_j|≤1}、2或7维binary64原点raw、已按原strict_point认证的center、方向q。它们是归一化模型系数，不是无人机位置或控制指令；不涉及坐标转换、时间推进或新观测。全部原行、单位盒、numeric 1e-9门、21点容量、原tau公式和绝对deadline保持。

第262帧axis2/group3/model93的原单见证已复现：完整424原行加14盒行，决定tau的是row406。真实残差4.760201396055903e-18，原外包上端2.0816681711721688e-17；center余量下端1.3206623294959028e-12，导致tau=1.576205600258499e-5。收缩目标损失1.5713711089816667e-9，超过原全局1e-9门。原区间没有错包，但近边界中心放大了保守量。同顺序FMA仍不足；从-b开始的逐项FMA诊断给出约4.81349e-6的比例，正式固定夹具回归已确认tau=4.8134885325543476e-6，原U减新L=4.799786817999419e-10；完整438行及原六行上界证书经独立Fraction核验通过。

## 外包公式与充分性

对一行r=Σ a_j x_j-b，保留原区间O。同时以L0=H0=-b开始，按原列序计算：

L(j+1)=down(fma(a_j,x_j,Lj))
H(j+1)=up(fma(a_j,x_j,Hj))

fma只对精确乘加作一次最近舍入，down/up分别前进至相邻binary64；由加法对累加端点的单调性逐项归纳，精确r属于[L,H]。这对正负系数、抵消及渐进下溢成立；零也必须向外推进。结果取O与[L,H]的交集，仍包含精确r，且不比原O宽。不得将空交集接受为有效证书。

新分支任意fma或向外邻居非有限时，整条紧化分支弃用，保留原O；原运算自身的非有限/异常仍按原合同失败。没有近零截断，没有额外容差，没有扩展精度依赖。

只在residuals中应用交集，供raw残差及center slack=-residual(center)共同使用。strict_point的原点入池判定不变；numeric_point、目标dot、单位盒以及ratio计算不变。对每行正残差上端R和正中心余量下端S，原向外tau≥R/(R+S)仍保证(1-tau)raw+tau center满足该行。若S≤0仍保守退到原中心分支。输出MIX表示精确实数凸组合，不四舍五入为一个新binary64点。

## 实现与失败边界

实现仅落在contact_square_root_joint_support_offline/witness.cpp的内部逐行残差计算，不增加公开参数/接口，不改共享interval.hpp、HPIPM或控制器。保留FE_TONEAREST、MXCSR舍入位、FTZ/DAZ检查，构建保持-fno-fast-math和-ffp-contract=off；显式std::fma不依赖隐式乘加收缩。每32原行检查绝对deadline的逻辑保持。有限性、维数、原行上限及容量检查保持。

## 构建、验证和验收

依赖沿用Ubuntu22.04/C++17、CMake≥3.16、Eigen3≥3.4、GTest、nlohmann_json≥3.10.5及Python3解释器；Python核验仅用标准库，无新增第三方依赖或安装步骤。系统包来源和已有依赖安装沿用[原独立构建说明](../guides/CONTACT_SQUARE_ROOT_JOINT_SUPPORT_BUILD.md)。新增的CMake解释器查找使用系统Python3（本轮/usr/bin/python3.10）；缺失时由Ubuntu包源安装 `sudo apt-get install python3`。在仓库根设置TASK_BUILD为获准的新预检目录内的build/primitive，并创建该目录及scratch，把TMPDIR导出为同轮scratch；不复用旧冻结ELF。新增产物为witness_residual_test和witness_certificate_probe，原产物保持：

```sh
cmake -S src/aruco_precision_landing_cpp/test/contact_square_root_joint_support_offline -B "$TASK_BUILD"
cmake --build "$TASK_BUILD" --parallel 2
ctest --test-dir "$TASK_BUILD" --output-on-failure
```

CTest包含主27项GTest、新4项残差边界GTest和witness_certificate独立核验。后者运行witness_certificate_probe实际生成见证，由test_witness_certificate.py固定JSON的SHA并检查输入身份，再以Fraction验证全部438行、原MIX点、目标下界和原六行非负上界证书。可单独运行 `python3 -B src/aruco_precision_landing_cpp/test/contact_square_root_joint_support_offline/test_witness_certificate.py "$TASK_BUILD/witness_certificate_probe"`。

实际完整P反例由稳定JSON夹具和原文件SHA保存。测试先在原实现上产生1e-9门失败，再在补丁上通过；同一输出由独立Python Fraction逐行核验完整P/盒、残差外包、center slack、精确MIX和q目标下界，并核固定原U。涵盖正负抵消、subnormal/符号零、非有限回退、2/7维、舍入环境/期限/容量。对历史保存见证重放可比较旧/新区间外包，不能冒充当前Source因果闭环。

相关consumer回归至少包括row_cone/live、demand/current witness及集成构建现有测试；工作区按AGENTS要求构建测试。全部新构建/日志在同一持久12GiB预算和3小时绝对期限内；若预算不足则报告未验证部分，不能宣称完成。局部通过不改变第5次FAIL，不赋予source/实时/着陆资格；不运行第6次完整STATIC、actual-strict或仿真。
