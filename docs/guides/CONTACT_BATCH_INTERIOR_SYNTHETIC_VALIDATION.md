# 批量内点合成独立证书协议

2026-10-24，在首10项GTest通过后、standalone probe/读者代码之前。首实现和随后实现位置/版本消费修正快照保留于RUN；未使用真实P或GT。主理论及固定60步/0.995/1e−10/1e−9 profile不变。

只增加无输入能力的`synthetic_probe`，argc必须1，硬编码八例：n2半径.5盒四单位方向；n7半径.5盒十四方向；n2非中心[.1,.5]×[−.5,.5]两q(1,1)/(-1,0)且phase；同非中心无q单独phase；空集x≤.5且x≥.75单独phase；n2盒交替乘1e6/1e−6原行缩放的q(1,-1)；同空集零q+phase；x=0边界集无q+phase。合8请求/22支持，非Slater例只验拒绝且不得EMPTY，不要求特定数值失败名称。

独立Python仅标准库Fraction，直接读取原合成输入及原canonical λ/point/Interval：λ有限非负且未经裁剪；原全P/盒严格有理可行；B/C包原精确和；U_hi包bλ+||q−Gᵀλ||1；逐解析真实支持(.5、1、−.1)核原1e−7门，不使用producer point冒充外置固定L。phase NONEMPTY逐完整P点核，SUPPORT_POINT须绑定本次合格支持；EMPTY核原S_I及D_lo≤(−B_exact−||C_exact||1)/S_exact且D_lo>1e−10。零q不代替phase，UNKNOWN不代表物理不可行。截断/非有限/错版/字段不足/EOF多缺、假U或负w拒绝。输入/输出/源码及ELF/工具链/实际动态库先冻结，实际probe只运行一次，独立读者可只读重复验证，原件不覆盖。

现有依赖新增声明仅standalone合成输出使用本机`nlohmann_json 3.10.5`纯头（CMake find_package，Ubuntu nlohmann-json3-dev3.10.5-2）；无安装或新runtime、无OpenSSL/LP/GPU。CMake增加`synthetic_probe`目标，与同核心链接，不接受文件或真实矩阵。读者`verify_synthetic.py --raw <固定raw> --output <独占报告>`，不导入C++或任何求解器。相应异常小测试，开发与复制源隔离CMake/GTest/Python均须通过。

这一资格不授真实6模型120或成本门；其输入/固定L/父outer合同仍须另冻结。源码未改共享代码，不为本次合成资格重跑旧已停止真实LP或完整源。
