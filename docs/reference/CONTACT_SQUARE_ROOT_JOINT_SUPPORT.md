# 平方根Newton与联合可行点支持证书

后置状态：已实现并仅一次原120数学通过，完整66.794145ms超25ms，固定候选STOP；本文件下方保留代码前设计合同，最新结论见CONTACT_SQUARE_ROOT_JOINT_SUPPORT_VALIDATION/EVIDENCE_INDEX，勿重跑真实输入。

2026-10-24，在单case诊断之后、候选实现之前。**设计合同，尚未实现或验收**。原9a03766筛选STOP及单case诊断原件不变。本候选不形成加权Gram矩阵，而对完整加权约束做平方根分解；另外将支持上界与非空/下界见证分开。不是旧QR支持基/选行/逆缓存路线：不调用旧QR代码，不选子集、不从近似基求非负λ，所有乘子仍由完整原始—对偶迭代生成。无新数值profile搜索。

## 输入、边界、原因

P={u:Au≤b,|u|∞≤1}，n=2/7、原行≤2048，完整原binary64 A/b、q及盒保持。u是归一化预测模型系数，**不是UAV位置/姿态/真实状态**。各q的米/弧度和导数单位沿原Specification，不能跨axis/导数混用。key/坐标/revision、原观测/reference/current_time及50ms实际源时钟不改；模块仍test-only，无GT/源注册/控制副作用。

原case0诊断在lane10/iteration27显示：精确的准备后、浮点D当有理数的GᵀDG仍SPD，κ界约4.8643e24至1.9457e25；实际浮点H的有效下三角对称矩阵det<0、第二pivot=0。已有17个原P严格点，但当时λ残差U≈18.62058、最优现成点L≈1.921015，差16.699565，故**仅换严格点门/共享下界仍不能修复该快照**。新方法必须同时避免已证矩阵形成失效和解决近最优点认证。

## 同一Newton方程的平方根解法

沿旧完整准备G/h、数值行缩放和原始—对偶变量x,s,w，D=w/s>0，r_p=Gx+s−h，r_d=Gᵀw+c；c=−q。对predictor/corrector的r_c，原消元要求：

```
(GᵀDG) Δx = Gᵀ(r_c/s − D r_p) − r_d
Δs = −r_p − G Δx
Δw = (−r_c − w Δs)/s
```

不形成H或Gᵀt。令d=√D、B=diag(d)G，薄分解B=Q R（QᵀQ=I）：

```
y = (r_c/s)/d − d r_p
z = Qᵀ y − R⁻ᵀ r_d
R Δx = z
```

乘Rᵀ即得到原Newton方程。这避免先平方条件数后将大项相减形成H，也避免先形成Gᵀt的rhs抵消；数学LP未改变，不宣称消除所有病态。用本机Eigen3.4 HouseholderQR，R取matrixQR上三角，Qᵀ以Householder序列作用于y，不生成m×m Q。[Eigen3.4接口](https://libeigen.gitlab.io/eigen/docs-3.4/classEigen_1_1HouseholderQR.html)只提供数值候选，正确性由原模型证书决定。每q/每迭代一次分解、两rhs复用，不跨q/RHS版本复用因子；R对角须非零/有限，禁止jitter/备用后端/新精度或rank阈值调参。

其余固定：最多60步，原起点、rho行缩放、Mehrotra σ和0.995正步长保持；s/w中间值严格正且有限，canonical λ=w·rho未经裁剪。异常/过期/错版全失效，更高revision才恢复。phase的δ无盒，仍只由原严格点或S_I/D分类。

## 联合见证与原门保持

同一完整P/revision的严格binary64系数点池最多J+1（J≤20，额外1为当前版本已重核的旧/phase猜测）。原P变化全部重新验证，坐标变化清空；旧点不是免费可行或旧λ。每lane至多offer一次严格点；已有点仅作同P下界，不决定预测中心、不替换实际UAV状态。任一offer逐全P Interval和盒验证，失败点不入池；无池不假定非空。

每次新offer后至多一次计算当前池点的binary64均值，只有重新通过全P验证才成为中心c₀，否则保留旧合格中心。每个点可给L_j(q)=qᵀu_j向外下界，取最大。点池证明NONEMPTY，并可为其他方向提供下界，避免要求每个方向自己返回一个可严格认证的近最优点。

raw x仍必须满足原完整numeric≤1e−9门，不能放宽。若x未通过Interval严格点而有合格中心，可构造**精确实数意义**的z=(1−τ)x+τc₀作为下界见证：逐原行/盒求R_i=upper(a_iᵀx−b_i)，S_i=lower(b_i−a_iᵀc₀)。对R_i>0且S_i>0，τ取区间向外比值R_i/(R_i+S_i)上端的最大值；某违反行S_i≤0则τ=1，τ截至1是已知中心的精确分支，不截乘子。τ=0/1直接使用已证明端点；中间τ为原binary64常数，(1−τ)按精确1减τ定义、计算L用Interval包围，不将rounded z冒充严格点。

证明：R_i≤0的行两个端点满足时任意凸组合仍满足；R_i>0时选τ≥R_i/(R_i+S_i)，则(1−τ)(aᵀx−b)−τ(b−aᵀc₀)≤0。τ=1中心可行。独立读者以Fraction直接构造z核全部原行/盒，不依赖producer“可行”旗标。混合见证不入binary64池，不生成递归见证图；实际编码只需同版本x/c₀/τ及原q，不能省略成本。

对本次λ仍以原完整A/b+盒、原Interval生成U=B+||q−Gᵀλ||₁。严格非负、fullnumeric、期限等原门保持，运行时仍需U_hi−max(L池,L混合,L原严格点)≤1e−9 max(1,|L_lo|)。这是原同尺度gap的可行点证据变化，不是放宽门；原独立开发1e−7 max(1,|L_frozen|)及固定评价银行不变。没有L即pending/fail，不读评价L/GT到producer，不为算法生成新评价oracle。

## 因果依赖、成本与有限验收

phase/旧P coeff4→cap/product/RHS→新P current6/future14仍分版本。一个新test-only模块处理完整phase和所有方向，新见证池可避免重复非空求解；必要认证、池/中心验证、平方根分解、结果构造/编码/实际输出均计入。每步O(Jmn²)，存储O(mn+Jm+Jn²)，池检查O(Jmn)且必须实测；不能从复杂度或17个已见点预测50ms。

固定门和停止顺序：

1. 普通C++/GTest验证平方根Newton与原方程的合成解；对已见单case快照只测试一次线性Newton步（不是重新执行LP迭代），原G/D精确方程的尺度化backward error≤1e−12且全有限。再验证点池/混合见证的全部原约束、零/边界/无中心/非法中心/非有限/错版/期限/恢复。独立Fraction读者和复制源隔离构建全过才触及真实LP。
2. 仅一次原六模型/120的已见筛选，原screen、固定L和参考/时钟保持。120全部原非负证书/fullnumeric/原紧致性门通过，所有批接纳且完整outer≤25ms；失败保存反例STOP，不改分解/profile/池容量/τ/缩放/门或追加LP/寻点翻案，不将回归当未见。
3. 筛选过门后才另冻完整2182/1088/15340、cold/193各≤450ms和公平比较、同参考完整200cell/实际延迟Tc100ms协议；再实际重建完整因果源的init/update/长失效reacq/全部支持/连续包络/必要编码/输出，每帧≤50ms。所有慢帧/初始化保留，不能删诊断费用后声称实际source成功，也不能把原测试raw编码量当原source日志量。
4. 源资格后才完成真实发布/交接/命令采用/当前可达、原初态/30s/5mm/Tc100/39或42/NMPC门下plant接触/反弹/连续驻留恢复、独立未见controller/失配非对齐/五场景公平。全部旧STOP与离线禁令不变。
