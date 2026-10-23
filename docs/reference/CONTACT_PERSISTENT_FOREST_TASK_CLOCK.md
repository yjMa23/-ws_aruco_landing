# 原任务边界的精确二进制时钟判定

2026-10-19，时钟修复编码前。任务结束仍为1030s，cell端点按原存储binary64解释。I(origin)+I(right)的向外上端会把精确等于1030的最后cell误拒绝；不能改任务预算或借数值误差接受真正超界的cell。

使用IEEE binary64最近舍入、无fast-math/FMA重关联下的TwoSum：s=a+b，z=s-a，e=(a-(s-z))+(b-z)，则有限无溢出时s+e精确等于输入两个binary64的有理和。判断s<1030，或s==1030且e<=0；s>1030拒绝。origin位于本固定任务量级，right在0..1，所有中间值有限，标准error-free变换条件满足。不以long double近似等于或新增epsilon决定边界。

先增加origin=1029、right=1的原200cell边界回归，旧实现应仅199合格；再修复同一inside谓词的统计和记录位置。另加两组TwoSum残差符号反例，独立Fraction核精确和。连续段长度用向外减法下端保守记录，不以累计浮点加法延长Tc。本模块仍只是理想几何区间，未验实际可达/接触。
