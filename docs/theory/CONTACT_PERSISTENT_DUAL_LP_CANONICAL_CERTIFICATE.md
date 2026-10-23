# 原模型证书与原生cost回读的边界

2026-10-23，先于本修正代码。原CONTACT_PERSISTENT_DUAL_LP理论/BUILD、API协议a241d4b8…62191、native原始输出542137a3…2ba0及v1读者5d810b4b…9ec89/失败d35f635e…bcd9原字节保留；原资格仍FAIL，不回填。仅修复验证器把get_mat(row0)的浮点反缩放回读值当作原输入身份的问题，不修改算法、默认profile196、14个固定合成场景、原生程序/ELF、任何物理/数值/成本门，不再调用原生求解器。

## 根因与证明

唯一native运行正常结束14solve/7对象，58冻结输入前后不变。首solve前cost回读与原setter值吻合；后续重复/改q/改b共有12项回读与原cost相差1 ULP。原A/b/q/rhs、全部列kind/行号/box映射及非cost系数逐bit一致。原runtime f7c84030…61576的静态反汇编显示get_mat调用unscaled_mat，其中有浮点乘法和除法；这只是读取已装ELF，未加载或调用求解器。官方[get_mat](https://lpsolve.sourceforge.net/5.5/get_mat.htm)定义元素回读，[scaling设置](https://lpsolve.sourceforge.net/5.5/set_scaling.htm)明确196是几何/均衡/整数缩放、重复solve可保留原scales，均未给出反缩放的binary64逐bit逆变换保证。旧通用scaling页面关于默认关闭的文字与当前设置页面及实测196不符，不据其变更profile。

原物理模型始终是输入中的完整P={u:A u<=b,|u|<=1}，原A/b/q的binary64位身份继续严格核验。数值求解器只发现w，不作为物理模型权威。对任何有限非负w，使用原Ã/b̃而非get_mat的回读，重新核U=b̃'w+||q−Ã'w||1，仍由原P和unitbox严格证明上界；发现阶段任何舍入误差已经留在这个原模型残差中。原独立解析可行L及1e−7紧致性、full-A顺序numeric1e−9、phase原点见证或含向外S_I的严格下界均不改变。原生objective和诊断cost都不能代替它们。

## 最小验证器修正合同

1. 原case输入A/b/q/rhs、profile、version/shape、列kind/原行ID/box/系数/bounds全部继续逐bit或严格类型核验。仅get_mat(row0)的cost由精确身份检查改为有限数值诊断；每一个不同项输出实际值、原值和精确有理差，不能修改原cost或原记录。这里不引入1ULP或其他看过数据后选择的容差；也不声称一般n7所有系数能逐bit反缩放。
2. cost诊断不参与任何B/C/U、phase S_I/D、primal或紧致性计算。所有原数学/符号/残差/正负号/回调/100迭代/post-deadline/UNKNOWN拒绝/EOF/API计数和H0边界保持。原A/b/q任何一位变更、漏列/错kind、负/非有限w、原证书及门篡改仍必须拒绝。
3. 先用同一实际raw复现旧验证器失败，再修改新独立版本；保留旧读者/失败与真实小回归夹具。新增实际raw及cost诊断的单元测试，并保持全14case纯Python roundtrip与截断/篡改CLI测试。先冻结新读者、测试、合同和原raw身份，再仅重读同一raw；不得新增LP或改变原生程序/profile。

修正后通过只表示这14项纯合成原模型证书和接口门在新准确合同下被核验，不能称旧API位回读门通过，不能推断真实120/2182/一般n7/450ms/源50ms或完整着陆通过。实际开发方向仍须先完成正式core/driver、异常与因果时钟、隔离构建及独立读者后另冻。全部已见数据仅回归，原初态/30s/5mm/Tc/39或42/NMPC/GT边界不变。
