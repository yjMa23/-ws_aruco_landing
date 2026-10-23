# 原生支持后端失败边界补充

2026-10-19，探针编码前。保持已冻结core、zero-H/ROBUST/100/tol1e−9与所有280原始结果不变。新增独立探针只调用同一support API：n=1，u≤−.25和−u≤−.25，unitbox，q=1；该支持LP严格空，不能把求解失败解释为原模型空或发控制。预期原生后端非零status、valid=false、bound=NaN，迭代不超过原100，raw primal/dual/status保留。phase已在原单元以同样空集核L≤.25且L>0，不将support的失败偷换为phase证书。编译/原执行及恢复重新编译执行均须记录，未改原core/数据或搜索配置。
