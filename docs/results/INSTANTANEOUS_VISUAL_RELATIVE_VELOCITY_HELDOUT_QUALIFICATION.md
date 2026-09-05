# 瞬时视觉相对速度独立数据资格化

## 实现检查点

已按计划 `1e8fc4b` 实现显式 `--held-out` 入口；当前尚未执行prospective capture或held-out source评分。

R0恢复函数与design提交逐字一致。新增manifest安全/采集入口、最少500个accepted origins、上游原始分母retention>=99%以及失败早停检查。原design JSON的gate/classification回归通过；新增检查首次因入口/helper缺失失败，随后9项unittest通过。既有隔离build的全仓回归为570 tests，0 errors/failures/skipped，diff check通过。

下一步在此实现提交的干净隔离worktree完成构建/测试、相同命令dry-run后，只采集一次rigid_body_motion seed1。所有relative精度门保持原值，生产控制与下降权限不变。
