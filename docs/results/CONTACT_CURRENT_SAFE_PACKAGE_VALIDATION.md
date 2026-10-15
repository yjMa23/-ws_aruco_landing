# 当前源码安全纯 C++ 包回归

2026-10-13，本轮状态 `SAFE_CPP_PACKAGE_CURRENT_SNAPSHOT_VERIFIED`。仅包级回归通过；完整离线目标仍 `ACTIVE`，不构成着陆、真实安全概率或运行解禁。

## 范围与隔离

先读当前 AGENTS、根/包 README、NEXT 与旧安全审计/命令协议。当前 CMake 注册的33个 `_test$` GTest与旧目标集合完全相同；审计直接测试源和32个math源无发布者/进程启动，生成CTest再次核对仅运行这33个目标。ament的Python wrapper负责XML，不执行包中Python业务测试、launch/SITL/飞行或ROS节点。ROS节点只随包构建，未运行。

新空构建/安装/日志在 `/dev/shm/contact_current_safe_package_20261013`。实际mount为`rw,nosuid,nodev,inode64`，无noexec；复制`/bin/true`的实际探针exit0，没有修改挂载。新压缩证据持久保存到repo新RUN，未占用`/var/tmp`归档预算；不修改旧build、日志、XML或FAIL。

## 实际结果与独立核对

| 检查 | 本轮实际结果 |
|---|---|
| 全新 colcon Release / symlink-install / compile_commands 构建 | exit0，59.5s |
| colcon test，审计33目标，`-R _test$ -j1` | exit0，1.97s |
| colcon test-result --verbose | exit0；604 / 0error / 0failure / 0skip |
| 独立解析33份GTest XML | 571用例；0failure/error/disabled/skipped |
| 当前源码/编译依赖 | 368包文件、77编译单元、1263依赖SHA全部一致 |
| 实际setup下运行库检查 | 33测试、30唯一运行库无缺失，exit0 |
| 旧包证据保护 | 932文件/链接逐项不变 |
| Git保护 | HEAD文件SHA、commit及index SHA前后一致；既有stage不动 |

604为571个GTest加33个CTest包装，不能称604个不同用例。唯一编译warning为原`terminal_contact_stabilization.cpp`的未使用参数，未改相邻代码。此包注册不覆盖generated acados terminal solver或共同任务runner；相关连续求解与执行资格只归对应独立模块/共同任务证据。

附加诊断发生过一次新FAIL：运行库检查漏source ROS setup，导致`time_source_guard_test`间接库not found。原诊断exit1及完整stdout保留；按实际包完整setup新路径检查exit0，不重分类原FAIL。实际包测试本身始终在完整setup环境运行。原3FAIL/2NotRun、native理想double FAIL、首次cold共同闭环raw4与完整时限FAIL全部保留。

## 复现与封存

RUN：`build/contact_current_safe_package_20261013`。`PLAN.md`明确I/O、假设、验收；`package_required_tasks.py`沿旧协议仅改隔离根，`run.py`保存实际命令/环境/退出码/耗时/日志SHA；安全选择、CTest精确命令、XML独立结果、执行二进制SHA、源码/外部header快照、工具链版本与运行库SHA均保存。

完整raw归档：`build/contact_current_safe_package_20261013/raw_evidence.tar.gz`，15.021MiB，2483成员逐项SHA/链接核对通过，SHA256 `8d83b521a985ca2f6f1daa8a17f194aa4ae5c3280252233672ca6bad660afd71`。

补充完整RUN元数据归档：`build/contact_current_safe_package_20261013/metadata_evidence.tar.gz`，43成员逐项核对通过，SHA256 `0396037b4cdc2b3e0eb6d0c90f8a5fe963ec2fb351377af94aa4a484d5d0203c`；包含原运行库诊断FAIL及新setup检查、完整原命令记录和raw manifest/seal。创建归档的最终命令及退出码另外在RUN保存，未覆盖任何旧文件。

**GOAL：ACTIVE。** 本轮只完成最新包源码snapshot的安全回归。SITL、在线接管、动态接触、正式采集和实机禁令保持；接触前终端结果不得称着陆成功。
