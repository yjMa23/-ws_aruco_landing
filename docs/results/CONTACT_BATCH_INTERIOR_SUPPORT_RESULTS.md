# 批量内点支持：合成通过，原193固定筛选失败后停止

2026-10-24，0cf2204之后的新test-only候选。先冻结[理论](../reference/CONTACT_BATCH_INTERIOR_SUPPORT.md)、[构建](../guides/CONTACT_BATCH_INTERIOR_SUPPORT_BUILD.md)、[合成独立协议](../guides/CONTACT_BATCH_INTERIOR_SYNTHETIC_VALIDATION.md)及[固定120合同](../guides/CONTACT_BATCH_INTERIOR_SCREEN.md)，未修改旧源/NMPC/plant。原完整A/b/单位盒/噪声/频率/先验/参考/时钟保持，未读GT。**本候选STOP**，不换LLT/profile/步数/缩放/精度/顺序/严格点门翻案，不跑完整battery/窗口/source/cal/test。失败不证明物理不可行，完整目标未完成。

## 方法及已验证范围

一次准备完整原G/h与数值行缩放，同P≤20个方向共同迭代，每q使用当次原始—对偶Newton/LLT两rhs；不使用旧simplex/基/逆缓存/QR/选行。乘子在迭代中保持正，最终转换回原行，以原完整G/h向外核B/C及`U=B+||q−Gᵀλ||₁`。无截断、jitter、fallback或隐藏重启。可行性由当前完整P的严格点证明；无点时单独phase用物理权重和S_I及D下界，不给无盒δ套支持盒公式。

首实现10项GTest通过；审查发现G/h准备落在solve而非synchronize、新失败版本消费及phase预算诊断不完整，实施前理论不变，原实现/日志保留后修实现。随后13 GTest与合成边界读者9项通过。唯一standalone合成probe8请求/22支持（含1零q），独立Fraction核21非零支持、非中心fused点、空/非Slater未知与原行缩放全过，max解析gap1.5413270659792033e−10。606源码/头/ELF/工具/实际ldd文件在执行前后同一；outer3.068182ms是八个小合成请求的完整输出，**不是原120或完整source时限**。

补充真实筛选driver后，复制源码及两个旧头到空树重新CMake构建：13 GTest、9读者/8合成driver检查通过；所有方向仍为解析toy，不访问真实P。增加两份冻结raw夹具后，开发和空隔离读者目录各32 Python通过，覆盖严格点、非负/非有限、零q/空集、错版/错时钟、预算/期限失效与更高版本恢复、缺失/多余输入/结果、输出失败、固定L伪造及原失败状态不回填。C++及新数值核心之外的共享代码未改，不宣称新全仓colcon或旧安全源重跑。系统Eigen3.4.0/GTest1.11/nlohmann3.10.5/Python3.10.12及运行库外置。

## 原六模型120唯一实际筛选

先只读复核原pre_screen_identity全部SHA、四原数据及120固定L在原完整P中的严格有理可行性，零新增评价LP，0.913415859s评价另报。615文件及实际运行库先冻，原screen SHA52e3d822…31bcec、原L408e55fc…74456不变，只运行一次新`screen_probe --screen`：

| case/model | 本次结果 | math（含同步/全部batch/原认证） | 返回/合格支持 |
|---|---|---:|---:|
| 0/0 | LLT_FAILURE | 2.663978ms | 0/0 |
| 1/1 | 8项ITERATION_BUDGET | 16.101586ms | 20/12 |
| 2/78 | LLT_FAILURE | 2.888598ms | 0/0 |
| 3/96 | 合格 | 2.404379ms | 20/20 |
| 4/107 | 合格 | 6.465898ms | 20/20 |
| 5/268 | LLT_FAILURE | 13.847431ms | 0/0 |

全部6结果/6实际flush时钟/summary保留，120义务完整列出；60没有返回的结果明确BATCH_UNRETURNED，不称这些已全部求解。其余8返回但拒绝，52提交合格（含4零q）。独立原模型证书和固定L紧致性52/52过，maxgap6.033057755629179e−10；整体数学/批接纳/成本门均FAIL，native exit1。765189B raw，父outer**56.405093ms>事前25ms**，含输入/输出open、spawn/wait、实际编码/flush/close/fsync/exit，不含父freeze/hash和收据；未扣失败、初始化或慢样本，不是公平80%或完整source50ms测量。

独立读者同raw退出1；复制源读者对同raw、同输入/固定L/receipt重读，报告逐字节一致，未再调用真实kernel或评价LP。615冻结文件实际执行前后不变。

## 失败原因的证据边界

只读最后8个预算耗尽记录，重新以完整原G/h/最终raw λ计算Fraction及向外B/C/U，不依赖失败记录可能尚未更新的旧证书字段。8组λ均非负，重新计算U−固定L为1.43309e−12至1.67105e−12，原紧致性门及内部gap均满足；失败点中7个在精确有理数下仍微量出界，最大8.17191e−18，另1个精确可行但全部8个均未通过原Interval严格点门。因此这8例的直接拒绝原因是当前point认证，**不是负λ或支持界不紧**。这项诊断不回填原status或筛选FAIL，也不调整冻结严格点要求。

另外三个批次只记录到LLT_FAILURE；原raw没有H、s/λ比及失败lane/iteration，不能声称已测条件数或已证明某个病态根因。原完整输入和所有方向保留。下一需要独立冻结最小单case诊断合同，记录失败矩阵/状态并有理核对；不得重跑6/120、改参数尝试通过或把调试执行当新成功实验。支持上界证书和非空严格点需要在下一新理论中明确区分，同时仍须处理phase/coeff→RHS/全部方向/必要证明和输出总成本。

62580B小型已见回归夹具保存原case0/1的完整input literal、原result/时钟、40个固定严格L和原始文件SHA；它是只读投影，**不是新的native最小重跑**。6项真实失败回归验证所有原身份、LLT未返回义务、7个微出界点、8个非负紧界和全部失败/不可采用状态仍保持。原完整输入/raw/L/失败及旧冻结基准在build保留，未删除或重新标为未见。

## 证据索引与复现边界

RUN为`build/contact_batch_interior_support_20261024`，不提交build、原大数据或档案。不另称新archive或恢复；等效隔离构建只依赖声明的系统库与复制源码。

| 文件 | SHA256/范围 |
|---|---|
| `theory_before_implementation.json` | 数值核心前冻理论9cc911ee…e9dd45/BUILD0f176636…13b0be |
| `first_implementation/`、`first_implementation.json`、`first_tests.log` | 首10项及原实现，生命周期审查修正不回写 |
| `synthetic_before_execution.json` | 606文件冻结，SHAbda40f925b90e2b612b49c24c9c3677e34779c6be6bda9a40cb5fa62ede6a6a7 |
| `synthetic_raw.jsonl` | 27171B，SHA8890bbf2b94149acc7b5bf762479e65d24a056cb85ff1e36983dd8efe7ff8757 |
| `synthetic_independent_report.json` | SHA f212111cff7e54b2890169d4cd70205fc5472e8c27f7540f7cf2b8bdacbc1058 |
| `screen_preflight.json` | 原120 L及旧身份依赖只读重核，零新LP/GT |
| `actual_screen/before_execution.json` | 615文件冻结，SHA51fac7ce1876c6a00b000aa00d9795cc73a9bdfcdcb3f672a317c83e64637a8b |
| `actual_screen/raw.jsonl` | 765189B，SHAffa6767140e2e8cb0d76a809d93d21aad35b72a1909f4a36a72d3bb3c57a5bcf |
| `actual_screen/receipt.json` | SHAc28a802e6b22e4aff007e7a6f0636f6e91971af861418a5824613a3389de8a87 |
| `actual_screen/independent_report.json`、`isolated_independent_report.json` | 两份同SHAa287e4c744fa24da27ecab880e79775f7cdac3a1a95e34f868b843766f6cd5cc |
| `diagnose_failure.py`、`failure_diagnostic_before_implementation.json`、`failure_diagnostic.json` | 只读8预算结果，报告SHAb1a9e529e5645d56c765e7da5cd4efd45eb1cf4c8effe768574509326e95712f |
| 模块`fixtures/synthetic_batch.jsonl.xz` | 2356B，SHA539ab48140c3460f108f85e9dddba0fbab1a58d24e0642421b92b0a4d7ad837e |
| 模块`fixtures/actual_screen_rejection.json.xz` | 62580B，SHA292a3eedfb9cced4756cc7cf8f6d45d21e87dd8f6a86ac52d7371858cf486d77 |
| `isolated_*`日志及树 | 第一核心和随后screen各复制源码隔离构建；最终32 Python空目录重核 |
| `post_screen_scope_review.json` | 原synthetic仅后续target注册引起两CMake元数据变化，原件逐SHA另存；actual615当时全部不变 |
| `actual_screen/batch_before_comment_only.cpp`、`comment_only_*` | 实际筛选后只补中文算法说明，非注释行完全相同；原源码保留，不重跑真实数据 |
| `completion.json` | 最终模块/文档/收据SHA与旧冻结文件映射；系统依赖及大输入外置 |

只允许只读复核原raw，不默认重跑已STOP的真实candidate。新合成/异常回归构建按BUILD，完整Python可执行`SCREEN_PROBE=<新构建screen_probe> SCREEN_LOG_DIR=<全新日志目录> python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_batch_interior_support_offline -p 'test_*.py' -v`；native driver测试只生成解析toy，不读真实P。独立screen读者CLI见代码`--help`，复制到新输出路径后同原input/raw/L/receipt验证应exit1，不能把预期失败当重跑依据。

H0/adoptable/source/fullgoal=false。旧160ms理想连续必要窗、假定50ms后110ms和旧实际source193288.105586ms后剩0保持；本轮没有新窗口/当前可达采用资格。完整因果源50ms及长失效重捕获、真实发布交接采用、原初态/30s/5mm/Tc100/39或42/NMPC门下命令plant接触/反弹/连续驻留恢复、未见controller/失配非对齐/五场景公平均未通过。唯一当前入口NEXT，所有旧STOP和离线禁令保持。
