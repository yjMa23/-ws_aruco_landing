# 等价行筛选：工作量与成本门失败后停止

2026-10-23，承接ce817a4。理论、BUILD、两独立设计读者及实现前协议均先于代码；只运行一次原2182组构图，没有LP/QR/NNLS/GT、支持求解或预测源执行。该路线已因工程门失败STOP，不扩支持电池、源或cal/test，不调权重/次序/门重跑。

原物理A/b/单位盒/噪声/频率/先验、原观测/RHS版本/时间和15340支持义务保持。固定非重叠正负pair、共同正面键、双栈末三行、2^-52非负且精确和1的权重与完整stored-A残差，只对严格蕴含的原行去除数值scan资格，完整原行仍保留。若图证书有效，完整可行域及无界delta原phase LP严格等价；不替代原full-A顺序numeric1e−9门或声称非空。

## 唯一实际结果与停止

执行前冻结8775948d6100e17f4aa0ff2a31ce6f48e34886ee7cfad6cb8d3429672e3a9969，实际隔离ELF SHA758acb023bfc39883727e9250f32c7106c9dc26791dac4911f345d4fba733a7d。完整2182组/1088phase义务/15340query义务、4365实际输出均保留，raw486332579B/SHA2a3a4fc866e879c8a43a6b60aedc9c5136c62f9d4f7e947ba1c97b8575af96dc。原两个frame共562872 stored行，保留250836，原未证行没有删除。

| 冻结工程门 | cold100 | frame193 | 判定 |
| --- | --- | --- | --- |
| 加权保留行≤20% | 1015578/2182560=46.531504% | 1080244/2527512=42.739421% | 失败 |
| 完整构图业务≤20/10ms | 257.959629ms | 157.277875ms | 失败 |
| 六种kind各至少压缩半数stored行 | 六kind均通过 | 六kind均通过 | 通过 |

W按原row_count*(query_count+phase_flag)逐组计，不忽略0方向、1088phase或43同矩阵重复组。整数5W'−W分别2895330/2873708>0；构图成本为子预算12.89798145/15.7277875倍。native与父收集器均正常完成后exit1，非超时；outer8.917749919s、外解释器wrapper9.246058203s，包含哈希、启动/解析、全部失败/图对象/必要编码输出、flush、父wait/close/fsync及退出，不扣慢样本。process摘要前8.678287528s。family construction_s=0只是未分摊占位，实际业务时间在frames/kinds，不能称phase或coeff构图免费。

原六kind retained/original：base50829/114168、refined50825/114168、precontract10029574/62016、precontract19344966/104448、state10029623/62586、state19345019/105486。充分删去一半行仍未达到必要联合工作量门，构图自身也超过完整源50ms；不据此证明原物理任务不可行。

## 独立读者与回归

首次v1完整只读105.414864s后在原输入EOF摘要的字段覆盖处失败：ORIGINAL_INPUT_SUMMARY:KEYS，5552B报告SHA2a1f8501369b0025e2f17763856f8cb5f565f71e3ce19910c36f8ea8946bd790；不能据此称全部数学已验。合成fixture漏原4个安全标志，先新增原scope复现再最小补严格预期H_s=0/fullgoal=false/no_LP_or_QR_executed=true/source_gate_pass=false。strict keys/值类型、全部数学/门不变；4字段逐项缺失/篡改和extra均拒绝。v1冻结源/报告/失败与修复前复现日志全保留。

v2 reader SHA0dae50af278127c7145d5ebd5e13684f811147b9b0af63c6cf244a3d6abb637a，test SHA54ba473c50cdca8292791c0ea2fe14123292a90b4d6ff0606b4e5526a4ddd9dd；21项合成再次通过。独立field-only审查SHA60e9eb88…31bf189，refreeze32a36e77…5fd71b后只读同一raw，实际producer/core/全部原文件不重跑或修改。完整v2复核104.114227s终态exit1：全部2182组/562872原行、245592候选pairs、789500实际尝试及312036成功蕴含节点数学通过，DAG/phase精确和1证明、全部原身份及前后依赖SHA一致；prefilter=false及exit1是工程失败的预期合同。报告1219385B/SHA4f701bcfbf07da3af83dc3fa688733013810643f7942a1f0d155b8f8964fad4f。最终只读审查5443B/SHAb7fc7f6f123a8df434fb4f98416d1be5648ba82712b1d6cc6426a91984397106核原raw LF/字节/SHA、全部摘要与四个帧门失败，无实质未决项，没有再次producer/reader/图或solver。

开发与隔离构建均通过2CTest（15组GTest及SHA self-test），最终新增测试源码晚于首ELF的问题已实际增量重建后再测，旧记录不混算。独立读者17项加收集器4项为21 Python，含真实大小2182/1088/15340纯合成统计拼接及截断/多余/summary/timing拒绝。启动前收据遗漏先有失败回归，再修复hash/open/Popen/权限/执行格式失败及timeout前缀记录。隔离8条CLI拒绝全过、ldd无solver库；系统依赖外置，未称干净机。

新增case1684真实夹具80296B/SHAd0f5596b5118c457894e17bdfcb07ac87b19f873ca8d36f1870bec176e461893：原完整P384行、629次实际尝试（294成功/335失败）、保留90行，23.4375%>20%。6项独立回归核图有效并拒绝权重/错误pop/漏失败/旧真实RHS/版本/literal篡改，测试通过复现候选失败。单case仅为反例事实，不代替整帧加权门；不读取预测GT或求解器。新Python合计27项。

## 实际封存与恢复

单一STOP主包`build/contact_equivalent_rows_delivery_20261023/equivalent_rows_STOP_checkpoint.tar.xz`为53032684B/SHA94da726a431d3b1f5634819ef05d1148e0bd0d9733230bf78b2f52224b42414b；MANIFEST SHA67882837b66fd2e5f7cf14b0d745b1fe3700dd4c11d58285ee40899a25e1b6a2。186 payload共572153566B，加manifest共187文件已实际独占创建、fsync、重开逐项核SHA/size/mode；原始文件前后不变，raw及原电池各仅收一次，v1失败/冻结源、v2完整报告、审查与真实夹具均保留。恢复后27 Python全通过，外wall9.280701161s，测试后manifest逐文件再核不变；未重跑native实际电池、完整Fraction读者或solver。

最终`delivery_receipt.json` SHAcad054c63147cd60d1f3c6b507491ee9925bda069bd938f80b03e5b8df5a6151；包/恢复625MB，余盘3.6GB。原capture/模型及系统依赖按exact SHA外置，不称干净机或全部外部输入闭包；根最终结果/索引/SYSTEM/NEXT/HANDOFF为postseal文档，未回写主包或创建补包。恢复成功不改变工程STOP。

## 能力边界

不继续该栈路线、孤立NNLS、旧固定Bernstein、working-row、旧逆/dual缓存或精确构造候选。原理想连续160ms/假定50ms后110ms保持，旧真实source193288.105586ms后仍0。本次没有新窗口或可采用命令，H0/未注册/source50ms/adoptable/fullgoal=false。

完整因果源初始化/更新/长失效重捕获/全部支持/连续包络/必要输出50ms、真实发布/交接/采用/当前可达、原初态30s/5mm/Tc100/39或42/原NMPC求解器门及实际命令plant接触/反弹/连续驻留恢复、独立未见controller/失配非对齐/五场景公平仍未验收。当前唯一入口为NEXT开头；原失败/输入/冻结baseline全部保留。
