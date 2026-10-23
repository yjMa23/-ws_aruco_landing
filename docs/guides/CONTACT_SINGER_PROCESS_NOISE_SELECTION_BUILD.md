# Singer过程噪声开发集筛选构建

本实验RUN为 `build/contact_singer_process_noise_selection_20261017`，只使用原五个 DEVELOPMENT episode 和已核SHA的观测源。理论、候选集、门限及失败处置见[筛选合同](../reference/CONTACT_SINGER_PROCESS_NOISE_SELECTION.md)。实验不改旧Singer、校准artifact、测试集、runtime、窗口、NMPC或物理参数。

输入目录由既有观测证明SHA认证；完整3005帧、五个scene、seed、tick和时间戳必须与父development一致。每次候选运行只消费原观测与原接纳状态。GT只由恢复后的独立Python评价器读取。依赖限于现有C++17、Eigen3、GTest、项目冻结build prefix及Python NumPy/SciPy；不新增库。

复现顺序：

1. 先将本理论和构建文件、四值候选协议、父输入目录/manifest SHA和Git保护清单写入新RUN，并计算协议SHA；已存在RUN/产物一律拒绝覆盖。
2. 两个隔离空目录分别配置并构建候选单元测试和导出器。固定 `OMP_NUM_THREADS=1`、`OPENBLAS_NUM_THREADS=1`、`PYTHONDONTWRITEBYTECODE=1`；将 `TMPDIR` 指向用户目录下的独立实验临时目录，避免使用已满的根分区。
3. 两套二进制分别运行四个 `g` 候选，每个候选覆盖全部3005帧；保存原逐帧输入身份、21格输出、KF状态/协方差、分阶段时钟、完整命令/环境/日志/退出码及ELF SHA。`g=0.02` 必须对齐冻结父模型。
4. 独立Python/SciPy reader只对恢复的development输入及四候选输出重建所有滤波步骤，核对状态、协方差、21格均值、角通道和supported origin集合，再计算开发误差、排序和唯一开发门结果。保留全部候选及失败输出。
5. 输出先按literal成员封存，再逐成员实际恢复、fsync、重读SHA后执行独立重放；两构建完整输出逐字节比较。报告同步明确是否通过开发门、`H=0`和下一步是否允许另建cal/test。全程不产生在线命令或plant评价。

验收要求为四候选×两构建×3005帧，协议SHA在运行前冻结；基线parity、原接纳/支持身份、独立数学重放和封存恢复全部通过。若开发门拒绝全部候选，则只交付完整负结果并结束本候选族，不以修改门限或回读cal/test救援。
