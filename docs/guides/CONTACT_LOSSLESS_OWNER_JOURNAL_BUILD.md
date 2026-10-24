# 分区无损证明传输构建与复核

先读CONTACT_LOSSLESS_OWNER_JOURNAL。本次不新增依赖：沿GCC11.4/C++17/CMake3.22/GTest1.11/nlohmann3.10.5/OpenSSL3、Python3.10标准库、固定HPIPM/BLASFEO，Release O2/Wall/Wextra/Werror/禁fastmath/FMA。复用prediction_journal目标，不改旧格式；新增test/contact_owned_journal_offline传输/RLE核、converter、新编译target的同一owner_worker源码及CPJ收取器。共享worker仅显式编译宏选择emit，默认JSON保持；共享run仅添加显式packet_reader注入口，默认仍旧JSON且旧入口STOP。模型/LP/合并器与所有数学代码不改。

RUN=build/contact_lossless_owner_journal_20261024，CACHE=/var/tmp/aruco_lossless_owner_journal_20261024。源码盘余50MiB，新编译树/独立复制源在CACHE，实际原流及只读转换保存在CACHE/retained_evidence，RUN软链接索引；此目录是保留证据不是可清理缓存，不删除旧raw/失败/档案。冻结源码/ELF/metadata/输入/精确命令/运行库与SHA留RUN；部分失败同样保留。

从仓库根：
```bash
RUN=build/contact_lossless_owner_journal_20261024
CACHE=/var/tmp/aruco_lossless_owner_journal_20261024
HPIPM_PREFIX=$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados
export LD_LIBRARY_PATH=$HPIPM_PREFIX/lib:${LD_LIBRARY_PATH:-}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cmake -S src/aruco_precision_landing_cpp/test/contact_owned_journal_offline -B "$CACHE/development" -DHPIPM_PREFIX="$HPIPM_PREFIX" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$CACHE/development" -j2
ctest --test-dir "$CACHE/development" --output-on-failure
python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_owned_journal_offline -p 'test_*.py'
```

先单元与坏输入，再流式转换上一固定实际十二流（仅日志、零LP），保留wire/decoded完整压缩原始输出。native converter逐条decode并输出原canonical JSON；独立Python复用已有标准库CPJ reader再实现RLE恢复，所有类型/float bits与原逐条完全相同，全部251/初始化/失败/时钟均不掩码。核193实际wire<=3MiB。空复制源将test整树无缓存复制到CACHE/isolated/source/test并以相同命令独立构建/新旧测试；三包791采用原完整ROS/OSQP环境的等效隔离生产树，不起节点。

表示开发门通过后才冻结一次新表示实际251，保持旧十二owner/50/25ms及49+1ms发布门，原方向输入取白名单而非P/旧点/λ；同一读者在CPJ解包/RLE恢复后核旧完整P/物理行身份及真正发生的所有新支持证书/严格点。所有超时、startup/初始化/重捕获、审计对后续周期阻塞和完整parent存储退出均保留，任何失败STOP不调参重跑。同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS和结果索引，精确本地提交，不push，CSV/build/install/log/大档案不入提交。

实际前补充：193必要前沿和原200cell全部完成后即发布，不为空等占用提前量；未齐仍49ms截止发H0。完整发布编码/flush如超50ms仍失败，下一观测周期不改。这一分支在新实际之前冻结，旧三份及时的STOP试验没有改写或重跑。

最终验证需显式设置OWNER_JOURNAL_CONVERTER=$CACHE/development/convert_owner_journal、OWNER_JOURNAL_WORKER=$CACHE/development/journal_owner_worker、OWNER_JOURNAL_DIRECTIONS=$PWD/build/contact_owned_source_20261024/directions.json，再执行unittest。隔离树相应改为CACHE/isolated/build；不设时native三项会skip，不能用skip计入最终通过。最终13项还包含实际迟到夹具和仅闭名单掩码配对回归。旧owner16以新构建默认JSON worker和原方向输入执行，不运行原固定251。

实际已终态FAIL/STOP，当前run.py入口锁定，禁止据此重跑source。唯一历史命令/实际ELF/执行前源码在RUN/actual_command.json和frozen_execution；恢复/独立核验用reader.py和compare_actual.py，均只读。representation的converter也不调用Axis/LP，所有输入/原始wire/decoded保留。结果和准确SHA以VALIDATION/EVIDENCE_INDEX为准。
