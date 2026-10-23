# 原193联合预测负结果复现

先读对应理论/BUILD/VALIDATION和EVIDENCE_INDEX。原RUN与协议均不覆盖；所有命令使用新目录。仅离线测试，不启动ROS、SITL、在线接管或实机，不stage/commit/push。

依赖为Ubuntu22.04、GCC11.4/C++17、CMake3.22.1、GTest1.11、nlohmann_json3.10.5、Python3.10.12、numpy1.21.5、scipy1.8.0、mpmath1.3.0。前三个系统开发包可用`sudo apt-get install build-essential cmake libgtest-dev nlohmann-json3-dev python3-numpy python3-scipy python3-mpmath`安装；本次使用已有版本，没有安装或升级。HPIPM/BLASFEO为归档中的原private vendor，不用全局ACADOS_ROOT代替。精确环境/构建命令见原及冷RUN的command/log。

上面的系统安装命令不保证mpmath精确版本；若发行版版本不同，在带`--system-site-packages`的新Python3.10虚拟环境用`python3 -m pip install mpmath==1.3.0`并激活后执行，先核numpy/scipy/mpmath实际版本，不能升级数值依赖后冒称同版本重放。

包名、实际位置和SHA以索引及`delivery_archive_identity.json`为准。因HOME空间不足，归档实际文件保存在有余量的磁盘，RUN内链接只是入口；移交须复制链接指向的归档实体。包本身含原194输入与全部依赖，不再依赖外部旧raw或缓存。先用交付的恢复器逐成员实际写出、fsync、重读SHA及mode：

```sh
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
run="$PWD/build/contact_bernstein_development_probe_20261019"
python3 "$run/restore_delivery.py" \
  --archive "$run/delivery_bundle.tar.xz" --sha256 '<索引中的archive_sha256>' \
  --destination /tmp/contact_probe_restored_new \
  --receipt /tmp/contact_probe_restored_new.receipt.json
```

正常恢复exit0，目标必须不存在；错误SHA/成员/hash/mode必须拒绝，不删除失败目录。保存的原所有缺陷与人为负例仍为相应版本的失败证据。

包内含原RUN和已完成的cold RUN，不能直接覆盖后者。新冷重放只需从恢复树复制必要文件到新根；下面明确排除旧cold产物，输入/原RUN/源码/vendor仍来自恢复包：

```sh
python3 -c 'from pathlib import Path; import shutil; a=Path("/tmp/contact_probe_restored_new"); b=Path("/tmp/contact_probe_replay_new"); assert not b.exists(); shutil.copytree(a,b,ignore=shutil.ignore_patterns("contact_bernstein_probe_cold_20261019"))'
python3 /tmp/contact_probe_replay_new/build/contact_bernstein_development_probe_20261019/cold_replay.py \
  --root /tmp/contact_probe_replay_new
```

冷helper的CMake临时目录强制在`/tmp`，独立编译、15+18 C++、9+3+3 Python、三阶段构造和实际原生执行、600cell独立数学与后置1203行GT依次执行；记录新binary SHA和每步命令/退出码。预期exit0、`cold_replay_report.pass_replay=true`，且窗口改善仍false、延迟后剩余0、H_s=0。它复现完整本诊断，不会获得完整source/窗口/controller或接触资格。native比较只排除真实kernel_only_s/geometry_only_s，物理时钟与所有证书不屏蔽。

对保留raw只重验数学，可在恢复树运行：

```sh
cd /tmp/contact_probe_restored_new
python3 src/aruco_precision_landing_cpp/test/contact_bernstein_probe_offline/verify_probe_math.py \
  --run build/contact_bernstein_development_probe_20261019 \
  --output /tmp/contact_probe_reverified_new.json
```

不要再次运行封存脚本覆盖主包；新增结果使用新RUN。当前原始协议/源码freeze记录可能含原机器绝对位置，实际算法按新root定位相对输入；所有构建路径由helper写入新的实际命令。上游/源/控制/plant/全仓最终验收仍按NEXT执行，不能将本模块的核耗时当完整周期时限。

主包封存之后的实际恢复收据、文档复现的第二套完整冷raw/实际秒数、最终文档快照和下一任务原始194输入审计，另存RUN的delivery_metadata_supplement.tar.xz。移交须同时保留主包、该补充包和根最新索引；补充包SHA/成员及实际恢复凭证见metadata_archive_identity.json、metadata_actual_restore.json。用相同restore_delivery.py和该补充包SHA恢复到另一个不存在的目录，即可逐成员核验；不要直接覆盖主包恢复树。post_restore_verification下的cold目录保留第二次文档复现原始数据，主包仍独立包含完成本诊断所需的全部代码/输入/原始及第一套冷数据。
