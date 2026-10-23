# 森林矩阵身份依赖

2026-10-19。完整原生A/b矩阵仅记录SHA256和实际被证书消费的行池，全部矩阵由原输入/源码可重建。采用现有系统OpenSSL的SHA256（libssl-dev，CMake OpenSSL::Crypto），不自写散列算法，不影响数学约束或求解器配置。缺失时Ubuntu22.04 apt安装libssl-dev；具体版本记录toolchain。矩阵SHA定义为原row-major A的binary64本机little-endian原字节紧接b原字节；本环境架构和浮点格式同时记录，异构平台须重建数值证据。
