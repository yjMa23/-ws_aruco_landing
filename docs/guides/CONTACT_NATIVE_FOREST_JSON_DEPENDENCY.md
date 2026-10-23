# 森林审计记录依赖

2026-10-19。仅新test-only森林审计/导出器使用已安装nlohmann-json3-dev 3.10.5-2（Ubuntu22.04），用于完整结构化证据，避免重复手写JSON序列化。CMake find_package(nlohmann_json 3.10.5 REQUIRED)，链接header-only nlohmann_json::nlohmann_json。缺失时apt安装nlohmann-json3-dev；不下载或改生产控制器依赖。核心Interval/Session公式保持，完整构建/JSON记录成本实测；冷重放记录/核版本。
