# 正gap预留候选的合格相邻history保留

2026-10-12，编码前I/O/理论/验收。原cold模块归档SHA `4413458d73839060294d0be2dd332e98bdff1e78a726a6c2472901445eba3a61` 和root原48全部FAIL保持；仅known-synthetic ROS-free，不改默认关闭flag、中心xyz成本、seed公式、原20端点/最多4refine或任何门。

实际新五CP请求链N20/N19/N18合法，N17 cold raw4并安全恢复。N17原seed D各脚2.406–2.415mm，终端区间[D,10−D]mm非空，排除5mm上下gap冲突。N17实际previous与前N18最后validated u0逐值相同、sequence3→4、同T，满足原history门的关键条件；无条件reset先丢掉真实已验证donor，是相邻初始化能力丢失。

原I/O不增flag：use_cold_gap_reservation仍默认false；开启时每请求重算当前输入seed，但仅无合格history才cold。移除该分支无条件reset，由既有warm_eligible完整决定是否用相邻验证解shift/re-roll。原variant/epoch/physics/T/offset/provenance/contract/N相邻、seq/time相邻、actual previous与donor u0≤原动态1e-8门全部保持；门false则沿原cold，不新开history资格域，不接收外部或失败primal。warm初始化从当前actual x0/previous重新积分，与当前seed/原raw/KKT/dynamics/strictgap及完整outer39/42重新验收；失败仍清history。

先从已归档v1 core源码SHA构建新路径，冻结root实际20请求（5scene×N20..17）的state/actual previous/T/seq/完整source，并按每scene连续一个binder重现3Bound+N17 raw4。禁止替换为原第一tick状态。随后仅去无条件reset一行，在新空Release相同20输入连续实际测试、请求JSON逐字节一致、检查N17实际warm资格/真实candidate/完整覆盖及完整候选50ms。独立核对actual donor初值与当前状态重积分、lower/39/42/误差球/身份/时间；不调用tested solver/binary。原15/300及Full回归保持，原cold FAIL不重分类。最终root完整共同执行另验收，单N17修复不等于连续Tc或着陆。real_H=0、joint EMPTY、所有运行禁令和no stage/commit/push保持，GOAL ACTIVE。

构建复用原C++17/Eigen/GTest/Python/NumPy/acados pins及canonical库；source/build/raw新路径位于/var/tmp。新fixture通过显式FROZEN_CLOSED_CP_CASES读取已封存root病例并保存SHA；原variant500 SHA校验仍保留。无新依赖、无模型或控制架构改动。
