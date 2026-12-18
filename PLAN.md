# PV-LIO-PLUS 地图与观测模型集成计划

> 集成进度更新日期：2026-12-17。论文版本与来源见各自的记录。
> 本文记录本地代码状态、上游构建证据和未来集成门槛；不会把构建成功写成数据集精度复现。
> 历史名称清理已改写提交 ID；旧构建/测试记录保留实际运行时的原始 ID，对应新历史见[提交映射](doc/workspace/evidence/HISTORY_COMMIT_MAP_20261117.json)。

## 当前进度总览

截至本次核对，已有 **11 个地图 selector**。`acc3279` 交付该批地图与逐点时间输入适配，后续工作按各阶段的独立验收记录推进。

| 工作包 | 源码/设计状态 | 运行验收与剩余工作 |
| --- | --- | --- |
| 阶段 1–2：原有六后端、R-VoxelMap、hVox | 已接入，契约/观测与独立历史记录齐全 | 各自已有短/长回归；当前配置拆分后的默认值不自动继承旧回归效果。 |
| 阶段 3：i-Octree 原生地图 | 已接入并完成隔离数值检查 | 原实现已有短/长回归；拆分 adapter 的当前运行证据独立记录于阶段 4。 |
| 阶段 4：MapManager 拆分试点 | i-Octree 非拥有 adapter 已接入。已修正空云去畸变、LiDAR/IMU 同步与首点重复补偿 | 两次修复后均有完整 Avia 回归，每轮输出 899 帧。已确认 8 m 窗口的原生保留点集和次帧首回调失配原因。历史崩溃触发链及受控性能待查。 |
| 阶段 5：iG-LIO 地图变体 | `ig_lio_plane` 支持默认点面及可选 `ig_lio_gicp_irls` | GICP 合成与 30 秒、197.190 秒回放通过。已核验 3 帧逐配对残差和位姿信息谱。长窗差异成因、独立精度与噪声标定待验。 |
| 阶段 6：BIEVR / Hybrid | `bievr` 高度图变体已接入；Hybrid 等待输入 | BIEVR 完成原记录短窗、197.190 秒支持窗及第二条 X3 建图序列短窗。两档高度噪声尺度回放完整，标定与精度待验。Hybrid 等待真实逐点语义和类别策略。 |
| 阶段 7–8：LIO-GVM 与论文储备 | LIO-GVM 缺作者定制头；论文储备未进入实施 | 前置条件满足前不增加 selector。 |
| 阶段 9：观测/权重 | 四个共享点面后端已接入可选 IDW 源码，保留原有 GM 和 GenZ | IDW 编译和合成测试通过。四后端各完成默认与 IDW 短窗对照，支持长窗与精度待验。 |
| 12 月地图候选 | 已按固定源码核对 MultiMap 锚点可见性、Pelorus 分层容量与面片筛选 | 两个地图均待上游行为测试，尚未增加 selector。 |

第一类剩余重点是定位 i-Octree 的 Avia 历史崩溃触发链，使用参考几何标定 BIEVR 高度噪声，以及复查 GICP 长窗差异成因与独立精度。Hybrid、LIO-GVM 分别受语义输入和作者源码完整性约束。第二类的自适应关联另行实施。

11 月 17 日的 i-Octree adapter 30 秒回归与 BIEVR、iG-LIO 点面变体 197.190 秒 IMU 支持窗回归保留各自的输入、源码和二进制身份。 [地图专项与长窗验收](doc/workspace/evidence/MAP_ACCEPTANCE_20261117.json)

11 月 30 日补做的局部窗口、GM、BIEVR 独立序列和 GenZ 验收分别记录所用二进制、配置与检查结果。测试数据入口、标定和用法在本机 `~/src/lio_map_ws/AGENTS.md`。 [本轮验收](doc/workspace/evidence/INTEGRATION_PROGRESS_20261130.json)

现有 11 个地图后端的集成按阶段完成，进入全量建图批测。Hybrid 和 LIO-GVM 的前置资料继续按各自条目跟踪。25 条建图序列与 17 组现有兼容配置组成 425 个任务，分话题支持窗合计约 33.06 小时的 1 倍速、单进程输入时长。每组只保留 `run.log`、降采样 `map.pcd`、`trajectory.txt`。归档样例验证了三个输出文件，导出的 TXT 与原轨迹逐字节一致。 [输入与导出准备](doc/workspace/evidence/MAPPING_BATCH_PREP_20261201.json)

12 月 1 日 17:06 按要求暂停批测。已落盘并复核 202/425 组，11 条序列已跑完全部 17 个配置。已启动回放均结束，排队未启动 ROS 的组列入剩余 223 组。完成项、待跑项及文件哈希已保存在本地检查点，自动续跑已关闭。 [阶段暂停记录](doc/workspace/evidence/MAPPING_BATCH_CHECKPOINT_20261201.json)

原始数据迁到 `/data` 后，按当前建图清单在 `/data/bag/` 重建 26 条 LiDAR/IMU bag，并加入现已定位的 SOLID 记录 01。26 条通过全袋预检。此前 202 组涉及的 12 条序列，各自原选窗内的两个话题按顺序规范化序列号后的消息哈希、计数、标定和传感器配置均一致。迁移清单共 442 组，其中 202 组具备复用条件，240 组需要回放。 [迁移与输入等价性记录](doc/workspace/evidence/MAPPING_DATA_RELOCATION_20261201.json)

12 月 2 日完成 26 条序列的 442 组建图批测。240 组新回放、202 组等价复用，完整审计通过。每组保留 `run.log`、0.2 m 体素质心地图和八列 `trajectory.txt`。全量评估中，VoxelMap 与 C3P-VoxelMap 默认配置均无观测拒绝或三倍轮速里程异常，两者的首姿对齐位置差 P95 跨序列中位数为 0.212 m。R-VoxelMap 默认配置有 11 条序列触发里程筛查，最长连续拒绝 2186 帧。评估用同序列轨迹和地图比较一致性，用轮速筛查失稳。本批没有独立真值轨迹。 [全量审计与评估索引](doc/workspace/evidence/MAPPING_BATCH_RESULTS_20261202.json)

已有的 20 条 bag 已完成全袋时间预检，按每条序列标定生成候选外参和回放窗。按 SOLID 点时标与过滤条件估算，有 7 条序列在起始处各有一帧的帧尾早于首样本，前期尾帧初筛发现的两条各有 4 帧帧尾晚于末样本。后续节点回放核对实际同步排空与输出。 [逐序列预检证据](doc/workspace/evidence/MAPPING_EXISTING_BAGS_PREFLIGHT_20261201.json)

另有 5 条 S3 bag 已转换并通过全袋预检。第 25 条序列按授权跳过载荷截断的 `4624.242820.pcd`，保留其余 2738 帧 LiDAR 和全部 55547 条 IMU，原始数据保留。相邻两帧的 699.900 ms 间隔包含原始已有的 599.897 ms 间隔。25 条序列组成 425 个预检候选任务，其中 17 个使用带缺帧说明的输入。 [首轮转换证据](doc/workspace/evidence/MAPPING_BAG_CONVERSION_20261201.json) · [跳帧、索引和预检证据](doc/workspace/evidence/MAPPING_SKIP_ONE_20261201.json)

25 条 bag 的两个话题时间索引均已与原始时间戳逐项核对，唯一排除项已在 S3 记录中注明。包含缺口的 20 秒 i-Octree 定向回放输出全部 181 个预期帧。缺口两侧帧尾与预检时间精确对应，末帧排空且正常退出。 [缺口回放证据](doc/workspace/evidence/MAPPING_SKIP_ONE_20261201.json)

节点正常退出时输出 `PV_LIO_INPUT_SUMMARY`，可用实收 LiDAR/IMU 回调计数和队列剩余帧核对选窗。S3 PointCloud2 与 Avia Livox 短窗均核对了实收数、旁路输入哈希、末帧排空及进程退出。S3 样例按 0.2 m 体素独立复算 12090 个质心，导出目录只有 `run.log`、`map.pcd`、`trajectory.txt`，轨迹与节点 TXT 逐字节一致。 [节点接收与导出样例](doc/workspace/evidence/INPUT_SUMMARY_REPLAY_20261201.json)

本轮从上次计划提交（北京时间 12 月 2 日 00:47）查到 12 月 8 日 10:08。按提交日期和 LiDAR/配准关键词检索 arXiv，获得 30 条记录；同期 cs.RO 分类获得 355 条（含交叉列类，两组有重叠）。另查作者项目及其修订与发布记录。IDW-LIO 于 12 月 2 日首发；DALIO 同日发布 v2，地图模块已单独公开；Pelorus 论文首发于 11 月 17 日，本轮补录，并记录本周的对应重查设置变更。同期谱阻尼与冻图工作改变状态更新和地图提交，超出当前两类适配范围。检索时，两组返回记录的最新首次提交日期均为 12 月 5 日，后续收录的论文仍可能落入该窗口。 [arXiv 时窗检索](https://export.arxiv.org/api/query?search_query=%28abs%3Alidar+OR+abs%3A%22laser+scanning%22+OR+abs%3A%22laser+odometry%22+OR+ti%3A%22point+cloud+registration%22%29+AND+submittedDate%3A%5B202612011647+TO+202612080208%5D&max_results=1000) · [DALIO 版本历史](https://arxiv.org/abs/2611.40511) · [Pelorus 配置变更](https://github.com/uos/pelorus/commit/8b4b5b03bc73db25d9657346498d734562b2c34f) · [谱阻尼与冻图论文](https://www.mdpi.com/2673-4117/7/12/700)

## 1. 项目演进与目标

PV-LIO 最早在 FAST-LIO2 源码框架中以概率体素地图 VoxelMap 替换 ikd-tree，并使用点与平面的不确定性形成滤波观测；工作区保留其作者基线于 `src/PV-LIO`（`494c27f6`，完整 SHA 见源码清单）。PV-LIO-PLUS 随后集成 VoxelMapPlus（VoxelMap++），再大幅重构、优化代码框架，继续加入更多地图及其对应匹配与残差路径。

集成分为两类，**优先第一类地图数据结构，再推进第二类观测与权重组件**。消息同步、IMU 传播、点级去畸变、状态定义、滤波主循环、输出和评测保持在 PV-LIO-PLUS。

| 类别 | 准入范围 | 选择与比较方式 |
| --- | --- | --- |
| 第一类：地图结构 | 新的或有实质改进的地图数据结构，以及依赖该结构的对应观测。 | 继续由 `mapping/map_type` 选择；保留结构创新及其维护规则，比较地图与观测的组合效果。 |
| 第二类：观测与权重 | 可独立抽取的残差、Jacobian、信息/协方差、鲁棒权重或轻量匹配门限；主要创新集中在这些模型。 | 新增独立 `observation/*` 选项，默认使用原后端观测与权重；按兼容表显式开启，不随地图选择器隐式启用。 |

第二类不引入另一套状态/滤波/求解器，也不依赖大幅改写采样、去畸变、语义前处理、后处理或后端优化。必要的局部几何统计与观测关联可纳入，但必须定义输入与代价。只移植组件时按组件或适配变体命名，不声称复现完整上游系统。第二类的候选、开关和验收见[观测与权重集成方案](doc/OBSERVATION_INTEGRATION_PLAN.md)。

进入第一类地图候选/集成排期的硬条件是：论文或作者实现明确提出了新的、或有实质改进的地图数据结构，并且该创新是贡献之一。只复用既有地图、仅改变残差/采样/查询算法或估计流程，不满足这一结构资格条件。资格判断及论文证据见[地图与观测范围审查](paper/notes/MAP_BACKEND_SCOPE_REVIEW.md)。候选移植必须保留支撑资格的结构创新；不能抽掉该结构，只留下通用点容器，再以原算法名义评估。例如 iG-LIO 的点面观测变体仍须保留增量充分统计和原生地图维护，GICP 可作为后续观测适配；Hybrid 的语义地图层级、BIEVR 的定向高度图、hVox 的预计算 surfel 也须保留。

严格统一点面残差、Jacobian、权重、门限、采样点集和地图预算，是可另行声明的地图表示/索引消融，不是所有候选进入主线的前置条件。完整外部 LIO 工程可作为独立端到端基线；不得在 `MapManager` 后隐藏第二套传播、状态、滤波、优化器或平滑器，并把它称作地图后端。

语义输入、地图引导采样和自适应扫描处理须单独声明输入、配置及实验档案，不能由地图 selector 静默改变公共流程。

## 2. 状态用语与当前证据

以下状态必须分别记录：

| 状态 | 含义 | 不能据此声称 |
| --- | --- | --- |
| **源码已收集** | 本地保存可追溯的作者源码快照；作者基线、当前本地提交与兼容性差异见 `doc/workspace/SOURCE_MANIFEST.json`。 | 上游完整、可构建或已接入本框架。 |
| **上游构建通过 / 阻塞** | 指定的完整包、组件或示例有实际构建退出码；范围与遗漏见 `doc/workspace/BUILD_REPORT.md`。 | 地图/残差已由 `MapManager` 使用，或数据集效果有效。 |
| **框架已集成** | 地图实现及对应观测分支进入 PV-LIO-PLUS selector 和估计循环；当前共有十一个 selector。BIEVR 与 iG-LIO 适配分支已有本轮同一份 SOLID 逐点时标数据（回归记录 01）上的三次完整输入回放；结果仅证明所列运行完整性，不证明精度或性能优越。 | 所有后端已有相同权重，或结果构成严格地图消融。 |
| **精度/运行复现** | 有逐次运行清单、输入和配置标识、完整输出及明确的数值检查。 | 不能由编译日志、符号检查、旧地图文件或论文作者结果替代。 |

### 当前验证基线

- 2026-11-14 的[构建报告](doc/workspace/BUILD_REPORT.md)记录 ROS1 共享工作区 14 个包编译退出 0、当时的上游包 CTest 21/21 通过、23 个 ELF 链接检查通过，且 PV-LIO-PLUS 单节点含六组地图实现符号。R-VoxelMap、iG-LIO 和 Hybrid-VoxelMap 的上游包包含在该共享构建中；完整构建范围见原报告。
- 同一份报告记录 BIEVR-LIO、Surfel-LIO、i-Octree 独立上游目标构建通过；LIO-GVM 因作者发布缺少定制头文件而以退出码 1 阻塞。
- 这份 2026-11-14 构建报告**没有运行 rosbag 回放**，没有评估轨迹或地图精度。回放证据另记于 2026-11-15 的结果文件；两类记录不能混为一谈。
- `9fa3111` 的 141 秒旧计时运行输入、轨迹覆盖完整，但 WallTime 回拨导致负时长；不能将其用作性能证据。六后端修复单调时钟后的 30 秒和 141 秒回归均已通过，详见阶段1结果记录。
- 2026-11-15 已修复 VoxelMap++ 外参 Jacobian 开关和点图查询半径契约，并完成两个合成 gtest 目标的实际构建与运行：CTest 2/2、共 11 个 GTest 条目。测试覆盖原有六后端生命周期、4.99/5/5.01 m 边界、两种 iVox 查询实现/有限格邻域、非法半径在清图前拒绝、OctVox 窗口拒绝，以及 12 列右扰动 Jacobian 在三组非单位姿态下的中心差分。精确覆盖与遗漏见[集成状态](doc/INTEGRATION_STATUS.md)。
- 阶段1代码 `f86ebd6` 修复单调计时后，六后端均完成同一 30 秒、0.5 米配置和 141 秒长序列回归；长回归逐后端记录 1414 LiDAR / 28595 IMU 输入、1402 轨迹/计时行、每帧非零约束和八列有限非负耗时。早先 `9fa3111` 的 141 秒序列虽有完整输入/轨迹，WallTime 回拨导致负耗时，不作计时证据。早先名为 coarse 的目录实际使用 0.1 米配置，事实保留在[阶段1结果](doc/workspace/evidence/STAGE1_RESULTS.json)，不与 0.5 米档案混淆。
- R-VoxelMap feature `af44fc0` 已以 `b820b08` 合入主线。隔离套件 CTest 4/4、23 个 GTest 条目通过；正向 ASan fixture 连续 30 次通过。一次全量 ASan 调用曾挂起并中止，后续重试通过、原因未知；ptrace 不兼容令泄漏检查关闭。主线 R 节点构建退出 0 并通过 `ldd -r`。30 秒和 141 秒完整输入回放通过；141 秒有 1414 个 LiDAR、28595 个 IMU、1402 帧输出且逐帧有非零有效约束，时长有限且非负。详见[R 结果](doc/workspace/evidence/R_VOXELMAP_RESULTS.json)；无真值精度或受控性能结论。
- hVox feature `997c00a` 已 cherry-pick 至主线 `c81f12f`。功能工作树构建、`ldd -r`、CTest 6/6（34 个 GTest 条目）、独立数学/源码核验及 30/141 秒完整输入回放通过。长回放含 1414 个 LiDAR、28595 个 IMU、1402 行；每帧有非零有效约束（243–2193），地图大小为 3341–112385，四元数单位范数误差小于 `7.0e-7`，时长列有限且非负。记录见[hVox 结果](doc/workspace/evidence/HVOX_RESULTS.json)。这是回归检查，不构成真值精度或受控性能结论；主线构建、链接、CTest 5/5（33 个 GTest 条目）及30秒完整回归通过。
- 2026-11-16 在 `master` 基线 `e666799` 接入 `ig_lio_plane`：当前代码保留 iG-LIO 增量体素充分统计与地图维护，并使用共享五点 float QR 标量点面观测；这是适配变体，不是作者 GICP。固定作者提交为 `2d79259e3aaa5bbb10d6b13234398760bbacf8f5`。原完整 checkout `src/ig_lio` 当前缺失；本包基于固定源文件安全重实现 native 地图，2026-11-14 对原完整 checkout 的 ROS1 共享构建记录仅作历史证据。Round 2 指定九个构建目标退出码 0，node `ldd -r` 通过，CTest 9/9（65 个 GTest 条目，ASan 未启用）及配置合成测试通过；**该 11-16 轮当时未回放**，所需记录输入在其清单中缺失。11-17 新的 SOLID 回归记录 01 运行验收见下方独立记录，不替代旧构建历史。完整记录见[iG-LIO 结果](doc/workspace/evidence/IG_LIO_RESULTS.json)及[源码清单](doc/workspace/SOURCE_MANIFEST.json)。

- 2026-11-16 第一类 `bievr` 与第二类 GM 首包：12 个指定构建目标、节点链接和 CTest 12/12（89 个 GTest、9 项配置测试）通过；130 文件哈希一致，**该首包当时未回放**。源版本、失败修复与验收边界仍见[原结果](doc/workspace/evidence/TWO_TRACK_RESULTS.json)；不要把其测试数替换成 11-17 新回归数字。
- 2026-11-17 当时以 `master` 原始基线 `3d4d0e3` 加 manifest 收录的改动验证；这些改动后续已交付于 `acc3279`。该轮 13 构建目标、`ldd -r`、CTest 13/13（105 GTest，ASan 关闭）通过；另有 12 项 Python 配置测试与 185 次 mapping 比较。新 SOLID 回归记录 01 的 BIEVR、iG-LIO、iG-LIO+GM 三次 fresh master 回放均完成输入监测、所选窗口自然耗尽和 287 行输出检查。具体输入身份、逐帧范围及限制见[本轮运行记录](doc/workspace/evidence/INTEGRATION_PROGRESS_20261117.json)。

## 3. 十一个已接入后端

下表中的“作者版本”来自本地源清单中的固定作者提交；如有本地兼容性提交，完整 SHA 和补丁均以 manifest 为准。集成地图位于 `include/map_manager/native/`。表中上游路径/提交属于固定来源记录，当前可用性以源码清单的 `current_snapshot` 和各本地 SOURCE 为准，不能假定完整作者工程仍存在或保持原快照。

| 后端 | 集成地图与观测 | 作者工程路径 / 作者版本 | 当前证据 |
| --- | --- | --- | --- |
| VoxelMap | `voxelmap`；概率体素平面及其点面不确定性观测 | `src/VoxelMap`，`c184a6c2` | selector/观测已集成；六组符号包含于 11-14 编译记录。 |
| VoxelMap++ | `voxelmap_plus`；平面合并及其原生平面参数观测 | `src/VoxelMapPlus_Public`，`fe73d5c2` | 同上。本地兼容性提交为 `d0cf184d`；`extrinsic_est_en_` 启用时现计算右扰动外参旋转/平移 Jacobian，关闭时外参列为零。`h=-float(dist)`、原生权重和面片门限未改。 |
| FAST-LIO2 / ikd-tree | `ikdtree`；增量点树及 PV 点面拟合观测 | `src/FAST_LIO`，`d30656a5`；ikd-Tree 子模块 `e2e3f4e9` | 同上。 |
| Faster-LIO / iVox | `ivox`；稀疏体素点图及 PV 点面拟合观测 | `src/faster_lio`，`ea0e0910` | 同上；本地兼容性提交 `1273553f`。 |
| C3P-VoxelMap | `c3p_voxelmap`；概率体素平面及原生不确定性观测 | `src/c3p_voxelmap`，`ab4a8020` | 同上；本地兼容性提交 `69f84b88`。 |
| Super-LIO / OctVox | `octvox`；八分体代表点、TopK 与固定信息量平面观测 | `src/Super-LIO`，`60b57aaa`（`ros1`） | 同上；本地兼容性提交 `9bd033b3`。 |
| R-VoxelMap | `r_voxelmap`；递归内部/子层概率平面及原生协方差观测 | `src/R-VoxelMap`，`50ffbbab` | selector 与观测在 `b820b08` 合入；隔离测试/回放通过，主线节点构建/动态链接通过，主线常规 CTest 3/3（22 GTest）通过。 |
| Surfel-LIO / hVox | `hvox`；L0/L1 双层地图、预计算 surfel 与 PKO 加权有符号平面观测 | `upstream/Surfel-LIO`，`73348c1e` | feature `997c00a` 已以 `c81f12f` 合入主线；功能工作树构建、测试和 30/141 秒回归通过；主线构建、链接、CTest 5/5（33 个 GTest 条目）及30秒完整回归通过。 |
| i-Octree | `i_octree`；结构保真的动态八叉树、RAII 连续叶块、数据 AABB 全树 kNN 及点面适配 | `upstream/i-Octree`，`5b640e05` | feature `5c27a79` 已以 `6876a8e` 合入主线；feature 隔离测试/数值复核和 30/141 秒回归通过；主线构建/链接、CTest 7/7（49 个 GTest，ASan 关闭）及 30 秒回归通过。 |
| iG-LIO / incremental VoxelMap | `ig_lio_plane` 保留每格增量充分统计和原生点保留规则。默认使用五点 float QR 点面观测，可选 `ig_lio_gicp_irls` 适配共享 IKFoM。 | 当前 checkout 缺少完整 `src/ig_lio`；基于固定源文件重实现，见 `include/map_manager/native/ig_lio/UPSTREAM_MANIFEST.json` 与 `SOURCE.md` | 默认点面及 GICP 均通过 SOLID 30 秒和 197.190 秒 IMU 支持窗的运行验收。观测差异及结果见阶段 5。 |
| BIEVR 高度图变体 | `bievr`；定向像素图及 bilinear 高度/Huber 信息 | 当前作者 `2306022e`，本地 `native/bievr` | 11-17 本轮 SOLID 回归记录 01 回放通过输入/输出完整性检查；11-16 build/synthetic 结果仍见[历史结果](doc/workspace/evidence/TWO_TRACK_RESULTS.json)。 |

共用滤波主循环不等于共用观测。VoxelMap++、点图适配层、C3P、OctVox 和 R-VoxelMap 的残差、Jacobian、信息量及门限按实际路径分别记录。`nearest_max_range` 对 ikd-tree/iVox 统一为米：ikd-tree 比较第五近邻平方距离与 `r²` 并接受边界，iVox 使用严格 `<r` 且仍受配置附近格域限制。旧 ikd-tree 设置 `v` 原来代表平方距离；要复现旧阈值，新半径应设 `sqrt(v)` 米。现有 iVox 数值不变。细节见[地图与观测范围审查](paper/notes/MAP_BACKEND_SCOPE_REVIEW.md)。

## 4. 待集成的合格地图候选

下列四个项目的地图数据结构满足当前准入条件，源码和输入条件见表。主路线评估结构创新及其对应观测，严格统一点面可作为单独消融。完整上游系统可在独立工作区作为端到端基线。地图适配须保留原结构创新。

| 方法 | 本地工程 / 固定作者版本 | 已有上游构建记录 | 计划范围与前置条件 |
| --- | --- | --- | --- |
| Hybrid-VoxelMap | `src/Hybrid-VoxelMap`，静态核验 HEAD `b57ce03e`；历史 `89ed71c2` | 历史共享构建；当前 checkout 有未提交修改，旧对象不可读取，未重新验证；不转用旧构建证据 | 当前地图为 UnionFind voxel/Gaussian 与合并 Plane 组合，不是八叉树。逐点语义源、同步、过滤/降采样投票及类别 3 object 处置尚待确认；先满足[输入契约](doc/HYBRID_INPUT_CONTRACT.md)，再评估 typed Plane/NDT 对应观测。无标签路径不得称完整 Hybrid。 |
| LIO-GVM | `upstream/lio_gvm` / `c80c968e` | 阻塞：构建退出码 1 | 保留 Gaussian 地图/观测设计；需作者补齐定制 Fast-VGICP、IKFoM 和地图头文件后，再验证完整信息模型与状态映射。不可用通用依赖冒充作者接口。 |
| [DALIO / MultiMap](paper/notes/DALIO.md#地图适配前的核对用例) | `upstream/MultiMap` / `159c9696` | 公开地图库已静态核对 | 按批量建图、增量写入分别核对根锚点可见性。验证分裂撤销、叶冻结、边界索引和写入 LRU。 |
| [Pelorus](paper/notes/Pelorus.md#三维-cpu-路径的核对用例) | `upstream/Pelorus` / `a80cadf5` | Rust CPU 路径已静态核对 | 验证四层容量、成熟度融合和淘汰。查询取首个覆盖投影的有效面片，配准再按距离筛选。 |

## 5. 结构资格通过、但本地作者源码尚未确认的论文储备

以下两项论文描述了新的地图结构，可保留为结构研究储备；本地收集记录尚未确认作者官方源码，因此不是当前可实施源码候选。完整论文内容与版本保持在 [paper/README.md](paper/README.md) 和 catalog。

| 方法 | 当前安排 | 继续条件 |
| --- | --- | --- |
| FR-LIO / RC-Vox | 结构合格的论文储备；本地未确认作者源码 | 跟踪两层地图、机器人中心滑动与邻域索引；若取得固定作者快照，再审查地图/观测可分离性。完整子帧/ESKS 属于估计器实验。 |
| SV-LIO | 结构合格的论文储备；本地未确认作者源码 | 跟踪语义引导子八叉体及叶平面概率结构；若取得可核验实现，再核验标签输入和对应观测。语义数据单列实验。 |

## 6. 集成顺序与每阶段完成条件

2026-11-17，BIEVR、iG-LIO 默认点面和 iG-LIO+GM 在 SOLID 回归记录 01 上完成首包短窗验收。BIEVR 和 iG-LIO 默认点面另完成 197.190 秒 IMU 支持窗，各输出 1959 帧。后续 GICP、GM 和 GenZ 的实现及验收分别见阶段 5、9。 [首包运行记录](doc/workspace/evidence/INTEGRATION_PROGRESS_20261117.json)

### 阶段 1：原有六个后端的契约与复现基线

**状态：完成（契约与输入完整性回归）。** VoxelMap++ 外参 Jacobian 与点图物理半径契约已修复；两个合成 gtest 目标已构建并通过 CTest 2/2（11 个 GTest 条目），其中六个生命周期用例覆盖原有六后端；该阶段 2026-11-15 的 `scripts/datasets.example.json` 只列出当时的原有九个 selector，是历史测试范围，不表示当前清单或当前回归覆盖。六后端均通过修复单调计时后的 30 秒、0.5 米回归（各 288 帧）及 141 秒长回归；长回归逐后端收到 1414 LiDAR / 28595 IMU，输出 1402 轨迹/计时行，每帧有非零约束，全部八个耗时列有限且非负。早先 `9fa3111` 的记录因 WallTime 回拨仍保留为非计时证据；早先 coarse 目录实际使用 0.1 米配置，勿与 0.5 米回归混淆。此阶段完成表示流程回归通过，不构成精度或受控性能结论。具体边界见[集成状态](doc/INTEGRATION_STATUS.md)和[阶段1结果](doc/workspace/evidence/STAGE1_RESULTS.json)。

- 逐后端记录坐标系、长度/距离/平方距离单位、协方差语义、地图 `size` 口径、当前帧自匹配、插入时机、搜索域、门限、窗口/淘汰和观测模型。
- 点图参数以米输入，并按 ikd-tree `r²`/含边界与 iVox 严格 `<r`/附近格域的原生约定查询；拒绝非正、非有限或平方后非有限/零的半径，配置检查必须先于已初始化地图的清理。
- 已有六后端合成测试包含生命周期、半径边界和外参 Jacobian 数值核验；修复后的六个 30 秒短 bag 完整性回归已通过。`scripts/run_backend_tests.py` 可按清单构造运行与归档，但每个结果须引用实际 run manifest、输入/配置身份和产物检查。
- 长序列完成条件：六个 selector 均有修复后单调时钟的逐次构建、运行/退出、轨迹、地图质量和非负耗时检查记录。此前 141 秒记录的输入/轨迹覆盖可留档，但负 WallTime 不能支持时延比较。

### 阶段 2：R-VoxelMap 与 hVox 已集成

- R-VoxelMap：selector 与对应原生概率观测已在 `b820b08` 集成，并保留内部/子层递归平面、剩余点链表下推/重建及 root LRU。隔离 CTest 4/4、23 个 GTest 用例、正向 ASan fixture 30 次及 30/141 秒完整输入检查通过；主线节点构建退出 0、`ldd -r` 通过，主线三个常规 CTest 目标 3/3（22 GTest）通过，主配置未启用 ASan。141 秒每帧有非零约束且单调时长有限非负。一次 ASan 全量运行曾挂起后中止，后续重试通过、原因未知；ptrace 限制下关闭泄漏检测。目前不宣称精度或受控性能结论。详见[R 结果](doc/workspace/evidence/R_VOXELMAP_RESULTS.json)。
- hVox：feature `997c00a` 已 cherry-pick 至主线 `c81f12f`，保留 `73348c1e` 的 L0/L1 双层地图、更新期预计算 surfel、原生移动盒与精确 L1 键查询。功能工作树构建与 `ldd -r`、CTest 6/6（34 个 GTest 条目）、数学核验和 30/141 秒完整输入回放通过。141 秒 1402 帧全部有有效约束、耗时有限非负；主线构建、链接、CTest 5/5（33 个 GTest 条目）及30秒完整回归通过。无独立真值或受控性能结论。详细数据见[hVox 结果](doc/workspace/evidence/HVOX_RESULTS.json)。

### 阶段 3：i-Octree 地图结构接入

**状态：完成（selector、隔离数值/测试及主线构建、常规测试和短回归均通过）。** Feature `5c27a79` 已以 `6876a8e` 合入主线。该适配保留动态八叉树、RAII 连续叶块与树上维护，同时使用实点 AABB、binary64 查询/距离和受控 RN/FTZ/DAZ 路径；这不是未修改上游的性能复现。隔离测试 CTest 9/9，包含 49 个独立常规用例及 11 个 sanitizer 重复执行，总计 60 次执行；正向 ASan/UBSan 检查通过，LeakSanitizer 未启用。独立数值审查通过，C1/C2 条件已关闭。feature 构建及 `ldd -r` 通过，30 秒和 141 秒完整输入回归通过。主线 `6876a8e` 节点构建与 `ldd -r`、常规 CTest 7/7（49 个 GTest 条目，ASan 关闭）及 30 秒完整输入回归通过。完整边界见[i-Octree 结果](doc/workspace/evidence/I_OCTREE_RESULTS.json)。

- 查询契约：全树 kNN 按声明的 binary64 度量搜索，第五近邻以 `<=R²` 接受；native radius API 使用严格 `<r²`。局部窗口通过树上保留闭盒内点，不重建整棵树；`size()`/`point_count()` 是存活点数，快照为 XYZ。其余结构、数值模式和异常保证见[集成状态](doc/INTEGRATION_STATUS.md)及[本地适配说明](include/map_manager/native/i_octree/SOURCE.md)。
- 回放完整性：feature 30 秒 301 LiDAR/6088 IMU 输入对应 288 行；141 秒 1414 LiDAR/28595 IMU 输入对应 1402 行，每帧均有非零约束（513–5620），所有八个计时列有限且非负。主线也通过 30 秒 301/6088 输入、288 行完整性检查。记录不是精度或受控性能结论。
- 完成条件：已取得主线构建/链接、常规 CTest 和短回放的可追溯记录；feature 长序列与隔离测试独立注明。不得把改造版描述成原封不动上游实现。

### 阶段 4：地图管理职责评估与 BIEVR 共同滤波设计

- i-Octree 主线验收后，先评估 `src/map_manager/map_manager.cpp` 中 `MapManager` 类及各后端职责的拆分，明确统一门面、后端状态、原生实现所有权和 ODR 边界；头文件整理只是辅助。[类职责评估及分阶段方案](doc/MAP_MANAGER_REFACTOR_PLAN.md)已完成；2026-11-16 在当前 `lio_map_ws` 实施首个 i-Octree 非拥有 adapter 试点，抽出公共类型/配置及点面拟合，保留门面的状态所有权和更新顺序，并补五项黑盒契约用例。11-16 该轮节点及七个测试目标增量构建、`ldd -r`、CTest 7/7（54 用例，ASan 关闭）通过，详见[本轮结果](doc/workspace/evidence/MAP_MANAGER_ADAPTER_RESULTS.json)；11-16 该轮当时未执行回放；后续当前节点的 i-Octree 30 秒专项回归已通过，见[专项记录](doc/workspace/evidence/MAP_ACCEPTANCE_20261117.json)。其余原生头的 ODR、静态状态和受控性能待验。
- BIEVR 的初始设计形成于 2026-11-15；首版已按当前作者快照 `2306022e` 实施定向高度图和公共 IKFoM bilinear 观测。历史草稿、当前差异和限制见[设计与实施记录](doc/BIEVR_IKFOM_PORT.md)；不把该适配称为作者 LM/Ceres 系统复现。
- 当前已完成职责拆分评估、BIEVR 源契约/数学审查、首包接入及合成 oracle；11-17 SOLID 回归记录 01 短回归通过。197.190 秒支持窗回归也已通过；高度噪声标定、退化效果、更多独立序列和采样扩展仍待验，不把初始设计稿的旧前置列表当作当前实施状态。i-Octree adapter 的当前节点专项短回归现已独立通过；拆分前后数值等价与性能不由该运行完整性检查替代。
- 11 月 30 日用同一节点、30 秒记录窗和标定检查 i-Octree 局部窗口。关闭窗口时轨迹和 PCD 与同节点历史记录逐字节相同。8 m 和 20 m 窗口裁剪后产生明显轨迹差异，30 m 的保存位姿一致。 [局部窗口试验](doc/workspace/evidence/INTEGRATION_PROGRESS_20261130.json)
- 对 `d11834a` 和 `480d8a6` 隔离构建，使用同一原生 Avia 输入。空帧前缀两侧各完成两轮，701 帧完整里程计在序列号归零后逐帧字节一致。完整 10 秒窗只有一对成功结果可比，899 帧同样一致。拆分前另两轮在 `bounds_distance` 收到 SIGSEGV，需继续定位坏指针来源。 [历史 A/B 与失败日志索引](doc/workspace/evidence/I_OCTREE_ADAPTER_AB_20261130.json)
- 空扫描去畸变跳过空数组并继续传播 IMU。同步器丢弃无可用 IMU 的 LiDAR 帧，LiDAR 回跳时清除挂起帧和两条队列。修复后 Avia 完整窗三轮均独立完成，每轮 899 条完整里程计和累计 PCD 与成功基线逐字节一致。修复前主线另一次 SIGSEGV 位于 `knn_search`，触发链仍待定位。 [传感器链路回归](doc/workspace/evidence/SENSOR_CHAIN_FIX_20261130.json)
- 实际抓取 8 m 窗口首帧的原生地图，与闭方盒裁剪结果逐点一致。两组离线共用次帧的点和同一校正后位姿，5 m 内能找到五近邻的查询从 1237 降至 672。 [窗口保留与查询复算](doc/workspace/evidence/I_OCTREE_WINDOW_PROBE_20261130.json)
- 12 月 1 日采集次帧的生产查询。首回调 1237 个世界系查询坐标逐项一致，8 m 窗口使 565 个有效匹配因第五近邻超出 5 m 被拒，另有 117 个匹配换邻点后仍通过。固定关闭窗口时，开关诊断的两帧轨迹及累计 PCD 逐字节相同。 [诊断配置与结果](doc/MAP_MANAGER_REFACTOR_PLAN.md#i-octree-原生查询诊断) · [原生查询证据](doc/workspace/evidence/I_OCTREE_QUERY_TRACE_20261201.json)
- 继续修复逆序遍历的首点重复去畸变。合成测试用点时刻与 IMU 段确定唯一补偿角，修复后由 −0.5625 rad 恢复为 −0.25 rad。Avia 两轮各 899 帧，修复后二者完整位姿及累计 PCD 一致。相对上一版，Avia 估计位置最大差为 0.439 m，SOLID GICP 30 秒窗最大差为 0.031 m。 [首点去畸变证据](doc/workspace/evidence/DESKEW_FIRST_POINT_20261130.json)

### 阶段 5：iG-LIO 点面地图与可选 GICP 观测

- `ig_lio_plane` 保留每格 `N, S=Σp, Q=Σppᵀ` 充分统计和原生点保留规则，使用共享五点 float QR 点面观测。11 月 17 日完成 SOLID 记录的默认与 GM 短窗，以及默认权重 197.190 秒支持窗。11 月 30 日完成同窗口的 GM 长窗对照，输出 1959 帧。相对默认权重，轨迹位置差在录制起点后约 90.66 秒首次超过 10 m，末端为 27.14 m，两个运行均无观测拒绝。该差值是估计结果间的差异，精度需独立真值。 [历史构建](doc/workspace/evidence/IG_LIO_RESULTS.json) · [11 月 17 日短窗](doc/workspace/evidence/INTEGRATION_PROGRESS_20261117.json) · [11 月 30 日长窗](doc/workspace/evidence/INTEGRATION_PROGRESS_20261130.json)
- 同节点、同长窗补测 GM `c=0.3 m`，1959 帧完整输出。相对默认权重，末端位置差为 4.44 m，逐帧位置差 RMS 为 14.74 m、峰值为 43.20 m。`c=0.1 m` 的对应 RMS 和峰值为 14.10 m、27.25 m。因此本次序列要结合全程差异和末端差异判断尺度敏感性，精度及逐配对成因仍待检查。 [GM 尺度对照](doc/workspace/evidence/IG_LIO_GM_SCALE_20261130.json)
- `observation/model=ig_lio_gicp_irls` 在点面预热 20 帧后切换到三维观测，复用同一地图和 IKFoM。白化保留相关信息及梯度，Huber IRLS 在大残差区保留径向曲率。作者 `CauchyLossFunction` 实际计算 Huber，并在 Hessian 中使用 `rho[2]`。源侧支持数、候选格序及 Jacobian 见 [GICP 设计](doc/IG_LIO_GICP_DESIGN.md)。
- GICP 合成测试覆盖原生格序、两侧退化、非对角协方差白化、真实 `boxplus` Jacobian、第四次迭代门限和 7/8 对应的保护边界。节点、四个 C++ 测试目标以及 CTest 5/5 通过。同一 30 秒窗口两组各输出 287 帧，前 20 帧保存位姿完全一致。GICP 激活的 267 帧有 237–954 对，零观测拒绝。 [短窗验收](doc/workspace/evidence/IG_LIO_GICP_ACCEPTANCE_20261130.json)
- 同一节点继续对照 197.190 秒 IMU 支持窗。输入为 1971 LiDAR、39835 IMU，两组各输出 1959 帧并正常退出。GICP 激活的 1939 帧有 153–1184 对，零观测拒绝。默认点面的轨迹和 PCD 与历史结果逐字节一致。两组同时间戳位置差 RMS 为 10.92 m、峰值为 18.65 m、末端为 18.48 m。独立真值和受控性能待验。 [长窗验收](doc/workspace/evidence/IG_LIO_GICP_ACCEPTANCE_20261130.json)
- 离线复核找到位置差首次超过 0.1 m 的第 190 帧，以及首次连续三帧超过 0.1 m 的第 249–251 帧。已按 LiDAR 帧尾为持续变化、最少对应数和最大位置差三个位置划定逐配对采集窗。旧归档的逐帧汇总用于定位采集范围。 [GICP 时序复核](doc/workspace/evidence/IG_LIO_GICP_TIMING_AUDIT_20261130.json)
- 12 月 1 日用同一节点比较逐配对诊断关闭和开启。30 秒窗口均正常退出并落盘 287 帧，轨迹和累计点云逐字节一致。第 248–250 帧记录 15 次回调、4110 对，固定外参的位姿信息子块数值秩均为 6。 [配置与复算](doc/IG_LIO_GICP_DESIGN.md#逐配对采集) · [运行证据](doc/workspace/evidence/OBSERVATION_UPDATE_20261201.json)
- 复用 `0dba2bb` 对应节点做三组 197.190 秒长窗，各排空 1959 帧且观测拒绝为零。两组 GICP 分别记录历史低配对数窗和历史峰值窗，保存轨迹及累计点云一致。当前 GICP 与默认点面的同时间戳位置差 RMS 为 18.239 m，峰值为 32.732 m，末端为 30.722 m。峰值位于第 1729 帧，当前最少对应位于第 974 帧，两处都已重新计算帧尾采集范围。 [定向长窗证据](doc/workspace/evidence/GICP_EXTENDED_WINDOWS_20261201.json)
- 完成条件：点面地图更新、容量淘汰和查询通过 oracle；另行完成 GICP 数学设计与状态映射审查，合成退化/奇异协方差/Jacobian 测试通过，再做短序列；原生适配与白化近似分开记录。

### 阶段 6：BIEVR 短回归与支持长窗通过；Hybrid 等待语义输入

- 11-17 SOLID 回归记录 01 短回归已完成：数据 SHA-256 为 `0e01bca27ae119dc9f04bf736b55dc2f5fbb500389fc944102f07f6d7816e694`，record 时间范围 `[12614334000000,12644334000000] ns`，输入 299 LiDAR / 6056 IMU。配置 `config/solid_point_time.yaml` 保留 SOLID 逐点绝对 timestamp；BIEVR、iG-LIO、iG-LIO+GM 三个 fresh master 运行均自然读至 EOF 并排空末帧，各输出 287 行。完整逐帧和哈希核对见[本轮运行记录](doc/workspace/evidence/INTEGRATION_PROGRESS_20261117.json)。
- Hybrid：当前静态审查显示作者地图是原 voxel Gaussian 与 UnionFind 合并 Plane 的组合；逐点标签源和处理策略未定，且语义 bridge topic 当前未被 mapper 消费。先按[Hybrid 输入契约](doc/HYBRID_INPUT_CONTRACT.md)确认标签、帧/点对应、unknown/object 策略及过滤/降采样投票，再做带类型的 Plane/NDT 匹配和各自观测；缺标签的 Gaussian-only 路径独立命名，不计为完整 Hybrid。语义推理开销与地图/残差实验分别报告。
- BIEVR：`bievr` 源码已接入，保留定向图像、融合/重投影与 LRU，使用公共完整去畸变云写图、公共降采样点注册；独立高度残差和 Huber 信息接共享滤波。11-17 SOLID 回归记录 01 回放通过，本轮另通过 197.190 秒支持窗回归。其他验收项仍待：更多独立序列、噪声标定、GUI/设备、ATE、受控性能与地图引导采样。11-16 构建/合成历史记录见[TWO_TRACK_RESULTS](doc/workspace/evidence/TWO_TRACK_RESULTS.json)，其当时未回放。
- 11 月 30 日从数据说明选取一条独立 X3 建图序列，并用该序列的 `info.yaml` 生成 LiDAR → IMU 外参。相同的 30.009 秒窗口比较高度噪声标准差 0.10 m、0.05 m，均消费 300 帧 LiDAR 与 7224 条 IMU 并输出 289 帧，观测拒绝为零。尺度减半使同一残差的观测信息增至四倍。该试验用于检验运行完整性及尺度敏感性，噪声标定、真值精度和设备/GUI 待验。 [运行证据](doc/workspace/evidence/INTEGRATION_PROGRESS_20261130.json)
- 完成条件：所需输入可追溯、结构创新保留、残差和失效语义有合成测试、公共估计循环中没有隐藏求解器、每种采样/语义设置有清楚的 run manifest 与消融标签。

### 阶段 7：LIO-GVM 源码恢复后再设计 Gaussian 观测

2026-11-17 已只读重查[作者 main](https://github.com/Ji1Xingyu/lio_gvm/tree/c80c968ed7ffe61af0a02a1b3c72fe03149c5c3e)和未截断的递归文件树，仍为 `c80c968e`，没有 `include/` 或定制 `fast_vgicp.hpp`；没有改动本地上游 checkout。复核见[源码缺口记录](doc/workspace/evidence/LIO_GVM_SOURCE_RECHECK_20261117.json)。

2026-11-30 再次查询作者 `main`，提交和 32 项递归树与上轮一致。远端仅公布 `main`，未公布 tag 或 GitHub Release。在 `main` 可达的 20 个提交中，逐个检查 Fast-VGICP、IKFoM 封装和 ikd-Tree 的关键头路径，均缺失。作者源码完整性仍是阶段 7 的实施前置条件。 [作者提交历史](https://github.com/Ji1Xingyu/lio_gvm/commits/main) · [源码缺口复核](doc/workspace/evidence/LIO_GVM_SOURCE_HISTORY_20261130.json)

2026-12-01 通过 GitHub 接口复核 `main`，仍指向 `c80c968e`。 [作者当前提交](https://github.com/Ji1Xingyu/lio_gvm/commit/c80c968ed7ffe61af0a02a1b3c72fe03149c5c3e)

- 先要求作者发布树包含编译所需的 Fast-VGICP、IKFoM 和地图定义；核对新提交与缺失接口的完整性，固定作者版本。
- 之后才设计 Gaussian 匹配、残差、Jacobian、协方差/信息和退化处理；不得先将其降成点面残差以绕过源码缺口。
- 完成条件：完整作者树可独立构建，观测模型有独立类型/接口与合成 oracle，再进入共享框架短回放。

### 阶段 8：FR-LIO 与 SV-LIO 论文储备跟踪

- 当前仅作为合格结构论文储备，不进入可实施候选排期。若后续获得固定作者源码，再核验地图结构实现、输入条件和地图/观测边界。
- 完成条件：取得作者快照并通过结构资格与可分离性审查后，由计划变更另行准入；论文和现存历史材料本身不触发排期。

### 阶段 9：第二类观测与权重组件

- 第一包已接入：默认关闭的 `observation/weight_model=geman_mcclure` 与米制固定尺度；仅四个已核准的共享点面分支可用，默认保留原后端路径。
- 第二包已接入 `observation/model=genz_hybrid`。用 ikdtree 原生 KNN、邻域 PCA 和分类型对应构建点面 1 行、点点 3 行，通过公共 12 列右扰动映射和 IKFoM 更新。启动时限定 `ikdtree` 与 `weight_model=backend_default`，由混合观测单独计算信息。 [GenZ 适配设计](doc/GENZ_HYBRID_DESIGN.md)
- 使用 `c16f538` 的同一节点完成 GenZ 与默认观测的 197.190 秒 SOLID 对照。两组各排空 1959 帧，GenZ 每帧 334–2892 个有效点，观测拒绝为零。估计轨迹位置差 RMS 1.432 m，峰值 2.636 m，末端 2.100 m。该轮先于首点重复补偿修复。 [GenZ 长窗验收](doc/workspace/evidence/GENZ_LONG_ACCEPTANCE_20261130.json)
- 用包含首点修复的 `8953800` 源码对应节点复跑，两组仍各排空 1959 帧，估计位置差的 RMS、峰值和末端分别为 2.205、4.107、2.981 m。旧默认组第 669 帧末次观测为零却标为收敛，这次同帧有 1231 个有效点。源代码确认了滤波迭代结束和 ikd-tree 重建状态判定的缺陷，旧日志中的实际并发时序待复现。 [当前节点回放与零匹配复核](doc/workspace/evidence/GENZ_MAINLINE_REPLAY_20261130.json)
- 修复共享稠密更新的少行计算和无后验写图，以及默认 ikd-tree 用计数拦截查询的问题。以 `validnum()=-1` 做适配层注入回归，旧判断漏掉平面配对并误插候选，新版找到配对并挡住候选。定向 CTest 4/4 共 49 个用例通过。真实异步重建的因果仍以运行时证据为准。 [编译、注入与回放记录](doc/workspace/evidence/OBSERVATION_UPDATE_20261201.json)
- 新版默认 ikd-tree 回放同一 197.190 秒窗口，排空 1959 帧并正常退出，观测拒绝为零。第 669 帧由上一版复跑的 1231 个有效点变为 1235 个。两版同时间戳估计位置差 RMS 1.403 m、峰值 2.553 m、末端 2.443 m。 [长窗对照记录](doc/workspace/evidence/OBSERVATION_UPDATE_20261201.json)
- 12 月 17 日接入默认关闭的 `observation/weight_model=idw`。只使用本轮点面行，按世界系法向方位重分配基础逆方差。合成用例和同窗对照分别检查权重、水平信息谱及滤波输出。[公式与适用范围](doc/OBSERVATION_INTEGRATION_PLAN.md#idw-方向逆密度权重)
- 独立 NumPy 复算覆盖 179 种偶数分箱和历史 i-Octree 的 9 次回调。记录 01 原始输入与历史短窗、支持长窗的分话题有序哈希、末帧时间均匹配。[离线复核](doc/workspace/evidence/IDW_REVIEW_20261217.json)
- 12 月 17 日节点构建与动态链接检查通过，CTest 15/15，含 147 个 C++ 用例和 17 项离线配置测试。四个点面后端的默认与 IDW 组合，加上 GM、GenZ 和 GICP 对照，共 11 组。每组实收 299 帧点云及 6056 条 IMU，输出 287 帧，观测拒绝为零，末帧排空并正常退出。四组 IDW 每帧均有非单位权重，六位小数 CSV 中的权重和均等于有效行数。[构建与短窗验收](doc/workspace/evidence/IDW_ACCEPTANCE_20261217.json)
- 未来的自适应匹配门限独立开关、独立统计状态和重置条件，不由权重选项隐式改变搜索。
- 已覆盖兼容组合、真实 `boxplus` 逐列 Jacobian、二次型与信息块、退化边界、失败回滚与写图抑制、启动配置归档和固定输入回归。分类对应统计与独立精度仍待验证。 [合成与短窗验收](doc/workspace/evidence/INTEGRATION_PROGRESS_20261130.json)

## 7. 共同契约与验证要求

每个后端的当前存储/查询/观测、`size`、窗口和未匹配返回口径见[集成状态](doc/INTEGRATION_STATUS.md)。逐帧契约仍须明确：协方差描述哪个变量、当前帧如何避免自匹配、地图何时更新、门限是什么以及失败时如何处理；native `non_match` 并非统一的逐点失败列表。

| 文件 | 职责 |
| --- | --- |
| `include/map_manager/map_manager.h`、`src/map_manager/map_manager.cpp` | 地图生命周期、初始化、搜索、更新、快照、局部窗口及大小语义。 |
| `src/mapping.cpp`、`src/mapping_backend.cpp` | 分派观测、由匹配构造观测行，并在本轮行集上计算可选权重。 |
| `include/map_manager/map_types.h` 中的 `MapType`、`src/config.cpp` 与 `config/*.yaml` | 已有地图选择及参数解析。 |
| [sensor_input.cpp](src/sensor_input.cpp) | 注册传感器回调、缓存点云和 IMU、按帧尾同步并统计实收。 |
| [mapping_output.cpp](src/mapping_output.cpp)、[map_types.cpp](src/map_manager/map_types.cpp) | 发布位姿、路径和点云，按后端规范名称保存轨迹和 PCD。 |
| `scripts/run_backend_tests.py` | 输入清单驱动的构建、运行与结果归档；运行结论仍须指向实际记录。 |

十一个地图 selector 的默认观测包含十个点面/概率平面分支和一个 BIEVR 高度分支。BIEVR 使用 `HeightSample`，GenZ 使用 `GenzMatch`，iG-LIO GICP 使用独立的 `IgGicpMatch`，对应的三维相关信息经白化进入公共滤波。

观测可为点面、点点、GICP、Gaussian 或高度图。接口必须保留其残差维度、Jacobian 与完整信息含义；不能把不兼容类型硬塞入 `PlaneMatch`，也不能丢掉相关协方差后称数学等价。主路线中，各后端无需得到相同 `h/H/R`；仅严格统一观测消融检查跨地图等价。

验证分四层：

1. **地图 oracle**：按各自声明搜索域，与小规模暴力结果核对查询、插入、删除、淘汰、快照和空输入。
2. **观测 oracle**：固定匹配与状态，用正确流形扰动有限差分核对残差和 Jacobian；检查信息矩阵有限、对称、正定或按设计处理退化。
3. **运行证据**：记录源码/本地提交、配置、数据身份、输入预处理、采样、语义、门限、地图预算、命令、退出码、逐帧统计、轨迹和地图质量门。
4. **解释范围**：共同框架组合、严格消融、完整 native-stack 基线分开归档；报告中注明成功定义、缺帧、实际有效支持、时间/内存与指标限制。编译通过或一次回放都不单独证明精度提高。

## 8. 发布与收尾

- 新 selector 只有在来源与本地差异记录、地图/观测契约、合成测试、短回放和长序列基线均有可追溯证据后，才从“待集成”改为“已验证接入”；“已集成”与“精度复现”仍分开标记。
- 更新中英文 README、`SOURCE_MANIFEST.json` 的 source scope、论文索引和各笔记；只写本地实际检查过的来源/提交。`catalog.json` 的论文版本、页数和 SHA-256 与集成范围说明分开维护。
- 保留 `THIRD_PARTY_NOTICES.md` 和各上游许可。来源、许可或作者版本有不确定项时，先注明边界再分发。
- 完整系统基线放入隔离运行/构建记录；不得把运行完整上游节点的结果误记为该系统地图已适配到 PV-LIO-PLUS。
