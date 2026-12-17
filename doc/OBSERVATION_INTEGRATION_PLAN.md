# 第二类：观测与权重组件集成方案

2026-11-30，GM 在四个支持的后端均有固定 30 秒输入对照，`ig_lio_plane` 另完成 197.190 秒 IMU 支持窗的 GM 回放。`ikdtree` 的 GenZ 与默认观测在同一 197.190 秒窗口各完整输出 1959 帧。 [集成计划](../PLAN.md) · [短窗验收](workspace/evidence/INTEGRATION_PROGRESS_20261130.json) · [GenZ 长窗验收](workspace/evidence/GENZ_LONG_ACCEPTANCE_20261130.json)

## 准入与边界

第二类不要求创新地图数据结构；要求核心改进位于观测残差、Jacobian、协方差/信息、鲁棒权重或轻量关联门限，能够在共同状态与 IKFoM 更新内独立实现。保留现有同步、IMU 传播、去畸变、点云采样和输出；不导入上游 ICP 求解器、另一套滤波、平滑窗口或后端优化。局部几何统计属于关联输入，须说明点集、坐标、单位与搜索域。

| 候选组件 | 拟纳入范围 | 实施状态与条件 |
| --- | --- | --- |
| KISS-ICP 启发的 Geman–McClure 权重 | 对已有标量点面残差进行固定尺度鲁棒加权；仅移植权重思想，明确为点面组件变体。 | 已接入。为四个共享点面后端提供默认关闭的选项；不改变已有匹配门限。完整 KISS-ICP 的点点关联和自适应尺度另作后续设计。 |
| GenZ-ICP 混合观测 | 局部几何分类、点面/点点残差、按匹配点类别计数的混合信息，映射至公共 12 列右扰动。 | 已接入独立对应类型与 `ikdtree` 原生 KNN 邻域，沿用 PV-LIO-PLUS 采样与滤波。 [适配设计](GENZ_HYBRID_DESIGN.md) |
| [IDW-LIO 方向逆密度权重](../paper/notes/IDW-LIO.md) | 同一次线性化的有效点面行共用方位直方图，平均权重为 1。 | 四个共享点面后端均已通过默认与 IDW 同窗回放。[构建和短窗验收](workspace/evidence/IDW_ACCEPTANCE_20261217.json) |

来源：[KISS-ICP 作者论文](https://arxiv.org/abs/2209.15397)、[固定权重源码](https://github.com/PRBonn/kiss-icp/blob/1ffa7d7512f10bfc8b1185095011fa31184019e3/cpp/kiss_icp/core/Registration.cpp)、[GenZ-ICP 作者论文](https://arxiv.org/abs/2411.06766)、[作者源码](https://github.com/cocel-postech/genz-icp)。固定 GenZ checkout 的核心目录干净，仅 `ros/CMakeLists.txt` 有本地改动；固定提交与脏文件不构成已移植或可沿用旧构建结果的证明。作者参数 `k=σ/3` 的长度单位与被加项 `r^2` 的平方长度不一致，本地实现不沿用该尺度写法。

## 选项与兼容关系

| 选项 | 设计值 | 首包支持与默认 |
| --- | --- | --- |
| `mapping/map_type` | 现有地图名称，以及将来新增的结构后端 | 第一类选择器；不因第二类选项改变。 |
| `observation/weight_model` | `backend_default`、`geman_mcclure`、`idw` 三选一 | 默认 `backend_default`。GM 和 IDW 只允许 `ikdtree`、`ivox`、`i_octree`、`ig_lio_plane` 的默认点面观测。 |
| `observation/idw_bins` | 整周偶数箱，整数 4–360 | 预设 120 箱，每箱 3°。 |
| `observation/idw_max_elevation_deg` | 大于 0° 且小于 90° 的有限数 | 预设 30°，绝对仰角达到上限时不投票。 |
| `observation/gm_scale_m` | 正有限长度，单位米 | GM 显式尺度；profile 提供起始值，需按数据校准，不是作者自适应尺度复现。 |
| `observation/model` | `backend_default`、`genz_hybrid`、`ig_lio_gicp_irls` | 默认 `backend_default`。`genz_hybrid` 用于 `ikdtree`，`ig_lio_gicp_irls` 用于 `ig_lio_plane`。 |
| `observation/genz_scale_m`、`observation/genz_sigma_m` | 有限正长度，单位米 | GenZ 的鲁棒尺度与观测噪声尺度。预设均为 0.1 m。 |
| 自适应关联门限 | 独立布尔开关与尺度状态 | 后续设计；首包不改变搜索范围或匹配点集。 |

GenZ 与 iG-LIO GICP 均通过自身观测构造信息，启用时须将 `observation/weight_model` 设为 `backend_default`。GenZ 观测行数按 1 行/点面、3 行/点点计数，混合系数按匹配点数计算。iG-LIO GICP 每个有效对应生成三行。 [iG-LIO GICP 设计](IG_LIO_GICP_DESIGN.md)

共享稠密更新区分收敛与后验提交。迭代耗尽而没有提交后验时，恢复 IMU 预测的状态和协方差，发布预测并跳过写图。少量有效观测可通过先验信息与观测信息之和求解，GenZ、GICP、BIEVR 及 GM 仍保留各自适用的观测保护门槛。 [稠密滤波更新](../include/IKFoM_toolkit/esekfom/esekfom.hpp) · [地图写入保护](../include/observation/update_guard.h)

观测配置独立放入 `config/observations/`，launch 在 sensor、backend 配置之后按需加载，未选择时保留传感器配置值及旧行为。兼容 launch 透传选项，runner 须保存选项、实际 profile 内容与 SHA-256。非法名称、不支持的地图组合、非有限或非正尺度须在节点初始化时拒绝，不能静默回退。默认 profile 应显式恢复后端权重，便于做开关对照。

## 首包数学契约

对固定匹配的米制标量残差 \(r\)，GM 尺度 \(c>0\)，采用零残差归一化权重：

\[
q(r;c)=\left(\frac{c^2}{c^2+r^2}\right)^2,
\qquad W_i=q(r_i;c)W_{i,\mathrm{backend}}.
\]

`dyn_share.R` 在本项目存信息（逆方差）\(W\)，不是协方差；保持 \(h=-r\) 与原 Jacobian \(H=\partial r/\partial\delta x\)，只乘一次 \(q\)，不再缩放 `h/H`。固定尺度、点面残差和零点归一化是本地组件的显式定义；其信息绝对尺度与上游 LiDAR-only 最小二乘可能不同，不能忽略相对 IMU 先验的尺度。

## IDW 方向逆密度权重

[点面分支](../src/mapping_backend.cpp)把单位世界系法向 \(n_i\) 写入 \(H\) 的前三列。取 IMU 初始化时重力对齐的世界 XY 平面。本轮重新关联后，[权重函数](../src/observation/idw.cpp)只遍历本次 \(m\) 行。每行具有正的标量基础信息 \(W_i\)，在一次线性化内固定匹配和权重。

设整周箱数为偶数 \(B\)，投票行集合为 \(S\)。当 \(|n_{iz}|<\sin\phi_{\max}\) 时参与投票。正反法向相隔 \(B/2\) 箱，故只需存半周。令 \(b_i=(\operatorname{atan2}(n_{iy},n_{ix})\bmod\pi)B/(2\pi)\)，\(k=\lfloor b_i\rfloor\)，\(a_i=b_i-k\)。向边界 \(k,k+1\) 分别累加 \(1-a_i,a_i\)，下标按 \(B/2\) 循环。记各边界票量为 \(c_k\)。

\[
u_k=\begin{cases}1/c_k & c_k>10^{-6}\\0&\text{其他}\end{cases},\qquad
v_i=(1-a_i)u_k+a_i u_{k+1},\qquad
w_i=\begin{cases}|S|\,v_i/\sum_{j\in S}v_j & i\in S\\1 & i\notin S.\end{cases}
\]

高仰角行补投票行的均值再全体归一化，等价于上式。全为高仰角时所有权重取 1。只在 `dyn_share.R(i)` 写入 \(w_iW_i\)，保留 \(h=-r\) 和 \(H\)。[稠密更新](../include/IKFoM_toolkit/esekfom/esekfom.hpp)据此构成 \(H^\top\operatorname{diag}(w_iW_i)H\) 和 \(H^\top\operatorname{diag}(w_iW_i)h\)。\(\sum_i w_i=m\) 不约束异方差观测的总信息。正权重也无法给零空间补充约束。

每次匹配后重算，不冻结行号。高仰角边界按论文取严格小于，投票采用双精度。沿用后端逆方差，不移植作者 F 的固定精度、子体素法向或末轮冻结。预设箱数来自作者 [corridor2 配置](https://github.com/MichaelGou-cn/IDW-LIO/blob/d64eaa9ff8a753a38bad811a9e720428d0835e60/IDW-LIO-F/config/Subt-MRS-corridor2.yaml#L69)。方位离散会影响孤立方向，例如正交 X/Y 各一行，30 箱时 X 位于边界、Y 位于半箱，所得权重为 \(2/3,4/3\)。120 箱时两者同在边界，各为 1。

IDW 沿用 GM 的帧保护。任一轮少于 23 行、法向无效或信息非正、非有限时，恢复 IMU 预测状态和协方差，跳过写图。23 行是此路径的保护门槛，无法保证满秩。与默认点面对照时要单列拒绝帧。谱计算溢出仅将诊断值记为 `NaN`，不改变观测。

### 离线复核与回放边界

[合成测试](../tests/idw_observation_tests.cpp)与[独立 NumPy 复算](workspace/evidence/IDW_REVIEW_20261217.json)分开记录。后者对历史 i-Octree 的 8365 组匹配重新拟合平面，使用单位基础信息。节点的时序日志按真实基础信息记录同一组匹配的水平平移子块 \(\sum_i W_i n_{i,xy}n_{i,xy}^\top\) 在加权前后的特征值。它们不含先验，也未消除旋转等变量，不能替代轨迹真值。

[滤波测试](../tests/genz_observation_tests.cpp)中 18 行沿 X、6 行沿 Y，基础信息分别为 2、4。120 箱时两组的权重分别为 \(2/3\)、\(2\)。若先验为零均值、单位协方差，观测目标为 \((0.5,-0.25)\) m，则后验水平位置应为 \((12/25,-12/49)\) m，方差为 \((1/25,1/49)\) m²。此例同时校验信息矩阵和更新向量。

## 验收与排期

1. BIEVR、iG-LIO 与 iG-LIO+GM 当前集成变体已使用同一份 SOLID 逐点时标数据（回归记录 01）完成 30 秒短回归，并通过输入/输出完整性检查；按实际输入、配置和产物检查结论见[本轮记录](workspace/evidence/INTEGRATION_PROGRESS_20261117.json)。BIEVR 保留定向高度图、像素融合/重投影/LRU 与独立高度观测，不带入作者 LM/Ceres，也不转用旧快照构建证据。BIEVR/iG-LIO 默认权重又通过 197.190 秒支持窗，各 1959 帧；末尾两帧缺 IMU 支持而被裁出，见[长窗证据](workspace/evidence/MAP_ACCEPTANCE_20261117.json)。高度噪声标定、退化与精度仍待后续执行。
2. `c=0.1 m` 的 GM 开关对照覆盖 `ikdtree`、`ivox`、`i_octree` 和 `ig_lio_plane`，每次短窗 287 帧。iG-LIO 的 1959 帧长窗另有 `c=0.1 m`、`c=0.3 m` 两档。相对默认权重，0.3 m 的末端位置差从 27.14 m 降至 4.44 m，逐帧 RMS 从 14.10 m 增至 14.74 m，峰值从 27.25 m 增至 43.20 m。逐点权重、残差与独立真值仍待补齐。 [短窗验收](workspace/evidence/INTEGRATION_PROGRESS_20261130.json) · [长窗尺度对照](workspace/evidence/IG_LIO_GM_SCALE_20261130.json)
3. GenZ 的 C++ 合成用例使用真实 `boxplus` 核对 12 列 Jacobian，并覆盖混合二次型、梯度、信息块、退化、23 行门控和失败帧的滤波回滚及地图写入保护。Noetic 配置用例覆盖 launch/runner 参数加载、兼容组合与归档。 [设计与测试入口](GENZ_HYBRID_DESIGN.md)
4. 自适应关联、更多场景、长序列和真值精度待后续验证。

GM 开关验证包括实际 Noetic 离线 launch 覆盖与 runner profile 归档、启动组合纯函数测试、权重极值和回滚边界测试；默认路径只作静态保持与原后端合成回归，不宣称逐位 A/B。GenZ 固定源码中的 `k=σ/3` 被加到平方残差存在量纲不一致；本地混合观测采用单独定义的米制固定尺度 `c`，不将上游该写法当成本首包固定 GM 定义。
