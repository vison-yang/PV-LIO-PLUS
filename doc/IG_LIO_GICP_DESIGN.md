# iG-LIO GICP 观测的 PV-LIO-PLUS 适配设计

阶段 5 的设计与实现记录。`ig_lio_plane` 默认使用五点点面观测，可通过 `observation/model=ig_lio_gicp_irls` 在同一地图和 IKFoM 上启用三维 GICP。实现采用保留完整空间信息的白化及 Huber IRLS。固定作者版本的鲁棒二阶项另作数值对照。 [集成计划](../PLAN.md) · [本地地图来源](../include/map_manager/native/ig_lio/SOURCE.md) · [构建及回放](workspace/evidence/IG_LIO_GICP_ACCEPTANCE_20261130.json)

## 固定版本的作者观测

当前工作区没有完整 `src/ig_lio` checkout。本次按作者提交 `2d79259e3aaa5bbb10d6b13234398760bbacf8f5` 读取观测、源侧统计、目标地图与 Avia 配置。工作区论文的 Git blob `3ceedb6c13f78dce455911d04dc7a61d75ba3fcc` 与该提交收录的 early-access PDF 一致。旧完整包构建记录只对应当时的工作区。 [固定提交](https://github.com/zijiechenrobotics/ig_lio/tree/2d79259e3aaa5bbb10d6b13234398760bbacf8f5) · [作者论文](../paper/iG-LIO.pdf) · [源码清单](workspace/SOURCE_MANIFEST.json)

- **源侧 VSCE。** 作者先按固定外参将扫描转到 IMU 系，去畸变后按扫描分辨率下采样。一个源点代表一个扫描格的质心。每次从中心格及周围 26 格各取一个已有格的质心，等权估计样本散布。至少 6 个质心时进行 SVD 谱替换，结果取上三角并在匹配时恢复对称矩阵。样本不足时输出零矩阵，仍可进入目标格匹配。 [扫描处理](https://github.com/zijiechenrobotics/ig_lio/blob/2d79259e3aaa5bbb10d6b13234398760bbacf8f5/src/lio.cpp#L18-L42) · [VSCE 与支持数](https://github.com/zijiechenrobotics/ig_lio/blob/2d79259e3aaa5bbb10d6b13234398760bbacf8f5/include/ig_lio/faster_voxel_grid.h#L19-L69) · [质心与谱替换](https://github.com/zijiechenrobotics/ig_lio/blob/2d79259e3aaa5bbb10d6b13234398760bbacf8f5/src/faster_voxel_grid.cpp#L62-L118)
- **目标与关联。** 作者按配置格序探测世界系目标体素，默认是中心格及六个轴向格。目标为同格有效统计的质心及改形矩阵，取第一个通过条件的格。每个源点最多对应一个格。重找对应时，若启用离群拒绝且从零计的迭代编号大于 2，则跳过 $s>7.815$ 的候选并继续查询。进入缓存分支后沿用已选质心及信息矩阵，只更新误差、Jacobian 和鲁棒项。 [默认格序](https://github.com/zijiechenrobotics/ig_lio/blob/2d79259e3aaa5bbb10d6b13234398760bbacf8f5/include/ig_lio/lio.h#L83-L95) · [重找与缓存](https://github.com/zijiechenrobotics/ig_lio/blob/2d79259e3aaa5bbb10d6b13234398760bbacf8f5/src/lio.cpp#L198-L417) · [迭代分支控制](https://github.com/zijiechenrobotics/ig_lio/blob/2d79259e3aaa5bbb10d6b13234398760bbacf8f5/src/lio.cpp#L54-L76)
- **起步与状态。** 作者先积累地图，再用可从 3 个近邻拟合的 double 点面观测，`keyframe_count_ > 20` 后进入 GICP。GICP 的直接状态列是 IMU 右扰动旋转和平移，作者在独立 15 维状态里和 IMU 先验组装。Avia 例程的 GICP 增益为 100，鲁棒核的阈值参数在对应构造中固定为 10。PV 适配的实施边界是源侧形状、体素对应及 LiDAR 观测装配，使用公共传播、状态、滤波和地图生命周期。 [起步与求解](https://github.com/zijiechenrobotics/ig_lio/blob/2d79259e3aaa5bbb10d6b13234398760bbacf8f5/src/lio.cpp#L44-L197) · [点面分支](https://github.com/zijiechenrobotics/ig_lio/blob/2d79259e3aaa5bbb10d6b13234398760bbacf8f5/src/lio.cpp#L484-L536) · [作者 Avia 配置](https://github.com/zijiechenrobotics/ig_lio/blob/2d79259e3aaa5bbb10d6b13234398760bbacf8f5/config/avia.yaml#L11-L23)

## 本地地图与观测输入

增量地图以完整格键维护世界系统计。记 $x_j$ 为入格的 float 量化 XYZ，$N$ 为统计样本数，$S$ 与 $Q$ 分别为一、二阶矩。新批次将对应的 $N,S,Q$ 相加。$N\ge6$ 时计算

$$
S=\sum_jx_j,\quad Q=\sum_jx_jx_j^\mathsf{T},\quad
\mu_W=S/N,\qquad C=\frac{Q-S\mu_W^\mathsf{T}}{N-1}.
$$

旧 $N<50$ 时会纳入整批，随后的统计可能冻结。保留 XYZ 采用独立的首批及追加规则，可能缺失已计入质心和散布的样本。`GridStats::isValid_` 表示执行过 SVD 改形，几何方向是否可靠还需检查。现有 `GetGridStats` 可按已知键读副本。新增只读候选查询应复用原生基准键、邻格顺序和整型边界检查，每点最多探测 1、7、19 或 27 格，返回键、质心和本次所需统计。查询在整个滤波期间作用于同一地图版本，逐格读取副本，帧结束后丢弃缓存。 [原生格接口](../include/map_manager/native/ig_lio/voxel_map.h#L47-L94) · [邻域与统计实现](../include/map_manager/native/ig_lio/voxel_map.cpp)

当前 `ig_lio_plane` 在有限格域内按严格米制半径查保留点，以最近五点作 float QR 拟合。令 $n_f,d$ 为拟合系数、$n_W=n_f/\lVert n_f\rVert$ 为观测装配中的单位法向。创新为 $-(n_f^\mathsf{T}y+d)$，平面参数协方差为零。投影方差有限时，默认标量信息为 $1/\max(10^{-9}\,\mathrm{m^2},n_W^\mathsf{T}C_{\rm point,W}n_W)$。这里的 $C_{\rm point,W}$ 即包含当前 EKF 位姿、外参协方差块的 `cov_world`。GICP 使用独立的体素对应类型，帧级输入由源点索引、LiDAR 系几何形状，以及格键、世界系质心和目标形状构成。`nearest_point_count`、`nearest_max_range` 与 `plane_fit_threshold` 用于点面路径。 [本地点面适配](../src/map_manager/backends/ig_lio_backend.cpp#L101-L149) · [平面匹配字段](../src/map_manager/point_plane.cpp#L58-L76) · [公共协方差和点面装配](../src/mapping.cpp)

### 形状、单元与支持条件

源侧沿用 PV 去畸变及降采样后的注册点。按当前 `mapping/down_sample_size` 对去畸变后、公共降采样前的 LiDAR 系点建立临时全键格质心表，用同序注册点的键读取中心及相邻 26 格的质心。每个存在的格等权参加二遍中心化统计，至少 6 个不同占据格。令 $M$ 为占据格数、$b_j$ 为各格质心，以 $\bar b=M^{-1}\sum_j b_j$ 和 $C_{\rm scan}=(M-1)^{-1}\sum_j(b_j-\bar b)(b_j-\bar b)^\mathsf{T}$ 得到源侧散布。输出形状和有效标志按公共降采样后的点索引对齐。这个设计保留 VSCE 的邻格几何统计，源格坐标系和采样由 PV 流程确定。 [公共扫描处理](../src/mapping.cpp)

源、目标两侧均检查样本数、有限值和原始散布。对目标 $C$ 先核对不对称部分是否落在舍入容差内，再对 $C_s=(C+C^\mathsf{T})/2$ 作自伴特征分解。远离世界原点时 $Q-S\mu_W^\mathsf{T}$ 的消去误差会放大，容差需随 $(\lVert Q\rVert_F+\lVert S\rVert\lVert\mu_W\rVert)/(N-1)$、累计舍入误差及格尺度变化。按 $\lambda_1\ge\lambda_2\ge\lambda_3$ 排列特征值，拒绝超出舍入容差的负谱，同时要求 $\lambda_2$ 和最小方向分离量 $\lambda_2-\lambda_3$ 都高于数值容差。重复点、共线点、法向不唯一及无法分解的格应记入拒绝统计。数值容差由大平移、已知谱及格边界的独立合成用例确定。

取最小特征值的单位向量 $n$，用下面的对称正定面形状构造两侧矩阵，供 GICP 对应消费。保留地图的原始矩和原 `UDVᵀ` 诊断量，以便对照作者结果。即使理论散布为半正定，秩亏或浮点误差也会使 SVD 的左右基在退化方向缺少一致性保证。

$$
C_{\rm shape}(n)=\ell_g^2\bigl(I-(1-\varepsilon)nn^\mathsf{T}\bigr).
$$

$\varepsilon=10^{-3}$ 是无量纲法向与切向谱比。首轮数值对照按米制坐标取 $\ell_g=1\,\mathrm m$，让两侧改形矩阵以 $\mathrm m^2$ 进入计算。这组数值定义几何权重，未由传感器噪声标定得到。$N$ 用于判定样本支持，矩阵描述局部散布形状。PV 的逐点测距/角度噪声、已有的含 $P$ 的 `cov_world` 和 `PlaneMatch::plane_cov` 分属其他模型，公共滤波仍单独消费预测 $P$。 [本地格形状计算](../include/map_manager/native/ig_lio/voxel_map.cpp#L411-L429) · [世界系协方差传播](../src/mapping.cpp#L218-L253)

## 三维残差与状态映射

令 $p_L$ 为帧尾 LiDAR 系注册点，$R_{IL},t_{IL}$ 为 LiDAR 到 IMU 的外参，$R_{WI},t_{WI}$ 为 IMU 到世界的位姿。固定同一次线性化中的源形状 $C_L$、目标质心 $\mu_W$ 和目标形状 $C_W$，得到

$$
p_I=R_{IL}p_L+t_{IL},\quad y=R_{WI}p_I+t_{WI},\quad
r=y-\mu_W,\quad R_{WL}=R_{WI}R_{IL},
$$

$$
\Sigma=C_W+R_{WL}C_LR_{WL}^\mathsf{T}+\lambda I,\qquad
\Omega=\Sigma^{-1},\qquad s=r^\mathsf{T}\Omega r .
$$

$\lambda=10^{-3}\,\mathrm{m^2}$ 是匹配协方差的对角正则起始值，对应源码以米计坐标的数值。$r$ 的单位是米，$s$ 无量纲。模型在当前姿态计算 $\Sigma$，求本次增量时固定 $\Sigma$ 和对应关系，随后用新的线性化状态重新计算。两侧作为局部形状近似，各对应按块独立组装。$7.815$ 只有在三维高斯协方差已校准并满足独立假设时才得到 95% 门限解释，本适配将其作为待验证的几何门限。 [GICP 原始模型](https://www.roboticsproceedings.org/rss05/p21.pdf) · [作者匹配协方差](https://github.com/zijiechenrobotics/ig_lio/blob/2d79259e3aaa5bbb10d6b13234398760bbacf8f5/src/lio.cpp#L300-L344)

IKFoM 的前 12 个误差列依次是世界平移、IMU 姿态右扰动、外参旋转右扰动和 IMU 系外参平移，各占 3 列。记 $[v]_\times w=v\times w$，则

$$
J=\frac{\partial r}{\partial\delta x}
=\begin{bmatrix}
I_3 & -R_{WI}[p_I]_\times &
-R_{WI}R_{IL}[p_L]_\times & R_{WI}
\end{bmatrix}.
$$

外参估计关闭时最后 6 列置零，点和源形状仍使用已装载的外参变换。剩余速度、偏置及重力切空间由公共状态和先验维护。固定作者代码采用 $e=\mu_W-y=-r$，其 LiDAR 矩阵按旋转、平移排列。对照时要交换两个姿态列块并匹配误差符号。验收先固定外参并核对矩阵方向、平移米制与帧尾时间，再单独覆盖开启外参估计的数据。 [公共状态顺序](../include/use-ikfom.hpp#L7-L13) · [右扰动](../include/IKFoM_toolkit/mtk/types/SOn.hpp#L230-L238) · [PV 外参加载及去畸变](../src/imu_processing.cpp)

## 鲁棒二阶项与白化的等价边界

固定作者代码中，函数名为 `CauchyLossFunction`，实际分段式是施加于 $\sqrt{s}$ 的 Huber。令 $\delta=10$ 为归一化残差阈值，$\alpha>0$ 为观测增益，单个对应的目标按 $\Phi=\tfrac12\alpha\rho(s)$ 记。数值对照取 Avia 配置的 $\alpha=100$。 [鲁棒函数](https://github.com/zijiechenrobotics/ig_lio/blob/2d79259e3aaa5bbb10d6b13234398760bbacf8f5/include/ig_lio/utilities.hpp#L67-L83)

$$
(\rho,\rho',\rho'')(s)=
\begin{cases}
(s,\ 1,\ 0), & 0\le s\le\delta^2,\\
(2\delta\sqrt{s}-\delta^2,\ \delta/\sqrt{s},\
-\delta/(2s^{3/2})), & s>\delta^2 .
\end{cases}
$$

以 Cholesky 分解 $\Sigma=LL^\mathsf{T}$，分别用三角求解得到 $a=L^{-1}r$ 和 $A=L^{-1}J$。检查联合矩阵、分解、求解结果及 $s=\lVert a\rVert^2$ 的有限性，失败候选不生成观测行。在 $\Sigma$ 对称正定、对应及形状固定，且 $r$ 取线性近似的条件下，作者代码组装的块对应于

$$
g=\alpha\rho' A^\mathsf{T}a,\qquad
H_{\rm author}=\alpha A^\mathsf{T}(\rho'I_3+2\rho''aa^\mathsf{T})A .
$$

白化同时作用于残差与 Jacobian，恒有 $\lVert a\rVert^2=r^\mathsf{T}\Omega r$，以及 $A^\mathsf{T}A=J^\mathsf{T}\Omega J$。因此给公共 IKFoM 提供三行 `h=-a`、`h_x=A`、`R(i)=αρ'`，其左上观测信息块为 $\alpha\rho' A^\mathsf{T}A$，右端创新项为 $-g$。这里 `R(i)` 存储信息，米制信息已吸收在 $L^{-1}$ 中，增益只乘一次。在 $s\le\delta^2$ 区间，这个信息块等于作者块。 [作者二阶项](https://github.com/zijiechenrobotics/ig_lio/blob/2d79259e3aaa5bbb10d6b13234398760bbacf8f5/src/lio.cpp#L371-L399) · [IKFoM 信息装配](../include/IKFoM_toolkit/esekfom/esekfom.hpp#L2244-L2258)

当 $s>\delta^2$，令 $\hat a=a/\sqrt{s}$。此时 $\rho'+2s\rho''=0$，作者的白化空间曲率为 $\alpha\rho'(I-\hat a\hat a^\mathsf{T})$，沿 $\hat a$ 为零，梯度在该方向仍为 $\alpha\rho'\sqrt{s}$。例如 $\alpha=1,\ a=(20,0,0)^\mathsf{T}$ 时，曲率对角为 $(0,0.5,0.5)$，梯度为 $(10,0,0)^\mathsf{T}$。对于任何正权重最小二乘行，信息块零空间中的方向也会与右端项正交。取平移扰动 $v=(r,0,0,0)$ 即有 $Av=a$，因此现有标量行接口无法普遍同时表达**每个**对应的作者曲率与梯度。IRLS 保留梯度，并在此区间额外保留 $\alpha\rho'$ 的径向曲率。若后续要求复现作者的二阶观测块，需评估向公共滤波直接提交累加 $H,g$ 的接口及后验更新，另行验证当前切空间与先验的映射。

开启 $s>7.815$ 门限时，重查接受的匹配都位于 Huber 二次区间 $s\le100$。非二次区间仍可能出现在门限生效前，或作者复用对应且重算残差时。对二阶项的验收应直接构造大残差。

## 实施切片与验收

1. **固定地图的数值参照。** 先实现只读取体素统计的对应查询及独立数值参照。以同一组源点、质心、两侧矩阵、位姿及候选次序比对 $r,\Sigma,s,g,H_{\rm author}$ 和 IRLS 信息块。覆盖中心优先、目标替补、格边界与哈希碰撞、统计与存点分离、达到阈值后的统计冻结、LRU 逐出、源支持 5/6 个格、目标支持 5/6 点。几何用例包括离轴平面、重复且共线、最小谱重根、远原点、非有限值、奇异及近奇异输入。用真实 `boxplus` 对 12 列做中心差分，固定对应及 $\Sigma$，覆盖非恒等旋转、非零杆臂和外参开关。用非对角 $\Sigma$ 和零误差、门限附近、大残差检验白化目标、梯度、信息块及二阶项与 IRLS 的差值。 [现有地图用例](../tests/ig_lio_tests.cpp)
2. **公共滤波实验入口。** 以 `observation/model=ig_lio_gicp_irls` 配合 `mapping/map_type=ig_lio_plane` 和 `observation/weight_model=backend_default` 显式启用。使用同一地图实例，GM 的逐标量权重与三维 Huber 互斥。每次观测回调用当前状态重查，逐个源点取格序中第一个通过双侧支持、分解及几何门限的候选，组装三行。几何门限从本帧第四次回调起生效。预设在地图初始化后的 20 个点面更新帧结束后切换，`observation/ig_gicp_preheat_frames` 可显式修改。切换后的稀疏帧由统一帧级保护处理。 [配置入口](../src/config.cpp) · [观测配置](../config/observations/ig_lio_gicp_irls.yaml)
3. **有效行和失败生命周期。** GICP 帧级保护要求至少 23 行，三行一组至少需 8 个有效对应。有效点统计按对应数，标量行数另记。少行、观测非法或任意一次线性化失败时，恢复本帧 IMU 预测的 $x,P$，照常输出该预测并跳过本帧地图写入。共享稠密求解在先验正定、观测信息为正对角时可处理任意正行数。对仍有足够行但方向覆盖有限的场景，记录 LiDAR 直接作用的位姿 $6\times6$ 信息块和点的空间分布。比较时固定平移尺度为 $1\,\mathrm{m}$、旋转尺度为 $1\,\mathrm{rad}$，并报告固定外参的结果。正定形状产生的切向弱约束和 IMU 先验都可能掩盖场景几何退化。测试覆盖 7/8 对应、后续迭代失效回滚、预测态输出、地图更新保护和下一帧恢复。 [求解代码](../include/IKFoM_toolkit/esekfom/esekfom.hpp) · [帧级保护](../include/observation/update_guard.h)
4. **受限 A/B。** 合成验收通过后，在同一 SOLID 输入上先做 30 秒配对，再走已知有完整 IMU 支持的 197.190 秒窗口。锁定输入、二进制与配置身份，固定采样、初始地图策略、外参、地图参数、预热界限和输出起止。端到端 A/B 对比两种观测及其闭环地图演进，固定地图的参照实验用于隔离单次线性化。逐帧记录源/目标支持拒绝、谱拒绝、几何门限、对应数、标量行数、残差分位、位姿信息谱、观测拒绝、地图修订、处理耗时及输出完整性。增益和形状/门限标定须另有可重复的对照与独立序列。精度需独立真值，性能需相同条件下重复测量。 [现有 SOLID 回归窗口与证据边界](workspace/evidence/MAP_ACCEPTANCE_20261117.json)

## 本轮核验

以 Python 标准库独立构造非对角 $\Sigma$，对角为 $(1.76,1.32,1.47)$，上三角非对角项依次为 $(0.24,-0.28,0.31)$。取 $r=(0.31,-0.24,0.17)^\mathsf{T}$ 及 $r=(24,-6,13)^\mathsf{T}$，直接解 $\Sigma$ 与三角白化求出的 $s$ 在本次双精度计算下一致，$A^\mathsf{T}A$ 与 $J^\mathsf{T}\Omega J$ 最大差 $3.55\times10^{-15}$。增益为 100 时，两组 $g$ 最大差分别为 $1.42\times10^{-14}$ 和 $1.14\times10^{-13}$。大残差例 $s=674.62879756$，作者式和 IRLS 的白化径向曲率分别为 $2.15\times10^{-15}$（舍入下的零）和 $38.500606$。独立轴旋转对 12 列右扰动 Jacobian 做中心差分，最大误差 $5.95\times10^{-10}$。

实现后以同一节点验证点面和 GICP。30 秒窗各 287 帧，前 20 帧保存位姿相同。第 21 帧起 GICP 使用 711–2862 行观测，对应 237–954 个匹配点，零观测拒绝。合成用例用真实 `boxplus` 复核 Jacobian，并验证少行时回滚及下一帧恢复。运行日志已记录支持数、门限拒绝和观测行数，残差分位、位姿信息谱及空间覆盖仍待采集。 [合成用例](../tests/ig_lio_gicp_tests.cpp) · [同节点验证](workspace/evidence/IG_LIO_GICP_ACCEPTANCE_20261130.json)

197.190 秒支持窗中，两组各输出 1959 帧。GICP 从第 21 帧起运行 1939 帧，每帧 153–1184 对且无观测拒绝。以同时间戳对齐后，估计位置差 RMS 为 10.92 m，峰值为 18.65 m，末端为 18.48 m。默认点面的保存轨迹与累计 PCD 和历史默认权重结果字节一致。两组隔离 ROS master 的回放有时间重叠，计时仅供查看。 [长窗验收](workspace/evidence/IG_LIO_GICP_ACCEPTANCE_20261130.json)

## 逐配对采集

在已加载 `ig_lio_gicp_irls` 的 ROS 参数上叠加以下配置。起止为同步 LiDAR 帧尾绝对秒，采集窗口左闭右开。示例覆盖 SOLID 记录 01 的第 248–250 个输出帧。 [采集窗的历史时序](workspace/evidence/IG_LIO_GICP_TIMING_AUDIT_20261130.json)

```yaml
logging:
  ig_gicp_pairs_en: true
  ig_gicp_pairs_start_sec: 12640.358341
  ig_gicp_pairs_end_sec: 12640.6583905
  ig_gicp_pairs_max_pairs: 20000
```

开关默认关闭。CSV 写入 `output/root_dir` 下的 `pv_lio_ig_lio_plane_gicp_pairs.csv`。按 `(frame,pass,iteration)` 分组，`frame` 与 timing CSV 同号，`pass` 为 1，`iteration` 从 1 开始。`callback_pairs` 是整组行数。剩余配额不足时跳过整组并记录警告。帧最终被拒绝时，已通过行校验的较早回调仍可能出现在文件中，可与 timing 的 `observation_rejected` 对照。

每行包含源点、目标格及质心、米制世界系残差、白化创新 $h_j$、实际三行 Jacobian $H_j$ 和共享信息权重 $w_j$。按回调计算

$$
Q=\sum_j w_j H_j^\mathsf{T}H_j,\qquad b=\sum_j w_j H_j^\mathsf{T}h_j .
$$

前六列对应世界系位置和 IMU 姿态右扰动，后六列对应外参右转与 IMU 系平移。`~/src/scripts/agent/pv_lio_gicp_pair_spectrum.py` 读取逐配对 CSV、timing CSV 和新 JSON 输出路径，检查回调完整性并给出 $Q$、$b$、米制残差分位和位姿子块特征值。该谱只包含本次线性化的观测信息，解读时还需考虑列尺度、先验和实际运动方向。

30 秒 A/B 各排空 287 帧，诊断开关的保存轨迹和累计点云逐字节一致。第 248–250 帧的 15 次回调均通过复算，固定外参的位姿块条件数为 130.97–236.24，各帧末次回调的米制残差 P95 分别为 0.3312、0.3408、0.3457 m。1,200 对配额可保存第 21 帧首次回调的 890 对，下一次 890 对整组跳过；反序时间窗启动返回 1。 [运行证据](workspace/evidence/OBSERVATION_UPDATE_20261201.json)

`0dba2bb` 对应节点另跑默认点面、历史低配对数采集窗和历史峰值采集窗，三组各完成 1959 帧。历史低配对数窗的 15 次回调记录 2735 对，位姿块条件数为 2066–2558；历史峰值窗的 15 次回调记录 3645 对，条件数为 74–107。两组均按米和弧度参数化，位姿块数值秩均为 6。新版峰值和最少对应已移到第 1729 和 974 帧，历史窗的谱用于局部几何对照。 [长窗配对统计](workspace/evidence/GICP_EXTENDED_WINDOWS_20261201.json)
