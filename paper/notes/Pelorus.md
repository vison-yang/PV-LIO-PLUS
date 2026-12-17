# Pelorus：固定容量的多分辨率局部地图

Charlotte Sieh 和 Mario Porrmann 的 *Pelorus: Resource-Aware Lidar-Inertial Odometry* 于 2026-11-17 首次提交 arXiv。[本地 PDF](../Pelorus.pdf) 为 [arXiv:2611.22850v1](https://arxiv.org/abs/2611.22850v1)，8 页；下文页码按此版计算。截至 2026-12-08 未查到正式发表记录，[作者仓库](https://github.com/uos/pelorus#citation)称论文正在 IEEE RA-L 审稿。

它用每层独立的容量预算、按观测支持度淘汰体素以及按几何一致性融合新扫描，控制局部地图随运行时间占用的空间。PV-LIO-PLUS 将这项此前遗漏的工作补录为第一类地图候选。当前证据为论文和作者 CPU 源码的静态核对，构建、接入与回放待验。[作者源码快照](https://github.com/uos/pelorus/tree/a80cadf5786853539defc8c4056e6c4bd1380dd8)

## 地图写入与淘汰

设标称边长为 $r$，四层哈希体素的边长依次为 $r/2,r,2r,4r$。总容量 $C$ 以体素分布条目计，每层分配 $\lfloor C/4\rfloor$，余数由细到粗逐层各补一个。每个条目保存均值、空间协方差、累计支持点数及最近观测帧号。一次位姿校正完成后，先把本帧的世界系点归入最细层，再按点数将**本帧**的子体素向上合并，逐层写入已有地图。这样，每个输入点在每层的本帧统计中各计一次。[CPU 多层地图](https://github.com/uos/pelorus/blob/a80cadf5786853539defc8c4056e6c4bd1380dd8/pelorus_localmap/src/multiresolution.rs#L542)

对已有条目 $m$ 和本帧分布 $q$，令 $\Delta=\mu_q-\mu_m$，$N_m$ 为已融合点数，$\kappa$ 为更新灵敏度。作者计算正则化马氏距离，按下式融合均值和空间协方差。

$$
\begin{aligned}
D^2 &= \Delta^\top(\Sigma_m+\varepsilon I)^{-1}\Delta,\qquad
\alpha = \exp\!\left[-\frac{\max(1,\ln N_m)D^2}{2\kappa}\right],\\
\mu_m' &= (1-\alpha)\mu_m+\alpha\mu_q,\\
\Sigma_m' &= (1-\alpha)\Sigma_m+\alpha\Sigma_q+
              \alpha(1-\alpha)\Delta\Delta^\top .
\end{aligned}
$$

$\mu$ 的单位是米，$\Sigma$ 描述格内点的位置离散程度，单位是平方米。成熟体素对偏离原有表面的观测赋予更小的 $\alpha$。固定快照取 $\varepsilon=10^{-6}$，Cholesky 分解无法给出有限正对角时回退到 $\|\Delta\|^2$。当 $\alpha<10^{-5}$，仅刷新最近观测帧号。其余更新同时累加本帧点数。这个融合权重用于写图，配准时另行计算点面残差。[更新实现](https://github.com/uos/pelorus/blob/a80cadf5786853539defc8c4056e6c4bd1380dd8/pelorus_localmap/src/multiresolution.rs#L163)

一层容量紧张时，以 $S=T/P$ 排序，$T$ 是距最近观测的帧数，$P$ 是累计支持点数。高分条目先淘汰，所以同样久未看到的两个体素中，历史支持较充分的保留更久。CPU 实现让新旧条目共同竞争，以整数交叉相乘比较分数，并用格坐标打破平分。四层常驻分布总数始终不超过 $C$，帧内分组数组、淘汰排序和查询缓存另计。[容量控制与同分处理](https://github.com/uos/pelorus/blob/a80cadf5786853539defc8c4056e6c4bd1380dd8/pelorus_localmap/src/multiresolution.rs#L293)

## 对应搜索与滤波观测

对每个查询点，从细到粗检查各层。每层将中心格及相邻 26 格内的分布按支持点数合并，再对合并协方差作特征分解。设特征值为 $\lambda_0\leq\lambda_1\leq\lambda_2$。三维 CPU 分支要求至少 6 个支持点、$\lambda_1\geq10^{-4}\,\mathrm{m}^2$，并要求 $\max(\lambda_0,0)\leq\min((0.15r)^2,\,0.1\lambda_1)$。查询点在两个切向上的投影也须落在面片范围内。首个通过检查的尺度给出一个平面，此点最多形成一条约束。[邻域合并](https://github.com/uos/pelorus/blob/a80cadf5786853539defc8c4056e6c4bd1380dd8/pelorus_localmap/src/lib.rs#L182) · [拟合与查询](https://github.com/uos/pelorus/blob/a80cadf5786853539defc8c4056e6c4bd1380dd8/pelorus_localmap/src/multiresolution.rs#L613)

设 $p_L$ 为去畸变后的 LiDAR 点，$T_{WI}$、$T_{IL}$ 分别表示 IMU → 世界、LiDAR → IMU 的变换，$n$、$\mu$ 为世界系单位法向和邻域均值。作者观测是有符号点面距离 $e=n^\top(T_{WI}T_{IL}p_L-\mu)$，量纲为米。实现先按点距门限筛选对应，再向滤波器提交 $-e$，观测噪声取独立的标量配置。将地图接到 PV 时，可保留原生平面和门限，按共享 IKFoM 的右扰动与外参开关生成 12 列 Jacobian。重查对应的时机须显式记录，才能解释不同迭代的比较结果。[作者配准](https://github.com/uos/pelorus/blob/a80cadf5786853539defc8c4056e6c4bd1380dd8/pelorus_reg/src/registration.rs#L831) · [PV 点面 Jacobian](../../include/map_manager/point_plane_jacobian.h)

### 三维 CPU 路径的核对用例

2026-12-17 复查固定快照 `a80cadf5`。平面查询按从细到粗的顺序选取首个通过几何检验的面片。切向 \(t_j\) 的边界是 \(|t_j^\top(p_W-\mu)|\le 3\sqrt{\lambda_j}+r/2\)，两条切向都要通过，所有层的余量都取最细层边长。配准随后计算

\[
s=1-0.9\,|e|/\max(\|p_L\|^2,10^{-9})^{1/4}.
\]

只有 \(s>0.9\) 才保留该点。若这一步失败，配准直接丢弃该点。这里没有再查粗层，也没有用 \(s\) 缩放信息。固定版本默认前两次迭代重新搜索，若末次搜索没有匹配，下一轮仍需搜索。见[面片边界](https://github.com/uos/pelorus/blob/a80cadf5786853539defc8c4056e6c4bd1380dd8/pelorus_localmap/src/multiresolution.rs#L408-L423)、[配准门限](https://github.com/uos/pelorus/blob/a80cadf5786853539defc8c4056e6c4bd1380dd8/pelorus_reg/src/registration.rs#L832-L864)和[复用条件](https://github.com/uos/pelorus/blob/a80cadf5786853539defc8c4056e6c4bd1380dd8/pelorus_reg/src/registration.rs#L728-L734)。

下列是根据源码推导的测试输入与预期结果。尚未运行作者程序。

| 输入与操作 | 预期结果 |
| --- | --- |
| \(r=0.5\) m、\(C=10\)，同帧写入 `(.125,.125,.125)` 和 `(105.375,79.625,−29.125)` m | 各层容量 3、3、2、2，每层保留两个独立分布。最细格键为 `(0,0,0)` 与 `(421,318,−117)`，后者父键为 `(210,159,−59)`。这两个键在[单层 32 位散列](https://github.com/uos/pelorus/blob/a80cadf5786853539defc8c4056e6c4bd1380dd8/pelorus_localmap/src/lib.rs#L997-L1008)下都得到零，多层索引则使用完整三维键。 |
| 旧格有 100 个点，协方差为零，\(\kappa=10\)。同格新均值偏移 0.02 m | \(D^2=400\)，\(\alpha<10^{-5}\)。仅更新帧号，点数、均值和协方差保持原值。更新后命中缓存和缺格缓存都须失效。 |
| 同层超额 1 格，两候选的帧龄与支持数分别为 6/3、4/2，其他格分数更低 | 两者分数相同，先删除三维键字典序较小者。删除后搬移尾项的索引必须仍能找到原分布。 |

## 作者实验与本周变化

| 项目 | 原始证据与含义 |
| --- | --- |
| 论文条件 | 五条序列来自 Newer College、HeLiPR 和 Oxford Spires。论文通用设置为 $r=0.5$ m、$C=131\,072$、$\kappa=10$，滤波至多迭代 4 次。主要指标为 1 秒间隔的相对位姿误差（RPE）。[实验设置](../Pelorus.pdf#page=4) |
| 地图消融 | 相同总容量下，Oxford Spires 的 CC02 平移 RPE 为四层 0.0071 m、单层 0.5 m 0.0153 m。按 $T/P$ 淘汰在多次回访的手持序列多数工况中改善绝对平移误差，HeLiPR town02 的三个缩容工况则均由纯 LRU 取得更小误差。地图收益与回访频率、容量有关。[表 III](../Pelorus.pdf#page=6) · [表 IV、V](../Pelorus.pdf#page=7) |
| 2026-12-02 源码 | 每帧默认主动搜索对应的迭代数从 1 增至 2。第二次搜索让系统有机会修正启动预测误差造成的错配，后续迭代可沿用上次成功对应并重算残差。同日调整使 Rust 注册器读取统一配置。当前默认容量是 $262\,144$，复核论文数字时应显式指定论文容量。[默认值改动](https://github.com/uos/pelorus/commit/8b4b5b03bc73db25d9657346498d734562b2c34f) · [统一配置](https://github.com/uos/pelorus/commit/f26e23f0b20ff221738c3046e0d0093415263a56) · [固定默认配置](https://github.com/uos/pelorus/blob/a80cadf5786853539defc8c4056e6c4bd1380dd8/pelorus_core/default.rl#L4) |
| 2026-12-04 快照 | 作者主线提交 `a80cadf` 仅更新 `Cargo.lock` 中的依赖版本。论文 v1 日期为 11 月 17 日。[12 月 4 日提交](https://github.com/uos/pelorus/commit/a80cadf5786853539defc8c4056e6c4bd1380dd8) |

实施时应从 Rust 的地图包 `pelorus_localmap` 取用多层表示、写入、淘汰和点面查询，按相同预算复核负坐标分格、尺度回退、平分淘汰、小权重仅刷新帧号以及更新后查询缓存失效。该包采用 MIT 或 Apache-2.0 双许可。完整上游还包含等变滤波、去畸变及 CPU/GPU 执行路径，论文的轨迹、时延和内存数字均为相应系统及平台的作者结果。[作者地图接口](https://github.com/uos/pelorus/blob/a80cadf5786853539defc8c4056e6c4bd1380dd8/pelorus_localmap/src/lib.rs#L480) · [许可声明](https://github.com/uos/pelorus/blob/a80cadf5786853539defc8c4056e6c4bd1380dd8/Cargo.toml#L48)
