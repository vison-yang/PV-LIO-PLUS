# DALIO / MultiMap

论文：[DALIO.pdf](../DALIO.pdf) 为 [arXiv:2611.40511v2](https://arxiv.org/abs/2611.40511v2)，*DALIO: Degeneracy-Aware, Efficient LiDAR-Inertial Odometry with Adaptive Multi-Resolution Mapping*，2026-12-02，12 页。下文页码、图表和公式编号对应此预印本。正式版发表于 *IEEE/ASME Transactions on Mechatronics*，Early Access，2026-11-02，pp. 1–12，题名中的 `Multi-Resolution` 写为 `Multiresolution`，见 [IEEE 出版记录](https://doi.org/10.1109/TMECH.2026.3743676)。[作者站录用稿](https://haodazhu.com/projects/dalio/media/paper.pdf)与 v2 抽核的摘要、Algorithm 1 阈值和 Table II 的 nclt1 数值一致；IEEE 正式版全文本次未能访问，不能认定全文相同。（2026-12-08 核对）

作者将计算量集中在当前定位确实需要的地方：退化感知批次选择减少配准点数，弱方向抑制限制退化时的 LiDAR 更新，MultiMap 在不同区域保留不同分辨率的地图点。这三项可以分别分析；完整系统的实验收益不能全部归因于地图（p. 3，Fig. 2）。

## 输入与完整流程

输入是带时间的 LiDAR 点云、IMU 测量及 LiDAR 到 IMU 的外参。IMU 传播提供位姿先验并辅助整帧运动补偿；去畸变点云降采样后分批用于配准。每批点在地图中找近邻、拟合局部平面，再形成点面观测。滤波更新完成后，论文描述使用**整帧去畸变点云**更新 MultiMap，而不只插入参与配准的前几批点（pp. 3–4，Fig. 2、Algorithm 1）。

```mermaid
flowchart LR
    A[LiDAR 与 IMU] --> B[传播与整帧去畸变]
    B --> C[降采样并逐批配准]
    C --> D[约束检测与批次选择]
    D -->|约束足够| E[ESKF 更新]
    D -->|全部批次仍退化| F[弱方向抑制]
    F --> E
    B --> G[整帧点云]
    E --> G
    G --> H[更新 MultiMap]
    H -->|锚点近邻供下一帧查询| C
```

手持实验中的相机只负责记录，不能把该系统描述成视觉惯性里程计；论文也没有要求语义标签作为地图输入（p. 9，§V-B1）。实际接入其他系统时仍须独立核对点时间、坐标系、IMU 时间覆盖和外参方向。

### 配准批次与退化抑制

论文将已选点面的六维位姿 Jacobian 行堆叠为 $H_{\mathrm{obs}}$，计算

$$
A_{\mathrm{obs}}=H_{\mathrm{obs}}^{\mathsf T}H_{\mathrm{obs}}
=V\operatorname{diag}(\lambda_1,\ldots,\lambda_6)V^{\mathsf T}.
$$

这里 $\lambda_{\min}$ 衡量当前线性化及尺度约定下最弱的位姿方向。逐批累加观测；第一次满足 $\lambda_{\min}\ge\epsilon_d$ 时停止继续配准，否则使用全部批次。主实验采用 $\epsilon_d=20$。阈值依赖观测数量、量纲和 Jacobian 约定，不能直接当作其他系统的通用数值（pp. 3–4，Algorithm 1、Eq. (3)–(5)；pp. 6–7，§V-A）。

所有批次用完仍退化时，将对应较大特征值的特征向量组成 $V_f$，用

$$
\bar H_j^{\mathrm{pose}}=H_j^{\mathrm{pose}}V_fV_f^{\mathsf T}
$$

只保留位姿观测的强约束分量。论文还将被移除分量 $\tilde H_j$ 的影响计入观测噪声：$\tilde R_j=R+\tilde H_j\hat P\tilde H_j^{\mathsf T}$，其推导假设状态误差与原始测量噪声不相关。这里 $\hat P$ 是传播后的状态协方差；该处理属于滤波更新，并非 MultiMap 的存储规则（pp. 4–5，Eq. (11)–(21)）。

## MultiMap：论文中的多分辨率地图

### 组织、细分和查询

论文用哈希表定位稀疏的粗体素，每个粗体素内部组织最大深度有限的八叉树；节点分为候选、平面和已细分三类。插入点首先落入粗体素的累计点集 $\mathcal P_{acc}$。当一个节点的八个子空间中至少四个已有点时，对该节点的累计点做 PCA（pp. 5–6，§IV-D，Figs. 2–3）：

$$
\bar p=\frac{1}{N}\sum_{p\in\mathcal P_{acc}}p,\qquad
C=\frac{1}{N}\sum_{p\in\mathcal P_{acc}}(p-\bar p)(p-\bar p)^{\mathsf T},\qquad
\frac{\lambda_3}{\lambda_1+\lambda_2+\lambda_3}<\tau_{\mathrm{pln}}.
$$

其中 $N=|\mathcal P_{acc}|$，$\lambda_1\ge\lambda_2\ge\lambda_3$ 为 $C$ 的特征值；比值要求分母非零。该无编号公式检验点在最薄方向的相对散布，不是位姿可观测性矩阵的六个特征值。比值足够小时，论文将节点标为平面并保留**离该体素中心最近的原始观测点**作为锚点；否则划成八个子体素、递归保留局部细节。达到最大深度后，论文称不再进行 PCA，在累计足够点后保留锚点。主实验使用 0.5、0.25、0.125 m 三层和 $\tau_{\mathrm{pln}}=0.1$（pp. 5–7，§IV-D2、§V-A）。

查询时，论文描述先查查询点所在粗格及相邻粗格，汇总各粗格根节点缓存的锚点引用并取最近的 $K$ 点，再由配准环节拟合平面。论文称这种方式可避免逐层遍历并达到近似 $O(1)$ 查询；实际开销仍取决于邻域内粗格数、各格锚点数及选取 $K$ 的代价。论文还描述粗格采用容量受限 LRU，访问或更新后置于最近使用端，超容量时移除最久未使用项（pp. 5–6，§IV-D1、§IV-D3）。

作者认为短暂动态物体往往只留下稀疏点，难以形成足够一致的平面邻域，冷体素还会被 LRU 淘汰；这是一种场景相关的抑制效果，不是语义动态物体识别或保证剔除所有动态点（p. 6，§IV-D2）。

### 与其他模块的区别

| 项目 | 存储或作用 | 需区分的边界 |
| --- | --- | --- |
| MultiMap | 依据局部几何保留不同层级的原始锚点，支持近邻查询 | 节点平面判定用于决定地图分辨率；近邻还需用于配准时的平面拟合 |
| VoxelMap | 分层体素中维护平面参数及其不确定性 | 其概率平面观测不是 MultiMap 的原始锚点查询 |
| FAST-LIO2 / ikd-Tree | 以增量 k-d 树管理地图点并提供近邻 | 固定分辨率地图的细节与地图规模取舍不同 |
| DALIO 批次选择与退化抑制 | 分别决定参与配准的点数和弱约束方向的更新方式 | 属于前端观测/滤波流程，单独使用 MultiMap 不自动获得这些功能 |

VoxelMap 与 MultiMap 的比较见论文 p. 2，§II-C；其他模块的位置见 p. 3，Fig. 2。

## 作者公开源码与论文的差异

截至 2026-12-08，[hku-mars/DALIO](https://github.com/hku-mars/DALIO) 公开仓库主要展示论文、图片和视频；完整系统源码需提交申请、由作者审核。作者 12 月 3 日说明首批申请已处理，并因 GitHub 邀请数量限制分批发送后续邀请。

作者另行公开了地图模块 [hku-mars/MultiMap](https://github.com/hku-mars/MultiMap)，README 称其为完整 DALIO 的 `third_party/multi_map` 子模块，许可证为 GPL-3.0-only，所带 robin-hood 哈希头保留 MIT 许可。以下源码核对固定在提交 [`159c96962328aeedd32a69ed28690802a7763402`](https://github.com/hku-mars/MultiMap/tree/159c96962328aeedd32a69ed28690802a7763402)；公开地图模块不包含完整系统的构建运行说明。

| 环节 | arXiv v2 论文描述 | 该公开提交的静态代码行为 |
| --- | --- | --- |
| 节点初始化 | 至少四个子空间有点后做 PCA | 节点累计点数严格大于 `layer_point_size[layer]` 后初始化；未见四个子空间占用判定 |
| 平面判据 | $\lambda_{\min}/\sum_i\lambda_i<\tau_{\mathrm{pln}}$ | 升序特征值 $e_0\le e_1\le e_2$ 满足 $e_0/e_1<\tau$ 且 $e_0/e_2<\tau$ |
| 最深层 | 不再执行 PCA，累计足够点后保留锚点 | `initNode()` 仍先做 PCA；非平面到最大层时保留叶节点锚点 |
| 后续更新 | 文中强调抑制充分探索区域的冗余更新 | 初始化为平面或达到最大层后，后续输入直接返回；未初始化根节点在增量插入时可将锚点加入查询列表 |
| LRU 与查询 | 访问或更新时刷新使用顺序 | 插入路径通过 `get()` 刷新；`knnSearch()` 只读缓存表，不刷新顺序 |

源码依据：[octree.cpp](https://github.com/hku-mars/MultiMap/blob/159c96962328aeedd32a69ed28690802a7763402/src/octree.cpp)、[multi_map.cpp](https://github.com/hku-mars/MultiMap/blob/159c96962328aeedd32a69ed28690802a7763402/src/multi_map.cpp)、[lru_cache.hpp](https://github.com/hku-mars/MultiMap/blob/159c96962328aeedd32a69ed28690802a7763402/include/lru_cache.hpp)。两种 PCA 判据一般不等价；论文 $0.1$ 不能不经验证地作为公开实现的等效阈值。公开实现的邻域偏移由调用方配置，候选超限时用 `nth_element` 选择近点，返回顺序不保证按距离排序。以上是静态源码核对，未编译或运行，也不能据此断言论文实验使用了哪个版本的具体实现。

### 地图适配前的核对用例

2026-12-17 按上述固定版本复查。下表列出公开实现的预期行为，供后续对照测试使用。尚未执行上游二进制。

| 输入与操作 | 预期结果与原因 |
| --- | --- |
| 根初始化阈值为 3，同一格批量放 2 点，再增量插入第 3 点 | 批量后不可查询。增量后根锚点可查询，但 `collectAnchorPoints` 仍跳过这个未初始化根。第 4 点才触发 PCA。查询数、可视化点数和根数应分别统计。 |
| 1 m 根格内写入四面体顶点 `(.25,.25,.25)`、`(.75,.75,.25)`、`(.75,.25,.75)`、`(.25,.75,.75)`，两层阈值均为 3，平面阈值 0.1 | 协方差为 \(I/16\)，根节点分裂且撤回临时锚点。每个子格只有一点，暂时无可查询锚点。子节点成为平面或最深层叶子后才发布自己的锚点，后续更近的输入也不会换锚。 |
| 体素边长 1 m，在 X 坐标 −1、−0.9996、0.9996 m 处写入和查询，只查中心格 | 插入格号分别为 −2、−1、0，查询中心为 −2、−2、1。插入使用 float，查询先以 double 舍入至千分之一格。两者都对负数减 1 再截断。不能直接替换成 `floor`。 |
| 根格容量已满，最旧的两个根依次为 A、B。只查询 A，再插入新根 C | A 被淘汰。若改为先写 A，则 B 被淘汰。根冻结后写入仍刷新 LRU。根索引存放叶内锚点的地址，查出的点须在删除根前复制。 |

公开实现上限为 300000 个根。`knnSearch` 可能返回未排序的近邻，测试要检查候选集合和第 K 距离，不能用返回数组末项代替第 K 近距离。适配层应在建图前检查正整数 K、候选格偏移是否重复与坐标转换范围。分裂与撤销见 [octree.cpp L46–143](https://github.com/hku-mars/MultiMap/blob/159c96962328aeedd32a69ed28690802a7763402/src/octree.cpp#L46-L143)，索引与可见性见 [multi_map.cpp L34–124](https://github.com/hku-mars/MultiMap/blob/159c96962328aeedd32a69ed28690802a7763402/src/multi_map.cpp#L34-L124)。

## 作者实验

论文在 NCLT、NCD、M3DGR、R3LIVE 和自采数据上比较 FAST-LIO2、FASTER-LIO、VoxelMap、DLIO 和 DALI-SLAM 前端；有真值轨迹使用 RMSE，回到起点的序列报告首尾误差 E2E。`DALIO*` 关闭批次选择并用全部点配准；`DALIO†` 只关闭退化抑制。主表耗时在 Intel i7-10875H 上测得，例如 nclt1 上 DALIO 为 1.34 m / 10.65 ms，FAST-LIO2 为 1.21 m / 31.34 ms；这些是完整系统在作者实验条件下的单序列结果（pp. 6–7，Tables II–III）。

地图消融统一关闭批次选择，只替换地图结构。表中每格依次为平均 E2E（m）/ 平均每帧耗时（ms），分别对比自适应的 0.5–0.25–0.125 m、固定 0.125 m 和固定 0.5 m（p. 8，Table IV、Fig. 7）：

| 地图 | hku | ust | self |
| --- | --- | --- | --- |
| MultiMap | 0.04 / 12.50 | 0.64 / 14.63 | 0.08 / 18.10 |
| ikd-Tree High | 0.44 / 16.22 | 2.21 / 19.17 | 0.64 / 22.17 |
| ikd-Tree Low | 0.70 / 12.56 | 2.12 / 16.46 | 2.75 / 20.56 |

论文还评估 RK3588 手持设备、旋转 Mid-360 和无人机：室内外飞行 181 m、最高 5 m/s；森林飞行最高 8 m/s。场景图、时间曲线和分组数据用于说明作者实验现象，不等同于本工作区的回放或设备验证（pp. 8–11，Figs. 6–10）。

## 对本工作区的启示与边界

当前笔记只整理论文及公开源码，未将 MultiMap 或完整 DALIO 接入 PV-LIO-PLUS。若后续考虑地图对照，应固定具体源码版本和许可，分别核对建图点、分辨率、节点初始化、锚点生命周期、邻域覆盖、近邻排序及淘汰语义；批次选择和退化抑制应作为独立变量。论文与公开实现的分歧需要通过作者说明或可复现的实验确认，不能自行认定其中一方代表完整 DALIO 的实际运行版本。
