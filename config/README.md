# 配置文件

配置按职责分成传感器配置、地图后端配置和可选观测配置。11 个后端的地图参数各自只归属 `backends/<backend>.yaml`；没有 `common.yaml` 或 `sensors/` 子目录。四份主传感器 YAML 的 `mapping` 下仅保留五项：`down_sample_size`、`max_iteration`、`extrinsic_est_en`、`extrinsic_T`、`extrinsic_R`。

| 位置 | 内容 |
| --- | --- |
| `avia.yaml`、`mid360_indoor.yaml`、`solid.yaml`、`solid_point_time.yaml` | topic、时间、预处理、噪声、外参和传感器采样设置；`mapping` 下仅有上述五项。 |
| `backends/<backend>.yaml` | 该后端实际使用的地图几何、查询、容量、合并等默认参数；包含 selector。 |
| `observations/<profile>.yaml` | 可选观测/权重组件参数。 |

后端专属参数只写入所属后端文件。例如 C3P 的六个 `c3p_*` 参数只在 `backends/c3p_voxelmap.yaml` 中定义。体素尺寸等同名键可以分别出现在不同后端文件中，因为每次只加载一个后端。

其中 `det_range=100` 只配置在 `voxelmap`、`voxelmap_plus`、`c3p_voxelmap`、`ikdtree`、`ivox`、`i_octree` 六个后端文件中；`point_map_downsample_size=0.1` 只配置在 `ikdtree` 和 `ivox` 文件中。后端选择通过 launch 的 `backend` 参数完成。

相对拆分前的 Solid 基线，当前默认 iVox 配置会采用后端值：`nearest_max_range` 从 1.75 m 变为 5 m，`ivox_resolution` 从 0.5 m 变为 0.2 m，`ivox_capacity` 从 200,000 变为 1,000,000，`point_map_downsample_size` 从 0.5 变为 0.1。选择 OctVox 时，`octvox_capacity` 从 200,000 变为 1,000,000。上述六个后端的 `det_range` 从旧 Solid 值 70 变为 100；Solid 默认 `local_window_en=false`，所以该变化本身不会启用窗口裁剪。这些是实际基线变化，不保证与拆分前行为相同。

## 后端选择

| 后端名称 | 配置文件 | 地图参数范围 |
| --- | --- | --- |
| `voxelmap` | `backends/voxelmap.yaml` | 概率体素几何、层级、点数、平面阈值和 sigma 门限。 |
| `voxelmap_plus` | `backends/voxelmap_plus.yaml` | 体素几何、点数、平面阈值、sigma 和更新门限。 |
| `c3p_voxelmap` | `backends/c3p_voxelmap.yaml` | 体素层级、平面阈值、sigma 及 C3P 合并参数。 |
| `r_voxelmap` | `backends/r_voxelmap.yaml` | 体素层级、点数及原生 RANSAC、重建和 LRU 参数。 |
| `ikdtree` | `backends/ikdtree.yaml` | 点面邻域、物理搜索半径、拟合阈值和树维护参数。 |
| `ivox` | `backends/ivox.yaml` | 点面邻域、搜索半径、拟合阈值、体素分辨率、容量和存储实现。 |
| `octvox` | `backends/octvox.yaml` | 原生分辨率和容量。 |
| `hvox` | `backends/hvox.yaml` | 层级、原生移动盒、平面性和噪声尺度。 |
| `i_octree` | `backends/i_octree.yaml` | 点面邻域和原生树参数。 |
| `ig_lio_plane` | `backends/ig_lio_plane.yaml` | 点面邻域、增量统计格、查询模式和 LRU 参数。 |
| `bievr` | `backends/bievr.yaml` | 定向高度图、像素、融合、LRU、Huber 和高度噪声尺度。 |

`nearest_max_range` 单位是米；ikd-tree 包含半径边界，iVox 保留其严格半径与附近格域语义。`mapping/plannar_threshold` 保留节点实际读取的历史拼写。各后端的窗口、计数与观测限制见[契约说明](../doc/INTEGRATION_STATUS.md)。所有配置数字都是明确的运行基线，不表示已经完成传感器噪声标定或达到最优性能。

## 启动与覆盖顺序

固定顺序为：**传感器 YAML → 选中后端 YAML → 可选观测 YAML → 强制设置 `mapping/map_type`**。后加载的后端参数会覆盖同名传感器参数；最后由 `backend` 参数固定选择，避免其它配置中的 selector 改变后端。路径不依赖内置传感器名称，也不推断其它配置文件。

```bash
roslaunch pv_lio_plus mapping.launch backend:=c3p_voxelmap
roslaunch pv_lio_plus mapping_solid.launch backend:=ivox rviz:=false
roslaunch pv_lio_plus mapping.launch sensor_config:=/data/my_sensor.yaml backend:=i_octree observation:=geman_mcclure rviz:=false
roslaunch pv_lio_plus mapping.launch sensor_config:=/data/my_sensor.yaml backend:=i_octree observation:=idw rviz:=false
roslaunch pv_lio_plus mapping.launch sensor_config:=/data/my_sensor.yaml backend:=ikdtree observation:=genz_hybrid rviz:=false
roslaunch pv_lio_plus mapping.launch sensor_config:=/data/my_sensor.yaml backend:=ig_lio_plane observation:=ig_lio_gicp_irls rviz:=false
```

三个传感器入口默认选择 Avia/Mid360 的 `voxelmap_plus` 和 Solid 的 `ivox`，并加载对应后端文件。`backend` 必须是表中的名称。`observation` 省略或设为 `none` 时跳过观测预设。`backend_default` 显式恢复后端观测与权重，`geman_mcclure` 选用后端原观测并加权，适用于 `ikdtree`、`ivox`、`i_octree` 和 `ig_lio_plane`。`genz_hybrid` 只支持 `ikdtree`，使用 `backend_default` 权重选项，由混合观测内部生成信息。`genz_scale_m`、`genz_sigma_m` 的预设起始值均为 0.1 m，需按实际数据核验。切换实验应选择明确的观测配置或使用干净的 ROS master。 [混合观测设计](../doc/GENZ_HYBRID_DESIGN.md)

[`idw` 预设](observations/idw.yaml)选择 `model=backend_default` 和 `weight_model=idw`，适用于上述四个共享点面后端。它与 GM 互斥，也不能叠加到 GenZ 或 GICP。`observation/idw_bins` 取 4–360 的偶整数，预设 120。`observation/idw_max_elevation_deg` 取开区间 (0°, 90°)，预设 30°。仰角绝对值达到上限的行保留原信息。关闭 IDW 时不读取这两个参数。[权重公式与保护条件](../doc/OBSERVATION_INTEGRATION_PLAN.md#idw-方向逆密度权重)

启用 IDW 并记录 timing CSV 时，文件末尾会增加下列字段。分析有效观测时先排除 `observation_rejected=1` 的帧。

| 列 | 统计范围 |
| --- | --- |
| `idw_callbacks`、`idw_ms` | 本帧实际调用加权的次数和累计毫秒，耗时已计入 `ikf_update_ms`。 |
| `idw_voters`、`idw_weight_min`、`idw_weight_max`、`idw_weight_sum` | 末次线性化中投票的行数、全体行的权重范围及总和。总和应约等于 `effective_points`。 |
| `idw_xy_min_before`、`idw_xy_max_before`、`idw_xy_min_after`、`idw_xy_max_after` | 末次同组点面行加权前后的水平平移信息块最小和最大特征值，单位 m⁻²。 |

`ig_lio_gicp_irls` 只支持 `ig_lio_plane`，权重选项须为 `backend_default`。预设 `ig_gicp_preheat_frames: 20`，先用点面积累地图，再切换到三维 GICP。在启用该 profile 时，timing CSV 附加切换标志、对应行数及支持拒绝计数。 [GICP 设计和验收](../doc/IG_LIO_GICP_DESIGN.md)

单独加载传感器文件不包含完整地图参数。手动加载时也按传感器、后端、可选观测的顺序执行。例如：

```bash
rosparam load "$(rospack find pv_lio_plus)/config/solid.yaml"
rosparam load "$(rospack find pv_lio_plus)/config/backends/ivox.yaml"
```

## 批量测试

runner 与 launch 使用相同的传感器后端顺序，`backend_config_mode` 记录为 `sensor_then_backend`。manifest 不再声明 `map_configs`，不按文件路径猜测配置层。运行下列示例前须将清单中的 bag 占位路径换成实际文件，`--dry-run` 也会检查路径。

```bash
python3 scripts/run_backend_tests.py --manifest scripts/datasets.example.json --algorithms c3p_voxelmap
python3 scripts/run_backend_tests.py --manifest scripts/datasets.example.json --algorithms ivox --observation-profile geman_mcclure
python3 scripts/run_backend_tests.py --manifest scripts/datasets.example.json --algorithms ikdtree,ivox,i_octree,ig_lio_plane --observation-profile idw --dry-run
python3 scripts/run_backend_tests.py --manifest scripts/datasets.example.json --algorithms ikdtree --observation-profile genz_hybrid
python3 scripts/run_backend_tests.py --manifest scripts/datasets.example.json --algorithms ig_lio_plane --observation-profile ig_lio_gicp_irls
```

`--backend-presets` 仅作为兼容旧命令的 no-op 保留，当前总是加载所选后端文件。每次结果归档 backend、sensor 和可选 observation 的副本及 SHA-256；生成的 launch 引用归档副本。

## SOLID 逐点时标数据

`preprocess/solid_timestamp_mode` 只控制 SOLID 在缺少 `time`、提供 `timestamp:FLOAT64` 时的解释；已有 `time:FLOAT32` 相对秒路径保持原约定。

| 模式 | 输入契约 |
| --- | --- |
| `frame_absolute`（默认） | 旧转换器将相同帧时间写入所有点；时间跨度不得超过 1 微秒，输出点内偏移为零。真实逐点变化会拒绝整帧，并提示切换模式。 |
| `point_absolute` | 每点绝对秒。以 `header.stamp` 为原点，保留逐点相对时间并排序；允许最多 1 微秒的负舍入并钳为零，正偏移不超过 `2 / scan_rate` 秒。 |

点模式使用 `curvature = 1000 × (timestamp - header.stamp)`，内部单位为毫秒，供公共同步及 IMU 去畸变消费。字段布局、有限性、越界与端序检查失败时拒绝整帧；不合成固定子扫描组数。`scan_rate` 必须为正，时间模式名称在节点初始化时校验。

`solid_point_time.yaml` 仅固定 SOLID 回归记录 01（采集时间 `2026-09-24_17-29-45`）的外参，不能直接推广至其他记录。标定文件说明保存在项目外归档，逻辑引用为 `external://record_01/calibration.yaml`；该 URI 不是可直接访问的物理路径。SHA-256 为 `f579332586fdc26a266574c28eff1eda9797098c6cbe2407c19b98c205142267`。按相机到 IMU、相机到 LiDAR 的变换组合：

\[
R_{IL}=R_{IC}R_{LC}^{\mathsf T},\qquad
t_{IL}=t_{IC}-R_{IL}t_{LC},\qquad p_I=R_{IL}p_L+t_{IL}.
\]

下标表示从右侧坐标系变换到左侧坐标系，平移单位为米；结果直接写入该配置的外参。配置使用 30 m 量程、0.2 m 扫描降采样，以及只排除后向点的宽角度范围；这与旧传感器配置是独立输入基线。噪声字段沿用 SOLID 方差基线，尚未重新标定。

```bash
roslaunch pv_lio_plus mapping.launch sensor_config:=$(rospack find pv_lio_plus)/config/solid_point_time.yaml backend:=bievr rviz:=false
```

`output/root_dir` 可显式指定本次地图、轨迹和默认 timing CSV 的输出目录；未指定时仍使用编译时目录。应为每次实验准备独立目录。runner 的 `--output-root` 同时写入这个运行参数；其常规成功标记仅检查输出文件，不代表完整输入或 EOF 排空验收。

timing CSV 末尾新增 `observation_rejected` 与 `map_revision`：前者明确记录受保护观测路径是否回滚，后者记录地图修订状态。未收敛不等于观测被拒绝；修订号增长表示地图更新提交，不等于新增点数。2026-11-17 的 BIEVR、iG-LIO 和 iG-LIO+GM 独立 SOLID 回归记录 01 短回归均通过，具体范围见[验收记录](../doc/workspace/evidence/INTEGRATION_PROGRESS_20261117.json)。

11 月 17 日使用同一传感器 profile 验收了 i-Octree 30 秒短窗，以及 BIEVR、iG-LIO 的 197.190 秒 IMU 支持窗。长窗裁去末尾两个缺 IMU 覆盖的 LiDAR 帧。11 月 30 日补做同记录下的窗口及观测对照，另为独立 X3 记录生成了对应外参。逐次配置 SHA、选窗和输出见 [11 月 17 日验收](../doc/workspace/evidence/MAP_ACCEPTANCE_20261117.json) · [11 月 30 日验收](../doc/workspace/evidence/INTEGRATION_PROGRESS_20261130.json)。
