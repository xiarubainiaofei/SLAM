# SLAM
# 项目模块与整体流程详细总结

生成日期：2026-05-11

本文档根据当前仓库源码整理，重点覆盖 `semantic/`、`tools/`、`scripts/` 以及改造后的 `third_party/ORB_SLAM2/`。项目主线可以概括为：

```text
TUM RGB-D 数据
  -> RGB/Depth 时间戳关联
  -> 在线 YOLO 实例分割
  -> 对象级 track / 三态语义 / 连续可靠性 / track_id mask
  -> ORB-SLAM2 RGB-D 前端采样语义信息
  -> 特征过滤与静态支撑保护
  -> 语义可靠性加权位姿优化
  -> 地图点出生门控、生命周期管理、对象共享风险传播
  -> Local Mapping / BA / Loop Closing
  -> 轨迹、ATE/RPE、SemanticMapStats.csv
```

## 1. 项目目录和职责

| 路径 | 作用 |
|---|---|
| `README.md` | 工作区说明、起步命令、当前在线语义可靠性入口与参数说明。 |
| `Makefile` | 对常用脚本做统一入口，例如 `make run-yolo-live`、`make repeat-yolo-live-eval`。 |
| `scripts/` | 数据下载、关联生成、ORB-SLAM2 运行、在线 YOLO 编排、重复评估和清理脚本。 |
| `semantic/` | YOLO 分割、早期 person-mask 数据集、对象三态记忆、当前在线三态/可靠性/track_id mask 生成。 |
| `tools/` | TUM 时间戳关联、ATE、RPE 评估。 |
| `third_party/ORB_SLAM2/` | ORB-SLAM2 主体。当前已在 Frame、Tracking、Optimizer、MapPoint、LocalMapping、Map、System、RGB-D example 中接入语义可靠性。 |
| `datasets/` | TUM 原始和派生数据。 |
| `results/` | 每次运行输出轨迹、日志、地图统计和重复评估汇总。 |
| `notes/` | 实验计划、算法总结、论文表述建议和本文件。 |

## 2. 整体运行流程

### 2.1 Baseline 流程

对应入口：

```bash
make associate SEQ=fr1_xyz
make run SEQ=fr1_xyz
make eval SEQ=fr1_xyz
```

流程：

```text
rgb.txt + depth.txt
  -> tools/associate_tum.py 生成 associations.txt
  -> scripts/run_orbslam2_tum.sh
  -> third_party/ORB_SLAM2/Examples/RGB-D/rgbd_tum
  -> ORB_SLAM2::System::TrackRGBD(imRGB, imD, t)
  -> Tracking / LocalMapping / LoopClosing
  -> CameraTrajectory.txt + KeyFrameTrajectory.txt + orbslam2.log
  -> tools/evaluate_ate.py + tools/evaluate_rpe.py
```

Baseline 不传语义 mask，所有 ORB 特征按原始 ORB-SLAM2 逻辑参与跟踪、建图和优化。

### 2.2 当前主线：在线 YOLO + 语义可靠性 ORB-SLAM2

对应入口：

```bash
YOLO_DEVICE=0 make run-yolo-live SEQ=fr3_walking_xyz
YOLO_DEVICE=0 make repeat-yolo-live-eval SEQ=fr3_walking_xyz RUNS=10
```

流程：

```text
scripts/run_orbslam2_tum_yolo_live.sh
  -> 启动 semantic/build_yolo_state_masks.py 后台 worker
  -> YOLO worker 逐帧写 reliability_masks、track_id_masks，最后写 state_masks 作为 ready 信号
  -> ORB-SLAM2 rgbd_tum 每处理一帧时等待同名 mask
  -> TrackRGBD(imRGB, imD, t, stateMask, reliabilityMask, objectIdMask)
  -> Frame 采样每个 keypoint 的 state / reliability / object_id / boundary
  -> Active-dynamic 特征过滤 + Static Support Guard
  -> Tracking 位姿估计、KeyFrame 插入、新 MapPoint 出生门控
  -> Optimizer 使用语义可靠性和地图点生命周期权重
  -> MapPoint 生命周期状态机和对象共享风险更新
  -> Shutdown 时保存 SemanticMapStats.csv
```

当前默认语义主线是 `person-only`：

```text
YOLO_ACTIVE_CLASSES=person
YOLO_MOVABLE_CLASSES=""
YOLO_PASSIVE_INTERACTION_ENABLED=0
```

其它可移动物体、人-物体 passive interaction、Active mask 膨胀和光流 static guard 都保留为消融入口。

## 3. 数据和脚本模块

### 3.1 `Makefile`

主要 target：

| target | 调用脚本 | 作用 |
|---|---|---|
| `check` | `scripts/check_env.sh` | 检查依赖环境。 |
| `setup-pangolin` | `scripts/setup_pangolin_local.sh` | 构建本地 Pangolin。 |
| `build-orbslam2` | `scripts/build_orbslam2_local.sh` | 编译 ORB-SLAM2。 |
| `download` | `scripts/download_tum_sequence.sh` | 下载 TUM 序列。 |
| `associate` | `scripts/generate_associations.sh` | 生成 RGB/Depth 关联。 |
| `run` | `scripts/run_orbslam2_tum.sh` | 跑普通 RGB-D ORB-SLAM2。 |
| `run-yolo-live` | `scripts/run_orbslam2_tum_yolo_live.sh` | 在线 YOLO mask + ORB-SLAM2。 |
| `repeat-eval` | `scripts/run_orbslam2_tum_repeat_eval.sh` | baseline 重复评估。 |
| `repeat-yolo-live-eval` | `scripts/run_orbslam2_tum_yolo_live_repeat_eval.sh` | 在线 YOLO 主线重复评估。 |
| `eval` | `scripts/evaluate_tum_ate.sh` | 对轨迹做 ATE + RPE。 |

### 3.2 `scripts/generate_associations.sh`

职责：调用 `tools/associate_tum.py`，把 TUM 的 `rgb.txt` 与 `depth.txt` 匹配为 `associations.txt`。

核心公式：

```text
给定 RGB 时间戳 a、Depth 时间戳 b、offset o，
若 |a - (b + o)| < max_difference，则构成候选匹配。
```

脚本默认：

```text
MAX_DIFFERENCE = 0.02 s
```

候选按时间差从小到大贪心选择，保证一个 RGB 和一个 Depth 最多各使用一次。

### 3.3 `scripts/run_orbslam2_tum.sh`

职责：解析序列名、配置文件、结果目录、语义 mask 环境变量，然后运行：

```text
third_party/ORB_SLAM2/Examples/RGB-D/rgbd_tum
```

重要输入：

```text
ORB_SLAM2_STATE_MASK_DIR
ORB_SLAM2_RELIABILITY_MASK_DIR
ORB_SLAM2_TRACK_ID_MASK_DIR
ORB_SLAM2_WAIT_FOR_STATE_MASKS
ORB_SLAM2_STATE_MASK_WAIT_MS
ORB_SLAM2_USE_VIEWER
```

输出目录：

```text
results/<SEQ_KEY>/<timestamp>/
  CameraTrajectory.txt
  KeyFrameTrajectory.txt
  orbslam2.log
  SemanticMapStats.csv
```

它还会打印当前语义参数，例如：

```text
birth threshold = ORB_SLAM2_MAP_BIRTH_RELIABILITY
boundary radius = ORB_SLAM2_BOUNDARY_RADIUS_PX
minimum observation weight = ORB_SLAM2_OBS_WEIGHT_MIN
support guard thresholds
object shared risk thresholds
candidate/volatile BA weight range
```

### 3.4 `scripts/run_orbslam2_tum_yolo_live.sh`

职责：在线编排 YOLO worker 与 ORB-SLAM2。

关键机制：

1. 解析数据集路径。
2. 根据 `YOLO_DEVICE=auto|0|cpu` 选择推理设备。
3. 后台启动：

```text
semantic/build_yolo_state_masks.py <dataset> <output_dir>
```

4. 等待第一帧 `state_masks/<rgb_name>` 出现。
5. 启动 ORB-SLAM2，并传入：

```text
ORB_SLAM2_STATE_MASK_DIR=<output>/state_masks
ORB_SLAM2_RELIABILITY_MASK_DIR=<output>/reliability_masks
ORB_SLAM2_TRACK_ID_MASK_DIR=<output>/track_id_masks
ORB_SLAM2_WAIT_FOR_STATE_MASKS=1
```

6. ORB-SLAM2 逐帧等待同名 mask，形成近似流式处理。
7. 清理后台进程，输出 mask 目录和日志路径。

特别约定：

```text
YOLO worker 先写 reliability_masks 和 track_id_masks，最后写 state_masks。
ORB-SLAM2 等 state_masks，因此 state mask 是单帧 ready 信号。
```

### 3.5 `scripts/run_orbslam2_tum_yolo_live_repeat_eval.sh`

职责：多次重新生成 YOLO mask、重复跑 ORB-SLAM2，并汇总 ATE/RPE/地图统计。

关键点：

```text
ORB_SLAM2_DETERMINISTIC_EVAL=1
```

默认启用，用来减少后端线程调度对重复实验的影响。它每次运行后收集：

```text
ate_rmse_m
rpe_trans_rmse_m
rpe_rot_rmse_deg
total_map_points
candidate / stable / volatile
keyframes
dynamic_contamination_proxy
mean_observation_reliability
skipped_no_segmentation_mask
bbox_fallback
```

输出：

```text
ate_repeat_yolo_live_summary.csv
ate_repeat_yolo_live_summary.txt
failed_runs.csv
live_masks/run_i/
```

### 3.6 `scripts/evaluate_tum_ate.sh`

职责：统一调用：

```text
tools/evaluate_ate.py
tools/evaluate_rpe.py
```

默认 RPE 时间间隔：

```text
RPE_DELTA_SECONDS = 1.0
```

## 4. 工具模块 `tools/`

### 4.1 `tools/associate_tum.py`

方法：

| 方法 | 作用 |
|---|---|
| `read_file_list(path)` | 读取 TUM `rgb.txt` 或 `depth.txt`，返回 `timestamp -> file fields`。 |
| `associate(first_list, second_list, offset, max_difference)` | 构造所有满足阈值的候选时间戳对，并按误差贪心匹配。 |
| `main()` | 输出四列 TUM association：`rgb_ts rgb_path depth_ts depth_path`。 |

公式：

```text
d(a,b) = |a - (b + offset)|
match(a,b) = 1, if d(a,b) < max_difference
```

候选按 `d(a,b)` 升序排序，已匹配过的 `a` 或 `b` 不再使用。

### 4.2 `tools/evaluate_ate.py`

方法：

| 方法 | 作用 |
|---|---|
| `read_trajectory(path)` | 读取 TUM 轨迹中的 `timestamp tx ty tz`。 |
| `associate(...)` | 将 groundtruth 与估计轨迹按时间戳匹配。 |
| `align(model, data)` | 对估计轨迹和真值轨迹做刚体对齐。 |
| `print_statistics(errors, match_count)` | 打印 RMSE/mean/median/std/min/max。 |

ATE 对齐公式：

```text
模型点：p_i
真值点：q_i

均值：
mu_p = mean(p_i)
mu_q = mean(q_i)

去中心化：
p'_i = p_i - mu_p
q'_i = q_i - mu_q

互协方差：
W = sum_i p'_i q'_i^T
```

SVD：

```text
W^T = U Sigma V^T
S = diag(1, 1, sign(det(U) det(V^T)))
R = U S V^T
t = mu_q - R mu_p
```

平移误差：

```text
e_i = || R p_i + t - q_i ||_2
ATE_RMSE = sqrt( (1/N) sum_i e_i^2 )
```

### 4.3 `tools/evaluate_rpe.py`

方法：

| 方法 | 作用 |
|---|---|
| `quaternion_to_rotation(...)` | 四元数转旋转矩阵。 |
| `read_trajectory(path)` | 读取 TUM pose 为 `Pose(translation, rotation)`。 |
| `transform_inverse(T)` | 求 SE(3) 逆。 |
| `relative_pair_indices_by_step(...)` | 按索引间隔取相对位姿对。 |
| `relative_pair_indices_by_seconds(...)` | 按时间间隔取相对位姿对。 |
| `evaluate_rpe(...)` | 计算相对平移误差和旋转误差。 |

SE(3) 位姿：

```text
T_i = [ R_i  t_i
        0    1  ]
```

相对位姿：

```text
Delta T_i^gt  = inv(T_i^gt)  T_j^gt
Delta T_i^est = inv(T_i^est) T_j^est
```

相对误差：

```text
E_i = inv(Delta T_i^est) Delta T_i^gt
```

平移误差：

```text
e_t = || trans(E_i) ||_2
```

旋转误差：

```text
e_R = arccos( (trace(R_E) - 1) / 2 )
```

RMSE：

```text
RMSE = sqrt( (1/N) sum_i e_i^2 )
```

## 5. 语义模块 `semantic/`

### 5.1 `segment_people.py`

这是早期 M1/M2 实验用的 person 二值 mask 生成器。

方法：

| 方法 | 作用 |
|---|---|
| `parse_args()` | 解析 RGB 目录、输出目录、YOLO 模型、设备、阈值等。 |
| `load_model(model_name)` | 加载 Ultralytics YOLO。 |
| `validate_device(device)` | 检查 CUDA/MPS/CPU 可用性。 |
| `iter_images(source_dir, max_images)` | 枚举 RGB 图像。 |
| `build_person_mask(result, height, width, mask_threshold)` | 从 YOLO segmentation 输出中筛选 `class_id=0` 的 person mask。 |
| `save_overlay(image, mask, out_path)` | 保存红色人体区域叠加图。 |
| `main()` | 逐图推理、写二值 mask、统计实例数和像素数。 |

公式：

```text
M_person(p) = 1, if YOLO_mask_person(p) >= tau_mask
M_person(p) = 0, otherwise
```

输出像素：

```text
mask(p) = 255 * M_person(p)
```

### 5.2 `build_masked_tum_dataset.py`

这是图像级涂黑对照方法。

方法：

| 方法 | 作用 |
|---|---|
| `symlink_or_copy(src, dst)` | 深度图、depth.txt、groundtruth.txt 优先软链接，不行则复制。 |
| `copy_rgb_index(src_rgb_txt, dst_rgb_txt)` | 复制 RGB 索引。 |
| `process_rgb_images(...)` | 读取 RGB 和 mask，膨胀 mask 后把对应像素改为填充值。 |
| `main()` | 构造完整 TUM 风格派生数据集。 |

公式：

```text
M'(p) = dilate( M(p) > tau )

I'(p) = fill_value, if M'(p)=1
I'(p) = I(p),      otherwise
```

默认：

```text
mask_threshold = 127
dilate_kernel = 9
fill_value = 0
```

### 5.3 `build_object_memory.py`

这是早期第二阶段：基于预先生成的 person mask 做对象级三态记忆。

核心数据结构：

```text
Detection:
  frame_index, rgb_timestamp, bbox, centroid, area,
  median_depth_m, component_mask, appearance_hist, aspect_ratio

TrackMemory:
  track_id, semantic_prior, move_score, geometry_score, static_score,
  hits, last_frame_index, last_bbox, last_centroid,
  recent_centroids, recent_depths_m, recent_areas,
  active_hold_frames, state
```

主要方法和公式：

#### `extract_detections(...)`

从二值 mask 中找连通域：

```text
component = connected_components(M_person)
```

过滤：

```text
area(component) >= min_area
```

深度中值：

```text
z_med = median( D(p) ), p in component, D(p)>0
```

外观直方图：

```text
h = normalize( concat(hist_HSV_H, hist_HSV_S) )
```

#### `association_score(...)`

相邻帧关联：

```text
IoU = area(B_t intersect B_{t-1}) / area(B_t union B_{t-1})
d_c = ||c_t - c_{t-1}|| / image_diagonal
center_sim = 1 - d_c / center_gate
depth_sim = max(0, 1 - |z_t-z_{t-1}| / depth_gate)
appearance_sim = 1 - Bhattacharyya(h_t, h_{t-1})
```

得分：

```text
A = 0.50*IoU + 0.25*center_sim + 0.15*depth_sim + 0.10*appearance_sim
```

当 `center_dist > center_gate` 且 `IoU < 0.05` 时直接拒绝。

#### `dormant_reid_score(...)`

用于长间隔重识别：

```text
area_sim   = min(area_a, area_b) / max(area_a, area_b)
aspect_sim = min(aspect_a, aspect_b) / max(aspect_a, aspect_b)
recency    = max(0.55, 1 - 0.35 * gap / reid_max_gap)

score = recency * (0.50*appearance_sim + 0.20*depth_sim + 0.20*area_sim + 0.10*aspect_sim)
```

#### `update_track(...)`

中心运动归一化：

```text
d_center = ||c_t - c_{t-1}|| / max(30, 0.5*(diag(B_t)+diag(B_{t-1})))
frame_motion_score = clip(d_center / 0.03, 0, 1)
```

窗口中心运动：

```text
window_motion_score = clip(d_window / 0.08, 0, 1)
```

框重叠变化：

```text
overlap_change_score = clip((0.95 - IoU) / 0.55, 0, 1)
```

面积变化：

```text
area_change_score = clip(|area_t-area_{t-1}| / area_{t-1} / 0.18, 0, 1)
```

深度运动：

```text
depth_motion_score = clip(|median(recent_depth)-z_t| / 0.35, 0, 1)
```

运动观测：

```text
move_observation =
  clip(0.30*frame_motion_score
     + 0.50*window_motion_score
     + 0.15*overlap_change_score
     + 0.10*area_change_score
     + 0.10*depth_motion_score, 0, 1)
```

几何观测：

```text
geometry_observation =
  clip(0.60*IoU + 0.20*(1-area_change_score) + 0.20*(1-depth_motion_score), 0, 1)
```

EMA：

```text
move_score_t = keep * move_score_{t-1} + (1-keep) * move_observation
geometry_score_t = ema_keep * geometry_score_{t-1} + (1-ema_keep) * geometry_observation
```

静态分数：

```text
static_score = (1 - move_score) * geometry_score * (1 - 0.5*semantic_prior)
```

运动支持：

```text
motion_support = max(move_score, mean(recent_move[-3:]), mean(recent_window_motion[-3:]))
```

#### `classify_state(...)`

三态规则：

```text
Active-dynamic:
  motion_support >= active_threshold
  or (move_score >= 0.35 and geometry_score < 0.35)
  or semantic_prior>=0.4 and hits<3 and motion_support>=0.25
  or active_hold_frames still valid

Anchor-static:
  semantic_prior < 0.4
  and static_score >= anchor_threshold
  and hits >= anchor_min_hits

Movable-static:
  otherwise
```

当前 person-only 早期版本中，人通常不会成为 `Anchor-static`。

输出：

```text
track_observations.csv
track_summary.json
overlay/
state_masks/
state_masks_preview/
```

### 5.4 `build_yolo_state_masks.py`

这是当前主线语义前端。它直接读取原始 TUM RGB-D 数据，在线生成：

```text
state_masks/       uint8: 0 background, 1 Active-dynamic, 2 Movable-static
reliability_masks/ uint8: 255 reliable, 0 unreliable
track_id_masks/    uint16: 0 background, N+1 means track_id N
track_observations.csv
track_summary.json
```

#### 5.4.1 数据结构

`Detection`：

```text
frame_index, class_id, class_name, confidence,
bbox=(x,y,w,h), centroid=(cx,cy), area,
median_depth_m, depth_mad_m, mask,
passive_interaction_risk
```

`Track`：

```text
track_id, class_id, class_name, semantic_prior,
hits, last_frame_index, last_bbox, last_centroid, last_depth_m,
move_score, geometry_score, state,
active_hold_frames, stable_exit_hits,
recent_depths_m, recent_areas,
last_mask, last_reliability, last_risk, history
```

#### 5.4.2 `extract_detections(...)`

YOLO 输出实例 mask 后，过滤类别与面积：

```text
class_id in active_classes union movable_classes
area(mask) >= min_area
```

mask 二值化：

```text
M_i(p)=1, if soft_mask_i(p) >= YOLO_MASK_THRESHOLD
```

bbox 和质心：

```text
B_i = bounding_box({p | M_i(p)=1})
c_i = mean({p | M_i(p)=1})
```

深度统计：

```text
z_i = median(D(p)), p in M_i, D(p)>0
MAD_z = median(|D(p)-z_i|)
```

#### 5.4.3 `estimate_global_motion(...)`

可选自运动补偿，用背景角点估计全局仿射。

步骤：

```text
1. 用动态实例 mask 膨胀后排除动态区域。
2. 在上一帧背景区域用 goodFeaturesToTrack 取角点。
3. LK 光流 prev -> curr，再 curr -> prev 做 forward-backward 检查。
4. 过滤 fb_error <= YOLO_EGO_MOTION_FB_THRESHOLD_PX。
5. 用 estimateAffinePartial2D + RANSAC 估计仿射 A。
6. 若 RANSAC 内点不足，退化为中值平移。
```

公式：

```text
x'_k = A x_k
fb_error_k = || x_k - backward(forward(x_k)) ||
```

RANSAC 目标：

```text
min_A sum_k rho( || x'_k - A x_k ||^2 )
```

若失败，使用：

```text
A = [1 0 median(dx)
     0 1 median(dy)
     0 0 1]
```

#### 5.4.4 `association_score(...)`

当前帧检测 `det` 与已有 track 的关联分数：

```text
IoU = IoU(predicted_bbox, det.bbox)
center_sim = max(0, 1 - ||c_det - c_ref|| / (0.22*diag_image))
class_sim = 1.0 if class equal else 0.35
depth_sim = 1 - |z_track - z_det| / 1.2
```

总分：

```text
A = 0.45*IoU + 0.25*center_sim + 0.20*depth_sim + 0.10*class_sim
```

若启用 ego motion，`track.last_bbox` 和 `track.last_centroid` 会先通过相对自运动变换预测到当前帧：

```text
c_pred = H_{t<-last} c_last
B_pred = H_{t<-last} B_last
```

匹配阈值：

```text
A >= 0.22
```

否则新建 track。

#### 5.4.5 `motion_support(...)`

中心运动：

```text
d_raw = ||c_t - c_{t-1}||
d_comp = ||c_t - H c_{t-1}||
d_used = min(d_raw, d_comp)  # 对非 active-prior 或 compensated 策略
center_motion = d_used / diag_image / gap
```

默认对 `person` 这样的 active-prior 类别使用 raw 策略，避免自运动补偿削弱人体动态风险。

深度运动：

```text
depth_motion = |z_t - z_{t-1}| / max(0.1, z_t, z_{t-1})
```

面积运动：

```text
area_motion = |log(area_t / area_{t-1})|
```

窗口深度/面积趋势：

```text
window_depth_motion = |z_t - z_ref| / max(0.1, z_t, z_ref)
window_area_motion = |log(area_t / area_ref)|
```

最终运动支持：

```text
immediate_support = max(14*center_motion, 5*depth_motion, 1.8*area_motion)
window_support    = max(4*window_depth_motion, 1.4*window_area_motion)
support = clip(max(immediate_support, window_support), 0, 1)
```

新 track 没有历史时：

```text
support = 0.45
```

#### 5.4.6 `annotate_passive_interaction_risk(...)`

默认关闭，用于“人带动物体”消融。

对可移动物体和 active object 计算：

```text
proximity_score = max(0, 1 - ||c_obj-c_active|| / radius_px)
contact_ratio = contact_pixels / min(area_obj, area_active)
contact_score = clip(8*contact_ratio, 0, 1)
depth_score = clip(1 - |z_obj-z_active| / depth_gap_m, 0, 1)
spatial_score = max(contact_score, 0.55*proximity_score)
risk = spatial_score * (0.35 + 0.65*depth_score)
```

一个 movable object 的 passive risk 取所有 active object 中最大值。

#### 5.4.7 `classify_track(...)`

先更新 track 分数：

```text
move_score_t = k * move_score_{t-1} + (1-k) * support
geometry_score_t = k * geometry_score_{t-1} + (1-k) * (1-support)
```

对 active-prior 类别，例如 person：

```text
person_enter_threshold = min(active_threshold, 0.28)
person_exit_threshold  = min(active_exit_threshold, 0.18)

still_in_warmup = hits < active_min_hits
dynamic_evidence = move_score >= person_enter_threshold
                   or support >= person_exit_threshold

若 still_in_warmup 或 dynamic_evidence：
  state = Active-dynamic
  active_hold_frames = max(active_hold_frames, configured_hold)
```

退出 Active 的迟滞：

```text
active_hold_frames > 0 -> 继续 Active
stable_exit_hits < active_stable_exit_hits -> 继续 Active
否则 -> Movable-static
```

对非 active-prior 的 movable 类：

```text
passive_dynamic_evidence =
  hits > 0
  and passive_interaction >= passive_active_threshold
  and support >= passive_active_motion_threshold

should_enter_active =
  move_score >= active_threshold
  or passive_dynamic_evidence
```

#### 5.4.8 `continuous_reliability(...)`

三态标签负责策略路由，连续可靠性负责优化权重和地图点管理。

风险项：

```text
semantic_risk = semantic_prior * detection_confidence
motion_risk = max(track.move_score, support)
association_uncertainty = 1 - association_confidence
active_state_bias = 1.35 if state == Active-dynamic else 0
```

logit：

```text
L =
  -1.45
  + 1.10*semantic_risk
  + 2.15*motion_risk
  + 0.55*association_uncertainty
  + passive_interaction_weight*passive_interaction_risk
  + active_state_bias
  - 1.65*geometry_score
```

风险和可靠性：

```text
risk = sigmoid(L) = 1 / (1 + exp(-L))
reliability = clip(1 - risk, 0.03, 1.0)
```

#### 5.4.9 `build_shadow_records(...)`

用于 YOLO 短时漏检保护。

条件：

```text
shadow_hold_frames > 0
track not detected in current frame
track.hits >= shadow_min_hits
track.state == Active-dynamic
1 <= frame_index - last_frame_index <= shadow_hold_frames
```

mask：

```text
M_shadow = dilate(last_mask, shadow_dilate_px)
```

可靠性衰减：

```text
R_shadow = clip(last_reliability * decay^missed_frames, min_reliability, 1.0)
risk_shadow = 1 - R_shadow
```

#### 5.4.10 Active mask 膨胀和深度门控

`depth_constrained_dilate_mask(...)`：

```text
M_expanded = dilate(M, radius_px)
halo = M_expanded and not M
depth_close(p) = |D(p) - z_ref| <= gate_m
M_out = M or (halo and valid_depth and depth_close)
```

自适应深度门控：

```text
gate_m = clamp(
  mad_scale * depth_MAD_m + depth_scale * median_depth_m,
  min_gate_m,
  max_gate_m
)
```

#### 5.4.11 mask 写出方法

`save_state_mask(...)`：

```text
state_mask(p)=1, if p belongs to Active-dynamic instance
state_mask(p)=2, if p belongs to Movable-static instance
state_mask(p)=0, otherwise
```

排序保证 Active-dynamic 优先覆盖 Movable-static。

`save_reliability_mask(...)`：

```text
reliability_mask(p)=255 initially
reliability_mask(p)=min(existing, round(R_instance*255))
```

重叠区域取更低可靠性。

`save_track_id_mask(...)`：

```text
track_id_mask(p)=track_id+1
track_id_mask(p)=0, if background
```

## 6. ORB-SLAM2 语义可靠性改造

### 6.1 新增公共辅助：`include/SemanticReliability.h`

语义状态：

```cpp
SEMANTIC_BACKGROUND      = 0
SEMANTIC_ACTIVE_DYNAMIC = 1
SEMANTIC_MOVABLE_STATIC = 2
SEMANTIC_ANCHOR_STATIC  = 3
```

方法和公式：

| 方法 | 作用 | 公式/规则 |
|---|---|---|
| `ClampReliability(value)` | 限制可靠性到 `[0,1]` | `clip(value,0,1)` |
| `SemanticEnvFloat(...)` / `SemanticEnvInt(...)` | 从环境变量读取参数，并做范围裁剪 | 解析失败回默认值 |
| `ReliabilityFromSemanticState(state)` | 离散三态到默认连续可靠性 | Active 默认 `0.05`，Movable 默认 `0.45`，Static/Background 默认 `1.0` |
| `SemanticReliabilityForKeypoint(states, reliability, idx)` | 优先读取连续可靠性，否则回退到状态映射 | `R_i = reliability[i]` or `R(state_i)` |
| `IsActiveDynamicState(states, idx)` | 判断 keypoint 是否 Active-dynamic | `state_i == 1` |
| `IsNearSemanticBoundary(boundaryFlags, idx)` | 判断是否靠近动态/可移动边界 | `boundaryFlags[i] != 0` |
| `IsMapBirthEligible(reliability, boundaryFlags, idx)` | 地图点出生门控 | `R_i >= tau_birth and not boundary_i` |
| `ObservationReliabilityWeight(reliability)` | 观测边语义权重 | `w_sem = w_min + (1-w_min)*R` |

默认：

```text
tau_birth = ORB_SLAM2_MAP_BIRTH_RELIABILITY = 0.70
w_min = ORB_SLAM2_OBS_WEIGHT_MIN = 0.15
```

### 6.2 RGB-D 入口：`Examples/RGB-D/rgbd_tum.cc`

新增能力：

| 方法 | 作用 |
|---|---|
| `EnvFlagEnabled(name)` | 判断环境变量是否为 `1`。 |
| `DirectoryExists(path)` | 检查 mask 目录是否存在。 |
| `SiblingReliabilityMaskDir(stateMaskDir)` | 从 `state_masks` 推断同级 `reliability_masks`。 |
| `SiblingTrackIdMaskDir(stateMaskDir)` | 从 `state_masks` 推断同级 `track_id_masks`。 |
| `EnvIntOrDefault(name, default)` | 读取等待超时等整型环境变量。 |
| `LoadImages(...)` | 读取 `associations.txt`。 |
| `main(...)` | 读取 RGB、Depth、三类 mask，调用 `SLAM.TrackRGBD(...)`。 |

逐帧逻辑：

```text
rgb_name = basename(rgb_relpath)
state_path = state_mask_dir / rgb_name
reliability_path = reliability_mask_dir / rgb_name
track_id_path = track_id_mask_dir / rgb_name

若 ORB_SLAM2_WAIT_FOR_STATE_MASKS=1：
  每帧等待 mask，最多 ORB_SLAM2_STATE_MASK_WAIT_MS
```

然后调用：

```cpp
SLAM.TrackRGBD(imRGB, imD, tframe, imStateMask, imReliabilityMask, imTrackIdMask);
```

如果某帧缺少 reliability mask，则回退到离散 state 默认可靠性；如果缺少 state mask，则该帧不做语义过滤。

### 6.3 `System`

文件：

```text
include/System.h
src/System.cc
```

核心方法：

| 方法 | 作用 |
|---|---|
| `System(...)` | 创建 Vocabulary、KeyFrameDatabase、Map、Tracking、LocalMapping、LoopClosing、Viewer。 |
| `TrackRGBD(im, depth, timestamp, stateMask, reliabilityMask, objectIdMask)` | RGB-D 跟踪入口，新增三类语义 mask 参数。 |
| `Shutdown()` | 结束线程，保存 `SemanticMapStats.csv` 并打印语义支撑统计。 |
| `SaveTrajectoryTUM(...)` | 保存相机轨迹。 |
| `SaveKeyFrameTrajectoryTUM(...)` | 保存关键帧轨迹。 |

`TrackRGBD` 还支持 deterministic eval：

```text
ORB_SLAM2_DETERMINISTIC_EVAL=1 时：
  每帧后等待 LocalMapping 队列清空、
  LoopClosing idle、
  Global BA 不在运行。
```

### 6.4 `Frame`

文件：

```text
include/Frame.h
src/Frame.cc
```

新增字段：

```text
mvSemanticStates:      每个 keypoint 的 state
mvSemanticReliability: 每个 keypoint 的连续可靠性 R_i
mvSemanticObjectIds:   每个 keypoint 的 object track id，-1 表示背景
mvBoundaryFlags:       靠近动态/可移动边界的静态点标记
mSemanticSupportStats: 静态支撑保护统计
```

#### 6.4.1 RGB-D 几何方法

`ComputeStereoFromRGBD(imDepth)`：

```text
z_i = D(u_i, v_i)
if z_i > 0:
  depth_i = z_i
  u_right_i = u_i - bf / z_i
```

`UnprojectStereo(i)`：

```text
x_c = (u-cx) * z / fx
y_c = (v-cy) * z / fy
X_c = [x_c, y_c, z]^T
X_w = R_wc X_c + O_w
```

`UpdatePoseMatrices()`：

```text
T_cw = [R_cw | t_cw]
R_wc = R_cw^T
O_w = -R_cw^T t_cw
```

`isInFrustum(pMP, viewingCosLimit)`：

```text
X_c = R_cw X_w + t_cw
u = fx * X_c.x / X_c.z + cx
v = fy * X_c.y / X_c.z + cy
```

并检查：

```text
X_c.z > 0
u,v 在图像内
minDistance <= ||X_w-O_w|| <= maxDistance
viewCos = ((X_w-O_w) dot normal) / ||X_w-O_w|| >= viewingCosLimit
```

#### 6.4.2 `SetSemanticStatesFromMask(...)`

输入：

```text
stateMask:       CV_8UC1
reliabilityMask: CV_8UC1，可选
objectIdMask:    CV_8U / CV_16U / CV_32S，可选
```

对每个 keypoint：

```text
p_i = round(mvKeys[i].pt)
s_i = stateMask(p_i)
R_i = reliabilityMask(p_i)/255, if available
R_i = ReliabilityFromSemanticState(s_i), otherwise
object_id_i = objectIdMask(p_i)-1, if encoded > 0
```

边界风险：

```text
U(p) = 1, if stateMask(p) in {Active-dynamic, Movable-static}
U_expanded = dilate(U, radius=ORB_SLAM2_BOUNDARY_RADIUS_PX)

boundary_i = 1,
  if s_i in {Background, Anchor-static}
  and U_expanded(p_i)=1
```

含义：即使某个特征点采样为背景，只要它贴近动态/可移动对象边界，也不允许轻易出生为长期地图点。

#### 6.4.3 `FilterKeyPointsByStateMask(...)`

当前用于过滤 `blockedLabel=SEMANTIC_ACTIVE_DYNAMIC`。

基本规则：

```text
keep_i = true, if state_i != blockedLabel
keep_i = true, if state_i == Active-dynamic and R_i > ORB_SLAM2_ACTIVE_FILTER_RELIABILITY_MAX
keep_i = false, otherwise
```

默认 `ORB_SLAM2_ACTIVE_FILTER_RELIABILITY_MAX=1.0`，即 active 区域通常硬过滤。部分非 walking_xyz 序列脚本会默认设为 `0.55`，保留高可靠 active 标记点做消融/稳定性保护。

网格覆盖率：

```text
grid_ratio = occupied_grid_cells / (FRAME_GRID_COLS * FRAME_GRID_ROWS)
FRAME_GRID_COLS = 64
FRAME_GRID_ROWS = 48
```

Static Support Guard 触发条件：

```text
kept_count < ORB_SLAM2_STATIC_GUARD_MIN_FEATURES
or grid_ratio_before < ORB_SLAM2_STATIC_GUARD_MIN_GRID_RATIO
```

默认：

```text
min_features = 550
min_grid_ratio = 0.14
rescue_max = 80
rescue_reliability_min = 0.10
```

救回候选：

```text
blocked active keypoints with R_i >= rescue_reliability_min
```

排序：

```text
1. reliability 高优先
2. 若启用 flow guard，flow residual 小优先
3. ORB keypoint response 高优先
```

救回停止条件：

```text
rescued >= rescue_max
or kept_count >= min_features and grid_ratio >= min_grid_ratio
```

这些救回点仍保留原本较低可靠性，因此可用于短时跟踪支撑，但难以通过地图点出生门槛。

### 6.5 Tracking

文件：

```text
include/Tracking.h
src/Tracking.cc
```

新增辅助方法和公式：

#### `IsKeypointMapEligible(...)`

```text
eligible_i = not ActiveDynamic(i)
             and R_i >= ORB_SLAM2_MAP_BIRTH_RELIABILITY
             and not boundary_i
```

这是 Tracking 中初始化建图、关键帧 close point 统计、新 MapPoint 创建的统一准入函数。

#### `HasNearbyStableMapPoint(...)`

避免重复出生低质量点。

搜索半径：

```text
r_px = max(4, 6 * scaleFactor(octave))
```

世界距离阈值：

```text
d_world = 0.015 + 0.02 * max(0.5, depth)
```

若邻域内已有 stable MapPoint，且：

```text
ORB_Hamming(desc_new, desc_existing) <= 45
and ||X_new - X_existing|| < d_world
```

则不创建新点。

#### `ComputeStaticFlowResiduals(...)`

这是可选光流 static guard。

步骤：

```text
1. 对当前帧全部 keypoints 做 current -> previous LK。
2. 再 previous -> current 做 forward-backward 检查。
3. 保留 fb_error <= ORB_SLAM2_FLOW_GUARD_FB_MAX_PX。
4. 从非 Active、R>=ORB_SLAM2_FLOW_GUARD_STATIC_RELIABILITY、非边界点中采样静态流。
5. 若静态样本数 >= ORB_SLAM2_FLOW_GUARD_MIN_STATIC_SAMPLES，计算静态主流中值。
6. 每个点 residual = ||flow_i - median_static_flow||。
```

公式：

```text
flow_i = x_{t-1,i} - x_{t,i}
flow_static = median({flow_i | static reliable})
residual_i = ||flow_i - flow_static||_2
```

在 `FilterKeyPointsByStateMask` 中：

```text
residual_i > ORB_SLAM2_FLOW_GUARD_MAX_RESIDUAL_PX -> 不救回
```

#### `GrabImageRGBD(...)`

流程：

```text
RGB -> gray
Depth -> CV_32F meters
Frame(gray, depth, timestamp)
if stateMask available:
  Frame::SetSemanticStatesFromMask(...)
  optional ComputeStaticFlowResiduals(...)
  Frame::FilterKeyPointsByStateMask(...)
  AccumulateSemanticSupportStats()
Track()
save current gray for next flow guard
```

#### `StereoInitialization()`

RGB-D 初始化时创建第一关键帧和初始地图点。

新增语义门控：

```text
if z_i > 0 and IsKeypointMapEligible(i):
  X_i = UnprojectStereo(i)
  create MapPoint
```

#### `NeedNewKeyFrame()`

近点统计时只统计语义准入点：

```text
if depth_i in (0, mThDepth)
and IsKeypointMapEligible(i):
  count tracked / non-tracked close points
```

关键帧触发仍沿用 ORB-SLAM2 逻辑：

```text
c1a: 距离上个关键帧超过 mMaxFrames
c1b: 超过 mMinFrames 且 LocalMapping 空闲
c1c: 跟踪弱或需要插入近点
c2: 当前内点少于参考关键帧的一定比例，且内点数 > 15
```

新增可调参数：

```text
ORB_SLAM2_KF_CLOSE_TRACKED_MIN = 100
ORB_SLAM2_KF_CLOSE_NONTRACKED_MIN = 70
ORB_SLAM2_KF_REF_RATIO = 0.75
```

#### `CreateNewKeyFrame()`

按深度排序 close points，并只允许语义准入点创建 MapPoint。

规则：

```text
vDepthIdx = {(z_i, i) | z_i>0 and eligible_i}
sort by z_i ascending
if no MapPoint or Observations()<1:
  if not HasNearbyStableMapPoint(i, X_i):
    create MapPoint
```

可选限制：

```text
ORB_SLAM2_MAX_NEW_MAPPOINTS_PER_KF=0 表示不限制
```

### 6.6 KeyFrame

文件：

```text
include/KeyFrame.h
src/KeyFrame.cc
```

关键改动：

```text
KeyFrame(Frame &F, ...):
  复制 F.mvSemanticStates
  复制 F.mvSemanticReliability
  复制 F.mvSemanticObjectIds
  复制 F.mvBoundaryFlags
```

因此语义信息会从当前帧固化到关键帧，供 MapPoint 观测、BA 和地图统计使用。

标准方法职责：

| 方法 | 作用 |
|---|---|
| `ComputeBoW()` | 将 ORB 描述子转成 DBoW2 BowVector/FeatureVector。 |
| `SetPose/GetPose/GetPoseInverse` | 设置/读取关键帧 SE(3) 位姿。 |
| `UpdateConnections()` | 根据共享 MapPoint 更新 covisibility graph。 |
| `AddMapPoint/EraseMapPointMatch/ReplaceMapPointMatch` | 管理 keypoint 到 MapPoint 的关联。 |
| `TrackedMapPoints(minObs)` | 统计被足够观测的地图点数量。 |
| `GetFeaturesInArea(...)` | 网格加速邻域搜索。 |
| `UnprojectStereo(i)` | 用关键帧深度反投影。 |
| `SetBadFlag()` | 删除冗余关键帧并维护 spanning tree。 |

### 6.7 MapPoint 生命周期

文件：

```text
include/MapPoint.h
src/MapPoint.cc
```

生命周期状态：

```text
CANDIDATE = 0
STABLE    = 1
VOLATILE  = 2
RETIRED   = 3
```

核心字段：

```text
mfLifecycleConfidence
mfStaticEvidence
mfRiskEvidence
mnConsecutiveRiskObs
mnLifecycleUpdates
mOwnerObjId
mmObjectRiskEvidence[object_id]
mmObjectStaticEvidence[object_id]
```

#### 6.7.1 `AddObservation(pKF, idx)`

新增行为：

```text
semanticState = pKF->mvSemanticStates[idx]
R = SemanticReliabilityForKeypoint(...)
ApplyLifecycleEvidenceUnlocked(semanticState, R)
UpdateObjectEvidence(object_id, semanticState, R)
UpdateOwnerObjectIdUnlocked(object_id)
ApplyObjectSharedEvidenceUnlocked()
```

#### 6.7.2 `ApplyLifecycleEvidenceUnlocked(...)`

可靠性回退：

```text
if R < 0:
  R = ReliabilityFromSemanticState(state)
R = clip(R,0,1)
```

风险连续计数：

```text
Background/Anchor: mnConsecutiveRiskObs = max(0, count-1)
Movable-static:    mnConsecutiveRiskObs = min(count+1, 10)
Active-dynamic:    mnConsecutiveRiskObs = min(count+2, 10)
```

EMA：

```text
alpha_conf = 0.80
C_t = clip(alpha_conf*C_{t-1} + (1-alpha_conf)*R_t, 0, 1)

E_static_t = clip(0.85*E_static_{t-1} + 0.15*R_t, 0, 1)
E_risk_t   = clip(0.85*E_risk_{t-1}   + 0.15*(1-R_t), 0, 1)
```

#### 6.7.3 `UpdateObjectEvidence(...)`

对象共享风险：

```text
riskTarget = 1 - R
if state == Active-dynamic:
  riskTarget = max(riskTarget, 0.85)
elif state == Movable-static:
  riskTarget = max(riskTarget, 0.45)

staticTarget = R
alpha_obj = ORB_SLAM2_OBJECT_EVIDENCE_KEEP, default 0.90

ObjRisk_t = clip(alpha_obj*ObjRisk_{t-1} + (1-alpha_obj)*riskTarget, 0, 1)
ObjStatic_t = clip(alpha_obj*ObjStatic_{t-1} + (1-alpha_obj)*staticTarget, 0, 1)
```

#### 6.7.4 `ApplyObjectSharedEvidenceUnlocked()`

当同一 object track 的共享风险足够高：

```text
if ObjRisk >= ORB_SLAM2_OBJECT_SHARED_RISK_THRESHOLD:
  influence = ORB_SLAM2_OBJECT_SHARED_RISK_INFLUENCE
  E_risk = max(E_risk, ObjRisk*influence + E_risk*(1-influence))
  C = (1-influence)*C + influence*(1-ObjRisk)
```

默认：

```text
threshold = 0.72
influence = 0.20
```

若：

```text
ObjRisk > 0.82
```

则额外增加连续风险计数。

#### 6.7.5 状态转移方法

`PromoteToStable()`：

```text
state = STABLE
C = max(C, 0.75)
mnConsecutiveRiskObs = min(count, 1)
```

`DemoteToVolatile()`：

```text
state = VOLATILE
C = min(C, 0.58)
mnConsecutiveRiskObs = max(count, 1)
```

`DemoteToCandidate()`：

```text
state = CANDIDATE
C = min(C, 0.60)
```

`Retire()`：

```text
SetBadFlag()
state = RETIRED
从所有 KeyFrame observation 中删除
从 Map 中 erase
```

#### 6.7.6 判断规则

`ShouldPromoteToStable(pointAge, promotionObs, foundRatio)`：

```text
state == CANDIDATE
pointAge >= 2
nObs >= promotionObs
foundRatio >= 0.35
mnLifecycleUpdates >= 3
C >= 0.72
E_static > E_risk + 0.10
mnConsecutiveRiskObs == 0
```

`ShouldRetireCandidate(pointAge, minObs, foundRatio)`：

```text
foundRatio < 0.25
or pointAge >= 3 and nObs <= minObs and C < 0.55
or pointAge >= 5 and (C < 0.45 or E_risk > 0.72)
or pointAge >= 7
```

`ShouldDemoteStable(foundRatio)`：

```text
weakPersistence = C < 0.58
objectSharedRisk = ObjRisk >= 0.72
persistentRisk = countRisk >= 2
                 or E_risk > E_static + 0.08
                 or objectSharedRisk
trackingWeakness = foundRatio < 0.30

demote = weakPersistence and (persistentRisk or trackingWeakness)
```

`ShouldRetireStable(foundRatio)`：

```text
foundRatio < 0.12
or C < 0.30 and countRisk >= 3
or foundRatio < 0.20 and E_risk > 0.75
```

`ShouldRecoverVolatile(foundRatio)`：

```text
state == VOLATILE
foundRatio >= 0.45
C >= 0.68
E_static > E_risk + 0.08
countRisk == 0
```

`ShouldRetireVolatile(foundRatio)`：

```text
foundRatio < 0.20
or C < 0.35
or E_risk > 0.78
or countRisk >= 5
```

### 6.8 LocalMapping

文件：

```text
include/LocalMapping.h
src/LocalMapping.cc
```

主要方法：

| 方法 | 作用 |
|---|---|
| `Run()` | Local Mapping 主线程循环。新增 `ReviewObservedMapPoints()`。 |
| `ProcessNewKeyFrame()` | 计算 BoW、把当前 KF 中已有 MapPoint 添加观测、更新共视图。 |
| `ReviewObservedMapPoints()` | 检查 stable MapPoint 是否应 retire 或 demote 到 volatile。 |
| `MapPointCulling()` | 对 recent added MapPoint 做 candidate/volatile 生命周期检查。 |
| `CreateNewMapPoints()` | 邻接关键帧匹配、三角化、语义门控和重复点过滤。 |
| `SearchInNeighbors()` | 与邻接关键帧融合重复点。 |
| `ComputeF12(pKF1,pKF2)` | 计算两关键帧之间 Fundamental Matrix。 |
| `KeyFrameCulling()` | 剔除冗余关键帧。 |

#### 6.8.1 `MapPointCulling()`

对 `mlpRecentAddedMapPoints`：

```text
if pMP bad: erase from recent list
elif ShouldRetireCandidate: pMP.Retire()
elif ShouldPromoteToStable: pMP.PromoteToStable()
elif pMP IsVolatile:
  if ShouldRetireVolatile: Retire
  elif ShouldRecoverVolatile: PromoteToStable
```

#### 6.8.2 `ReviewObservedMapPoints()`

对当前关键帧观测到的 stable 点：

```text
if ShouldRetireStable(foundRatio):
  Retire()
elif ShouldDemoteStable(foundRatio):
  DemoteToVolatile()
  push into mlpRecentAddedMapPoints for later review
```

#### 6.8.3 `CreateNewMapPoints()`

先找 covisible neighbors，然后用 epipolar 约束匹配。

Fundamental Matrix：

```text
R_12 = R_1w R_2w^T
t_12 = -R_1w R_2w^T t_2w + t_1w
F_12 = K_1^{-T} [t_12]_x R_12 K_2^{-1}
```

语义准入：

```text
idx1 and idx2 must both satisfy:
  not Active-dynamic
  R >= birth_threshold
  not near semantic boundary
```

三角化 DLT：

```text
A =
[ x1*Tcw1.row(2) - Tcw1.row(0)
  y1*Tcw1.row(2) - Tcw1.row(1)
  x2*Tcw2.row(2) - Tcw2.row(0)
  y2*Tcw2.row(2) - Tcw2.row(1) ]

X_h = right_singular_vector(A, smallest singular value)
X = X_h[0:3] / X_h[3]
```

重投影检查：

单目观测：

```text
err^2 = (u_hat-u)^2 + (v_hat-v)^2
err^2 <= 5.991 * sigma_level^2
```

RGB-D/stereo 观测：

```text
err^2 = (u_hat-u)^2 + (v_hat-v)^2 + (u_r_hat-u_r)^2
err^2 <= 7.8 * sigma_level^2
```

尺度一致性：

```text
ratioDist = dist2 / dist1
ratioOctave = scaleFactor(level1) / scaleFactor(level2)

ratioDist*ratioFactor >= ratioOctave
and ratioDist <= ratioOctave*ratioFactor
```

重复点检查与 Tracking 中相同：邻域 stable 点描述子距离和世界距离过近则不创建。

### 6.9 Optimizer

文件：

```text
include/Optimizer.h
src/Optimizer.cc
```

新增权重：

#### `SemanticObservationWeight(...)`

```text
w_sem = ORB_SLAM2_OBS_WEIGHT_MIN
        + (1 - ORB_SLAM2_OBS_WEIGHT_MIN) * R_i
```

#### `LifecycleObservationWeight(pMP)`

Candidate：

```text
w_life = candidate_min + (candidate_max - candidate_min) * C
candidate_min default 0.35
candidate_max default 0.80
```

Stable：

```text
w_life = 0.85 + 0.15*C
```

Volatile：

```text
w_life = volatile_min + (volatile_max - volatile_min) * C
volatile_min default 0.15
volatile_max default 0.55
```

#### `MakeMonoInformation(...)` / `MakeStereoInformation(...)`

单目边：

```text
Omega = invSigma2 * w_sem * w_life * I_2
```

RGB-D/stereo 边：

```text
Omega = invSigma2 * w_sem * w_life * I_3
```

注意：`PoseOptimization(Frame*)` 中 `applyLifecycleWeight=false`，因此当前帧跟踪位姿优化只用语义可靠性权重，不叠加 MapPoint 生命周期权重，避免 candidate 点过度影响当前跟踪稳定性。

BA 目标：

```text
min_{T_i, X_j} sum_{(i,j)}
  rho( e_ij^T Omega'_ij e_ij )

Omega'_ij = w_sem(i,j) * w_life(j) * Omega_ij
```

投影残差：

```text
e_ij = u_ij - pi(T_i X_j)
```

RGB-D/stereo 残差：

```text
e_ij = [u-u_hat, v-v_hat, u_r-u_r_hat]^T
u_r_hat = u_hat - bf / z
```

Huber 阈值：

```text
2D: sqrt(5.99)
3D: sqrt(7.815)
```

### 6.10 Map

文件：

```text
include/Map.h
src/Map.cc
```

新增统计：

```text
SemanticMapStats:
  totalMapPoints
  candidateMapPoints
  stableMapPoints
  volatileMapPoints
  retiredMapPoints
  objectOwnedMapPoints
  mixedObjectMapPoints
  keyFrames
  semanticObservations
  activeDynamicObservations
  movableStaticObservations
  anchorStaticObservations
  backgroundObservations
  lowReliabilityObservations
  boundaryObservations
  meanObservationReliability
  stableRatio
  volatileRatio
  retiredEventRatio
  promotionEventRatio
  objectOwnershipRatio
  dynamicContaminationProxy
  lifecycle event counters
```

公式：

```text
meanObservationReliability =
  sum R_obs / semanticObservations

dynamicContaminationProxy =
  (# observations with state=Active-dynamic or R<0.35) / semanticObservations

stableRatio =
  stableMapPoints / totalMapPoints

volatileRatio =
  volatileMapPoints / totalMapPoints

objectOwnershipRatio =
  objectOwnedMapPoints / totalMapPoints

retiredEventRatio =
  retiredEvents / (totalMapPoints + retiredEvents)

promotionEventRatio =
  candidatePromotedToStable /
  (candidatePromotedToStable + candidateDemotedToVolatile + retiredFromCandidate + candidateMapPoints)
```

`SaveSemanticMapStats(filename)` 会写出 CSV，`System::Shutdown()` 默认保存到运行目录下：

```text
SemanticMapStats.csv
```

## 7. ORB-SLAM2 原始核心模块简表

这些模块大多沿用原始 ORB-SLAM2，但会被语义字段间接影响。

| 模块 | 关键方法 | 当前职责 |
|---|---|---|
| `ORBextractor` | `operator()`, `ComputePyramid`, `ComputeKeyPointsOctTree` | 构建图像金字塔，提取 FAST/ORB 特征和描述子。 |
| `ORBmatcher` | `SearchByProjection`, `SearchByBoW`, `SearchForTriangulation`, `Fuse`, `DescriptorDistance`, `CheckDistEpipolarLine` | 投影匹配、BoW 匹配、三角化匹配、重复点融合、Hamming 距离和极线约束。 |
| `Initializer` | `Initialize`, `FindHomography`, `FindFundamental` | 单目初始化，RGB-D 主线较少使用。 |
| `PnPsolver` | EPnP/RANSAC 相关方法 | 重定位时由 2D-3D 匹配估计当前帧位姿。 |
| `Sim3Solver` | `iterate`, `ComputeSim3`, `CheckInliers` | 回环检测时估计 Sim3 约束。 |
| `KeyFrameDatabase` | `add`, `erase`, `DetectLoopCandidates`, `DetectRelocalizationCandidates` | DBoW2 倒排索引，用于回环候选和重定位候选。 |
| `LoopClosing` | `Run`, `DetectLoop`, `ComputeSim3`, `CorrectLoop`, `RunGlobalBundleAdjustment` | 回环检测、Sim3 校正、Essential Graph 优化、Global BA。 |
| `FrameDrawer` / `MapDrawer` / `Viewer` | `DrawFrame`, `DrawMapPoints`, `Run` | 可视化当前帧、地图点、相机轨迹。 |
| `Converter` | `toDescriptorVector`, `toSE3Quat`, `toCvMat`, `toQuaternion` | OpenCV、Eigen、g2o 数据类型转换。 |

常用几何公式：

```text
投影：
pi([X,Y,Z]^T) = [fx*X/Z + cx, fy*Y/Z + cy]^T

RGB-D 右目虚拟坐标：
u_r = u - bf / z

极线约束：
l_2 = F_12 x_1
d^2 = (x_2^T l_2)^2 / (l_{2x}^2 + l_{2y}^2)
通过条件：d^2 < 3.84 * sigma_level^2

ORB 描述子距离：
d_H(a,b) = Hamming(a,b)
```

## 8. 当前方法的分层策略

### 8.1 三态标签负责“路由”

```text
Active-dynamic:
  默认从前端特征集合中硬过滤。

Movable-static:
  可保留为当前帧几何支撑，但默认难以通过地图点出生门槛。

Background / Anchor-static:
  作为主要静态约束来源，但靠近动态/可移动边界时也会被 birth guard 拦截。
```

### 8.2 连续可靠性负责“权重”

可靠性传播链：

```text
YOLO 对象风险 -> pixel reliability mask
  -> Frame keypoint reliability
  -> Optimizer observation information weight
  -> MapPoint lifecycle confidence/static/risk evidence
  -> BA lifecycle weight and map culling
```

### 8.3 track_id 负责“对象级风险共享”

```text
track_id_mask pixel value = object track_id + 1
Frame sample -> KeyFrame copy -> MapPoint owner object id
same object id -> shared risk evidence
```

若某个 object track 多次高风险，该对象上的 MapPoint 会整体更难转 stable，也更容易降为 volatile 或 retired。

## 9. 输出文件含义

### 9.1 在线 YOLO 输出

```text
datasets/intermediate/live_yolo_state_masks/<dataset>_live_<timestamp>/
  state_masks/
  reliability_masks/
  track_id_masks/
  state_masks_preview/       # 可选
  yolo_live.log
  track_observations.csv
  track_summary.json
```

`track_observations.csv` 记录每帧每个对象：

```text
track_id, class, confidence, state,
association_confidence,
motion_support,
move_score, geometry_score,
risk, reliability,
bbox, median_depth, depth_mad,
observation_kind=detection/shadow
```

`track_summary.json` 记录参数、公式、统计、每条 track 最终状态。

### 9.2 ORB-SLAM2 输出

```text
results/<seq>/<timestamp>/
  CameraTrajectory.txt
  KeyFrameTrajectory.txt
  orbslam2.log
  SemanticMapStats.csv
```

`SemanticMapStats.csv` 用于实验表格中的地图质量代理指标。

### 9.3 重复评估输出

```text
results/<seq>/repeat_yolo_live_<timestamp>/
  ate_repeat_yolo_live_summary.csv
  ate_repeat_yolo_live_summary.txt
  failed_runs.csv
  run_i.log
  eval_i.log
  live_masks/run_i/
```

## 10. 当前主线的论文式方法概括

可以把当前系统概括为三个连续层：

```text
1. 对象级语义-运动三态可靠性记忆
   YOLO instance -> track association -> motion/geometry/risk -> Active/Movable/Static

2. 特征级分层约束路由
   Active hard suppression + Static Support Guard + continuous observation weighting

3. 地图点准入和生命周期证据累计
   birth gate + candidate/stable/volatile/retired + object shared risk + BA lifecycle weight
```

统一优化目标可写为：

```text
min_{T_i, X_j}
sum_{(i,j)}
rho(
  e_ij^T
  [ w_sem(i,j) * w_life(j) * Omega_ij ]
  e_ij
)
```

其中：

```text
w_sem(i,j) = w_min + (1-w_min)*R_ij

w_life(j) =
  candidate_min + (candidate_max-candidate_min)*C_j, if candidate
  0.85 + 0.15*C_j,                            if stable
  volatile_min + (volatile_max-volatile_min)*C_j, if volatile
```

地图点出生：

```text
birth_i = 1,
if state_i != Active-dynamic
and R_i >= 0.70
and boundary_i = 0
and no nearby stable duplicate
```

生命周期更新：

```text
C_j(t) = 0.80*C_j(t-1) + 0.20*R_t
E_static_j(t) = 0.85*E_static_j(t-1) + 0.15*R_t
E_risk_j(t) = 0.85*E_risk_j(t-1) + 0.15*(1-R_t)
```

这条主线的关键不是“检测到动态物体就全部删除”，而是：

```text
动态区域要抑制；
但不能破坏 SLAM 当前帧需要的静态几何支撑；
长期地图只允许经过可靠性和生命周期验证的点留下。
```

