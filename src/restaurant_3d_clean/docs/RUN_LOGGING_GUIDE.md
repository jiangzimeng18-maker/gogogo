# 2026 餐厅赛项运行日志与轨迹复盘

这套系统从一键脚本开始执行时就保存 launcher 输出；ROS 流程真正启动后，再持续记录“时间—地点—动作”，并在结束时自动生成可直接打开的 HTML 报告。日志统一放在当前实际 `restaurant_2026_ws/logs/` 下；部署脚本只替换 `src/` 和 `scripts/`，不会删除历史运行数据。

## 1. 统一坐标

所有对人展示、路线标注和问题复盘统一使用 `field` 坐标：

- 场地左下角是 `(0, 0)`；
- 向右是 `+x`，向上是 `+y`；
- 单位为米，3 m × 3 m 场地右上角是 `(3, 3)`；
- 人工配置和日志航向统一使用 `0–360°`：`0` 朝右、`90` 朝上、`180` 朝左、`270` 朝下。

ROS 原生 `map` 位姿只作为底层诊断列保留。记录器从路线配置读取唯一 `reference_points/route_points`，并只从当前地图配套的 `<地图名>.field.yaml` 读取 `field_origin_in_map`；报告、最近路线点和越界判断全部基于 `field`。版本 10 的 `metadata.json` 保存五个物品基准点、每个解析后的绝对目标、`yaw_deg`、可选 `do`、解析后的 `task_ref`、逐点容差和逐点 `timeout_s`，以及本次原始 rosbag、定位摘要和进程负载的文件名/话题表。CSV 的航向统一输出 `0–360°`。

## 2. 自动保存位置

工作空间可位于 `~/restaurant_2026_ws`，也可嵌套在 `~/new_restaurant/restaurant_2026_ws` 等其他目录；记录器根据自身实际路径定位工作空间，不写死主目录。Git 只跟踪空的 `logs/.gitkeep`，实际日志仍被忽略。

一键脚本开始执行后立即创建 launcher 日志，因此地图缺失、参数检查或编译失败也有记录。完整任务和仅导航 launch 成功启动前，一键脚本会先原子分配唯一运行目录，再把同一个绝对路径同时传给 CSV 记录器和 rosbag；两者不会再通过启动先后猜测 `LATEST`：

```text
<实际工作空间>/logs/restaurant_2026_runs/
├── launcher_<UTC时间>_<PID>.log  # 地图检查、依赖、编译和 roslaunch 终端输出
├── LATEST                        # 最新 ROS 运行编号
├── latest                        # 最新 ROS 运行软链接
└── <run_id>/
    ├── metadata.json             # 坐标、路线、地图/sidecar/配置哈希和 Git 状态
    ├── trajectory.csv            # 固定频率的时间、位姿、速度命令和当前动作
    ├── events.csv                # 导航、停车模拟、Tag 对齐、机械臂、失败等离散事件
    ├── rosout.csv                # 本次运行期间所有 ROS 节点的日志消息
    ├── localization_diagnostics.csv # 5Hz 雷达/轮速/AMCL/粒子云/map→odom 摘要
    ├── process_cpu.csv           # 1Hz 整机与逐进程 CPU、RSS、负载和可用内存
    ├── navigation_diagnostics.bag  # 原始定位、/initialpose、速度、导航状态与 ROS 日志
    ├── segment_test_motion.csv     # 仅 5.3→6.1 专项：原始频率命令与左右轮速
    ├── segment_test_scan_frames.csv # 仅专项：每帧停后标记和 scan-map 分数
    ├── segment_test_summary.yaml   # 仅专项：PASS/FAIL、刹停、修正和总耗时
    ├── summary.json              # 结束状态、时长、采样里程和异常计数
    └── run_report.html           # 自动生成的时间—地点—动作报告
```

`LATEST` 和 `latest` 指向最新一次 ROS 运行。系统不自动删除旧日志；需要清理时必须人工确认具体 `run_id` 或 launcher 文件，不能删除整个工作空间 `logs/`。

`run.sh vision-arm` 也在同一根目录分配带 `vision_arm` 的独立 `run_id`，但它不启动雷达、地图、导航记录器或 rosbag，因此目录内容专用于一次视觉动作：自动选目标阶段的 `target_selection.csv`、`events.csv`、`vision_samples.csv`、`motion.csv`、`tag_stream.csv` 和最终 `summary.yaml`。前者逐帧保存原始 ID、帧年龄、拒绝原因与连续计数；`events.csv` 记录 `LIDAR_SKIPPED`，`summary.yaml` 的 `alignment_policy` 明确保存雷达门禁关闭、轮式里程计仍为必需，同时保存自动选择到的 Tag/物体、对准结果、机械臂解析路径以及成功或拒绝原因。节点结束后 roslaunch 自动关闭，不会生成仍需人工封口的 `.bag.active`。

## 3. 每个采样点记录什么

默认每秒记录 5 次，`trajectory.csv` 的主要列为：

| 列 | 含义 |
| --- | --- |
| `utc_time`、`elapsed_s` | 绝对 UTC 时间和本次运行经过时间。 |
| `field_x/y/field_yaw_deg` | 左下角原点坐标中的实际机器人位姿，航向为 `0–360°`。 |
| `nearest_point`、`nearest_point_distance_m` | 当时距离最近的比赛路线点及距离。 |
| `event_type`、`point`、`action` | 当时正在执行的阶段、目标点和动作。 |
| `cmd_linear_x_mps`、`cmd_angular_z_rps` | 最近收到的底盘线速度与角速度命令。 |
| `tf_valid`、`tf_error` | `map → base_footprint` 是否可用及失败原因。 |
| `inside_field` | 机器人是否仍在 `[0,3] × [0,3]` 场地范围内。 |
| `step_distance_m`、`jump_flag` | 相邻采样位移；单步超过 `0.5m` 标记为定位跳变。 |

记录器每秒执行一次 flush 和 `fsync`。即使进程异常退出，通常也只会损失最后不到一秒的数据；此时可能没有 `summary.json` 或自动报告，但 CSV 仍可手工绘制。

### 原始导航证据

`navigation_diagnostics.bag` 不启用压缩，以降低弱电脑的 CPU；写缓冲限制为 `64MB`。它完整保存：

```text
/scan  /scan_filtered  /imu/data  /wheel_odom  /robot_pose_ekf/odom_combined
/amcl_pose  /particlecloud  /tf  /tf_static  /cmd_vel
/move_base/status  /move_base/feedback  /move_base/result  /rosout_agg
```

`/scan_filtered` 已按 `/imu/data/angular_velocity.z` 逐束补偿旋转，并统一到扫描中点，因此其 `time_increment=0`；原始束时间只在 `/scan` 中保留。`rosout_agg` 使用纯 ASCII 结构化事件，避免 C++ locale 把中文替换成问号：`IMU_DESKEW_OK` 记录总旋转、最大单束修正、最大 IMU 间隔、重采样冲突及累计发布/等待/丢帧数；`IMU_DESKEW_DEGRADED` 表示 `0.05～0.08s` 的稀疏区间已插值但没有丢帧；只有 `IMU_DESKEW_DROP` 才表示该过滤帧被拒绝。程序先等待最多 `0.12s` 让末端 IMU 追上，仍不满足 frame、时间覆盖、`0.08s` 间隔或旋转量门禁时才丢帧，不会用未补偿数据继续导航。

CSV 记录器收到 `ROUTE_END/FAIL` 或专项 `SEGMENT_TEST_PASS/SEGMENT_TEST_FAIL` 后会封口并生成报告。普通正式任务的 rosbag 会继续保存到操作者正常停止整套 launch；专项任务则由 required 测试节点在持续发布零速并等待记录器封口后自动退出 roslaunch。分析前必须确认 bag 已写完索引；不要复制仍在增长的 `.bag.active`。

### 快速定位与负载摘要

`localization_diagnostics.csv` 以 5Hz 保存过滤雷达时间戳/年龄/有效束数/最小最大距离、轮式里程计位姿与速度、AMCL 位姿及协方差标准差、粒子数量/均值/离散度，以及 `map → odom_combined` 的位姿、年龄和 TF 错误。某一消息尚未到达或含无效数值时对应单元格留空，不能用上一帧伪装成新数据。

`process_cpu.csv` 以 1Hz 保存整机 CPU、`load1/5/15`、可用内存，并分别统计完整任务、仅导航、AMCL、`move_base`、雷达、雷达过滤、底盘驱动、两级里程计、RViz、运行记录器和 rosbag 的 CPU/RSS。同一标签有多个进程时 CPU 与 RSS 求和；`100%` 约表示占满一个 CPU 核。首个 CPU 样本没有时间差，百分比留空是正常现象。

正式 `run.sh`/`mapping.sh` 强制使用 `C.UTF-8`，因此终端、launcher 日志和 rosout 中的中文诊断应保持一致。配置类错误同时保留 ASCII 结构化键值；即使复制日志的软件字体或编码异常，也可依靠 `code`、`parameter`、`failed_parameters`、`actual`、`required` 等字段定位。机械臂路径插值错误会进一步记录动作下标/名称、起始参数、样本编号和 XYZ，禁止只留下笼统的 `parameter validation`。

## 4. 动作事件

流程节点通过 `/restaurant_run/event` 发布结构化事件。常见类型：

| 类型 | 含义 |
| --- | --- |
| `PRECHECK_START/END` | 依赖、地图、定位和路线预检。 |
| `WAIT_START`、`ROUTE_START/END` | 等待开始、正式开始和正常结束。 |
| `NAV_START/END` | 开始导航到某点，以及成功、超时或规划失败。 |
| `NAV_TOLERANCE` | 本次目标实际写入 TEB 的位置/航向容差与速度上限。 |
| `LOCALIZATION_REFRESH_START/SAMPLE/END` | 动作点停车后的 AMCL 无运动更新次数、协方差和结果。 |
| `ACTION_POSE_SETTLE/VERIFIED/ERROR/RETRY` | 动作点稳定、最终逐点容差复核及有限重试。 |
| `NAV_RECOVERY_START/REFRESH/RETRY` | `move_base` 失败后的清图、新雷达等待和同目标重试。 |
| `NAV_RECOVERY_BACKOFF_START/END` | 完整模式受保护短退的距离与结果。 |
| `NAV_RECOVERY_BACKTRACK_START/END` | 返回更早已成功路线点；不会重复该点的 `do`。 |
| `NAV_STALL_DETECTED` | 连续无明显位置/航向进展达到门限，提前取消本目标并进入自动恢复。 |
| `LOCAL_RELOCALIZATION_TRIGGER` | 可恢复失败已取消当前目标并开始持续零速定位复核。 |
| `SCAN_MAP_SCORE` | 当前/重定位后激光端点的有效束数、截尾平均误差和 5cm 内匹配比例；`phase=stationary_recheck` 是失配后静止 `1s` 取得的新扫描。 |
| `LOCAL_RELOCALIZATION_START/SEARCH_START/SEARCH/SEARCH_GUARD/CANDIDATE/END` | 停稳复核、两级局部搜索、唯一性判定和候选修正量。搜索事件同时记录分阶段耗时、让步回调次数、搜索期间新轮速样本、最大真实轮速及里程计连续性；`SEARCH_GUARD` 明确区分真实运动、硬件消息陈旧、静态地图变化和安全确认。 |
| `LOCAL_RELOCALIZATION_POSE_WRITE` | `/initialpose` 是否实际发布。发布前必须取得一帧严格晚于搜索/回滚决策开始的新鲜零轮速，并记录 `confirmed_wheel_stamp_s`；发布后仍需连续新雷达验收。 |
| `LOCALIZATION_ANCHOR_UPDATED` | 当前 scan-map 已验证，保存同时刻 map/odom 雷达位姿作为后续连续预测锚点。 |
| `LOCAL_RELOCALIZATION_ANCHOR_START/REJECTED` | 当前 AMCL 两级搜索失败后启用可信锚点预测，或因锚点过旧/分歧超限而拒绝。 |
| `NAV_ARRIVAL_RELOCALIZED` | 普通点到站复核修正了定位；`details` 会写修正次数以及重走目标或触发有限上限。 |
| `NAV_ARRIVAL_RELOCALIZATION_ACCEPTED` | 第二次已验证修正后仍满足当前普通点容差，更新可信锚点并继续路线。 |
| `AUTO_ROUTE_SKIP`、`ACTION_SKIP` | 定位可信但当前目标在有限尝试内不可达，自动跳过目标及其动作。 |
| `AUTO_SAFE_STOP` | scan-map 无法证明定位安全、真实运动保护触发或最终返航无法继续。 |
| `FAULT_HOLD` | 不可安全继续时持续停车；节点和 launch 仍在线。 |
| `ARM_POSE_COMPENSATION/ERROR` | 由实际底盘位姿计算出的机械臂左/前平面补偿，或超限拒绝原因。 |
| `ACTION_START/END` | 仅导航模式的停车模拟动作或完整任务的高层动作。 |
| `ALIGN_START/END` | AprilTag 对齐。 |
| `VISION_HANDOFF_ACCEPTED/FALLBACK` | 准备点是否把地图末段交给视觉，以及当前中心已可达、可在运动包络内调整或回退地图的原因。 |
| `VISION_NAV_ALIGNMENT_REQUIRED/ACCEPTED` | 当前物体中心相对 YAML 标称中心的左右/前后误差，以及最终停车多帧复核后是否进入底盘对中窗口。随后查看 `VISION_ARM_RESIDUAL_APPLIED`，确认该中心残差转换成了多少 task-frame x/y 偏移。 |
| `ARM_START/END` | 机械臂服务动作与结果。 |
| `ARM_PHASE` | 抓取的安全半径预旋转、高位前伸和竖直下探阶段。 |
| `ARM_TIMEOUT`、`RECOVER_ABORT` | 机械臂服务超时锁死后终止恢复，防止迟到命令交错。 |
| `NAV_RECOVERY_HOLD/RESUME`、`RECOVER`、`FAIL` | 只用于兼容旧日志；当前比赛状态机不再等待人工 retry。 |

旧日志中的 `FAIL` 和正常 `ROUTE_END` 会让记录器再保留一小段末尾样本，然后关闭文件、写入汇总并生成报告。当前 `FAULT_HOLD` 只更新摘要状态，不关闭记录器；安全停机后的零速度和诊断仍会继续写入，直到正常停止会话或最终完成路线。

### 独立 5Hz 位置流与地图成图

仅导航和完整任务 launch 都会启动两个彼此独立的节点：

1. `restaurant_field_position_publisher.py` 每秒 5 次读取 `map → base_footprint`，转换后广播 `/restaurant_navigation/field_position`；消息类型为 `geometry_msgs/PointStamped`，`point.x/y` 是统一 field 坐标。
2. `restaurant_trajectory_image_recorder.py` 只订阅该位置流和任务事件，拒绝零时间戳、陈旧或未递增的样本并写入 `field_position_5hz.csv`；收到 `ROUTE_END`、`FAIL`、`SEGMENT_TEST_PASS/FAIL` 或 ROS 退出时调用地图绘图脚本生成裁切后的 `trajectory_on_map.svg`。

独立成图目录位于：

```text
<实际工作空间>/logs/restaurant_trajectory_images/<run_id>/
├── field_position_5hz.csv
├── trajectory_on_map.svg
└── metadata.json
```

这条链路不发布 `/cmd_vel` 或导航目标；即使主运行记录器发生问题，也仍能留下 5Hz 的 `x/y` 和地图轨迹证据。

## 5. 查看和重新绘图

运行正常结束后，在小车图形桌面打开最新报告：

```bash
xdg-open ~/restaurant_2026_ws/logs/restaurant_2026_runs/latest/run_report.html
```

如果工作空间位于其他目录，把命令前缀替换为实际路径；也可直接从工作空间根执行：

```bash
xdg-open logs/restaurant_2026_runs/latest/run_report.html
```

报告包含：

1. 场地二维轨迹、路线点、30 秒时间标记和关键动作编号；
2. `field x/y` 随时间变化曲线；
3. 时间—动作状态条；
4. 全部事件的时间、点位、动作和坐标表；
5. 每秒一次的时间—地点—最近路线点—速度命令—动作表；
6. ROS `WARN / ERROR / FATAL` 的时间、节点、消息和源码位置表；
7. TF 丢失、越界和大于 `0.5m` 定位跳变等摘要。

异常断电后如报告缺失，可用现有 CSV 重新生成：

```bash
source ~/restaurant_2026_ws/devel/setup.bash
rosrun restaurant_3d_clean plot_restaurant_run.py \
  ~/restaurant_2026_ws/logs/restaurant_2026_runs/<run_id>
```

先检查原始 bag 是否封口且话题齐全：

```bash
rosbag info ~/restaurant_2026_ws/logs/restaurant_2026_runs/<run_id>/navigation_diagnostics.bag
head -n 3 ~/restaurant_2026_ws/logs/restaurant_2026_runs/<run_id>/localization_diagnostics.csv
head -n 3 ~/restaurant_2026_ws/logs/restaurant_2026_runs/<run_id>/process_cpu.csv
```

### 把任意 n 个点画到真实地图上

`plot_trajectory_on_map.py` 接受 ROS 地图 YAML 和任意数量的有序点，默认用穿过全部输入点的平滑曲线连接：起点为蓝色，随后经过青色、黄色，终点为红色。输出是自包含 SVG，地图图片已经嵌入，复制单个文件即可查看。平滑曲线的控制点长度会受到限制，以减少急转弯处过冲；需要严格查看点间折线时可加 `--straight`。

最简单的调用方式是重复使用 `--point`。本项目默认遵守统一 `field` 坐标；正式运行生成轨迹图时使用当前地图的 `<地图名>.field.yaml` 读取 `field_origin_in_map`：

```bash
source ~/restaurant_2026_ws/devel/setup.bash
rosrun restaurant_3d_clean plot_trajectory_on_map.py \
  ~/restaurant_2026_ws/src/upros_navigation/maps/restaurant_2026.yaml \
  --frame field \
  --field-report ~/restaurant_2026_ws/src/upros_navigation/maps/restaurant_2026.field.yaml \
  --point 0.57,0.55,走廊1 \
  --point 0.57,0.96,走廊2 \
  --point 1.59,0.95,就餐区入口 \
  --output ~/trajectory_route.svg
```

也可准备 CSV：

```csv
field_x,field_y,label
0.57,0.55,走廊1
0.57,0.96,走廊2
1.59,0.95,就餐区入口
```

然后执行：

```bash
rosrun restaurant_3d_clean plot_trajectory_on_map.py \
  ~/restaurant_2026_ws/src/upros_navigation/maps/restaurant_2026.yaml \
  points.csv --frame field \
  --field-report ~/restaurant_2026_ws/src/upros_navigation/maps/restaurant_2026.field.yaml \
  --output trajectory.svg
```

脚本会按列名自动识别现有运行日志中的 `field_x/field_y` 或 `map_x/map_y`，因此可以直接把某次运行的 `trajectory.csv` 叠加到地图。输入 ROS 地图 YAML 且使用 field 坐标时，默认自动寻找同目录同名 `.field.yaml`，也可用 `--field-report` 显式指定；旧 `--route-config` 仅保留为兼容别名。普通的 `x,y` 列配合 ROS 地图时默认按 `field` 解释；直接输入 PGM/PNG/JPG 图片时则默认按图片左上角原点的像素坐标解释。可用 `--frame field|map|pixel` 显式指定，`--hide-labels` 可关闭大量点的标签。高频轨迹建议同时使用 `--hide-points --crop-to-trajectory --hide-legend`，避免密集采样点白边覆盖轨迹，并放大历史地图中的实际运动区域。平滑仅用于可视化，并不代表规划器已经验证曲线沿途净空；涉及安全距离或障碍分析时应同时查看 `--straight` 结果和实际代价地图。

## 6. 从小车拉回本机

在 Windows 仓库根目录执行：

精简后的仓库不再保留独立日志拉取脚本。确认运行已经停止、`navigation_diagnostics.bag` 不再带 `.active` 后，通过 SFTP 或 `scp -r` 复制完整的 `<run_id>/` 目录；不要只复制单个 CSV，也不要覆盖仍在增长的本机同名目录。

若小车上的工作空间也位于嵌套目录，额外指定实际日志根：

```powershell
-RemoteLogRoot /home/bcsh/new_restaurant/restaurant_2026_ws/logs/restaurant_2026_runs
```

脚本先执行网段/TCP 22/BatchMode SSH 分层预检，再复制最新 `launcher_*.log`；如 ROS 记录器已经启动，则读取 `LATEST`，在小车上为该次目录生成 SHA-256 清单，并先下载到本机唯一临时目录。文件数和全部哈希通过后才替换本机同名运行目录：

```text
restaurant_2026_ws/logs/restaurant_2026_runs/<run_id>/
```

因此传输中断、文件遗漏或拉取期间日志仍在变化时，旧的本地运行目录会保持不变，临时半成品会被清理。出现 `LOG_SNAPSHOT_CHANGED` 或 `LOG_SNAPSHOT_MISMATCH` 时，应先停止本轮 ROS 运行、等待日志写盘完成，再重新拉取；不要手工合并两次半成品。

根 `.gitignore` 会忽略工作空间内的 `logs/`，因此运行数据不会上传 GitHub。分析定位突跳时应把整个 `<run_id>/` 目录交给 Codex，至少包含 `navigation_diagnostics.bag`、`localization_diagnostics.csv`、`process_cpu.csv`、`trajectory.csv`、`events.csv`、`rosout.csv`、`metadata.json` 和 `summary.json`；只给截图无法区分雷达、轮式里程计、AMCL 粒子、`map→odom` 修正和 CPU 负载。

如果只有 launcher 日志而没有 `LATEST`/运行目录，表示流程在 ROS 记录器启动前就退出了；常见原因是地图不存在、参数非法、依赖安装或编译失败。此时直接查看最新 `launcher_*.log`。

## 7. 常见问题判断

- `cmd_angular_z_rps` 明显非零，但 `field_yaw_deg` 长时间不变：优先检查底盘编码器、IMU/EKF 和 TF，而不是调 GMapping。
- `jump_flag=True` 或报告中的定位跳变计数增加：检查同一时刻的 TF、雷达、轮式里程计和动作事件。
- `map_odom_x/y/yaw_deg` 单帧突变，而 `wheel_x/y/yaw_deg` 连续：优先判定为 AMCL 对 `map→odom` 的错误修正；再对照该秒粒子离散度和原始雷达。
- 转弯时先在 bag 中积分同一圈 `/imu/data/angular_velocity.z`，再核对 `rosout_agg` 的 `IMU_DESKEW_OK scan_rotation_deg/max_beam_correction_deg/max_imu_gap_s`。`/scan_filtered` 的 `time_increment=0` 是补偿后的预期语义，不是雷达丢失逐束时间；原始值仍在 `/scan`。
- 连续出现 `IMU_DESKEW_DROP` 且 `/scan_filtered` 频率下降：检查 `/imu/data` 是否仍约 `200Hz`、frame 是否为 `imu_link`、扫描窗口内是否存在超过 `0.08s` 的间隔或超过 `0.02s` 的末端外推。单独的 `IMU_DESKEW_DEGRADED` 表示该帧仍已补偿并发布；不得为维持频率而退回未补偿点云。
- 粒子云先分裂到场地对称位置，再出现 `map→odom` 大跳：检查雷达与静态地图不一致、人工搬车后未显式重定位，以及 AMCL 参数是否确实加载。
- `amcl` 或 `rviz` 长时间接近/超过 `100%` 且消息年龄同时增大：才有证据把处理负载列为诱因；单看 RViz 刷新慢不能证明定位已经变慢。
- `tf_valid=False`：该时刻位置未知；不能用上一帧位姿伪装成有效轨迹。
- `inside_field=False`：先核对 `field_origin_in_map`；若标定正确，再判断是否发生定位跑飞。
- 有非零速度命令但位置不变：检查底盘是否执行、串口是否正常和障碍控制是否介入。
- 位置持续变化但速度命令为零：检查里程计漂移、外力推动、定位跳变或其他节点是否直接控制底盘。
- `LOCAL_RELOCALIZATION_SEARCH` 耗时超过 `wheel_odom_stale_timeout_s` 本身不应再造成候选自拒绝：检查 `progress_callbacks` 与 `wheel_samples_during_search` 应持续增加。若 `POSE_WRITE` 报 `fresh_wheel_sample_before_pose_write_timeout`，表示搜索后确实没有收到新的轮速证明，不能靠放宽陈旧门槛继续发布。
