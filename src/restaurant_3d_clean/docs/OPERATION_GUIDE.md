# 2026 RoboCup 餐厅三维清洁赛项

本仓库当前服务于 **2026 餐厅三维清洁挑战**。当前联调基线使用 W2A 底盘、导航、Orbbec/AprilTag 和机械臂，按 YAML 点位与 `do` 依次完成餐具倾倒与收纳、餐余垃圾清理，最后完全返回出发区。完整比赛默认开启视觉精校；只有排障命令 `--no-vision` 才临时关闭。

当前 Git 只保留本赛项及其启动链依赖。其他旧赛项、其他车型和示例代码仍保存在本机 `.ignored/other_competitions/`，该目录已被根 `.gitignore` 忽略，不会提交或上传 GitHub。

## 比赛任务

场地中的物体通过 AprilTag 区分：

- `Tag 2`：泡沫垃圾块，共 2 个；机器人抓取后投入垃圾桶。
- `Tag 1`：杯子，共 2 个；机器人抓取后倾斜杯子倒出内部小柱，再把杯子放入存放位置。

官方比赛顺序是：

1. 机器人从出发区出发并完全进入就餐区。
2. 导航到第 1 个杯子，按已标定机械臂坐标抓取、倾倒并存放。
3. 导航到第 2 个杯子，重复抓取、倾倒和存放。
4. 导航到第 1 个垃圾块，按已标定机械臂坐标抓取后导航到垃圾桶并投放。
5. 对第 2 个垃圾块重复抓取和投放。
6. 完全返回出发区并停止所有机构。

仅导航测试使用单独的 `restaurant_navigation_only` 节点，按当前 YAML 列表逐点执行；允许 0 个或任意数量、任意顺序的合法 `do`，机械动作以停车模拟。完整节点使用相同的自由顺序，并通过 `task_ref` 或最近同类物体推断选择任务对象，详见 [NAVIGATION_ONLY_GUIDE.md](NAVIGATION_ONLY_GUIDE.md)。

带抓取 `do` 的点优先在前一准备点读取 Tag：若 4 帧连续检测证明目标在车头前方且转角安全，就不再让 `move_base` 追动作点，而由视觉把底盘左右、前后对中到 `vision_pick_targets`。远处采用长脉冲和 2 帧快速复核，近处自动切回短脉冲和 4 帧复核。最终停车多帧中值进入配置窗口后，中心残差只作为 `frame: task` 的 x/y 小偏移，整张机械臂路径仍重新通过逆解和软件限位；二维码姿态角不控制机械臂。Tag 不可用或不在车头安全转角内才回退到原地图末段。普通动作点仍会停车稳定并复核最终姿态，必要时有限重发并交给统一的清图、重定位和 `move_base` 重规划恢复，不再假定上一点到当前点是可倒放直线。垃圾桶没有 Tag，底盘在桶外位置完成一次 scan-map 复核后，改用固定航向、odom 和静态桶心几何直进到可投放区域，不让 TEB 在桶前自由转向。

完整模式启动的 RViz 默认全屏：左下角 `Image` 是 `/tag_detections_image`，框线来自 AprilTag 本次实际检测角点，所以会随二维码距离、倾斜和透视实时变化；主地图上的红色短线表示该帧二维码中心及码面横边在 `field` 的投影，青色小点是同一时间戳的相机光心，黄色射线连接相机光心与二维码中心。三者都由检测相机坐标经 TF 变换而来，可直接判断相机外参是否偏移；约 `0.6s` 丢码后自行消失，不参与导航或机械臂控制。按 `F11` 可临时退出全屏；`--no-vision` 模式不会加载空图像面板。

比赛流程不再依赖人工 `/retry`。每个普通路线点停车后都会以激光端点对静态地图做独立评分并刷新一份“已验证 map 位姿 + 同时刻 odom”锚点；连续无进展或导航失败时，程序立即取消目标并持续零速复核。首帧失配后再静止 `1s` 取得停稳扫描，随后才在当前 AMCL 附近做两级局部搜索。若 AMCL 已偏出该范围，再由最近可信锚点叠加连续 odom 预测新的局部搜索中心，不把范围盲目扩大到对称全场。候选仍须唯一、完整车体无碰撞并通过连续新雷达验收。第一次到站修正会重走目标；第二次修正后若当前点容差已经满足则继续路线，否则只允许最后一次重走；需要第三次修正时安全停机，禁止无限重定位。随后才清图和通用恢复。全部有限尝试耗尽但定位可信时自动跳过当前点，最终回家点禁止跳过；不再按连续跳点数量停机。无法证明定位安全、真实运动保护触发或机械臂状态不安全时才停止底盘并进入 `FAULT_HOLD`。当前正式配置以 `route_timeout_s: 0` 关闭整场累计时限；每个路线点由该行 `timeout_s` 单独限制到达时间，`0` 表示取消该点总到达时限。视觉微调的整段总时限也已配置为 `0`，但单批 Tag、Tag 新鲜度、雷达、odom、累计转角、单脉冲和最终停车复核仍有故障看门狗。第一条 `ARM_START` 发出后，不再由路线或视觉移动预算截断当前抓取、倾倒、收纳、投放及安全折叠；机械臂 ROS 服务只保留自身有限故障看门狗，防止服务永久挂起。故障节点不退出，便于日志完整落盘，但不会等待比赛中人工恢复。

## 赛项代码在哪里

核心包位于：

```text
restaurant_2026_ws/src/restaurant_3d_clean/
```

### 核心文件

| 文件/模块 | 作用 |
| --- | --- |
| `src/restaurant_2026.cpp` | 比赛总流程控制器。负责路线恢复、准备点 Tag 提前接管、垃圾桶受保护直进、机械臂任务、动作后退出和返航。编译后节点名为 `restaurant_2026_node`。 |
| `include/restaurant_3d_clean/trash_drop_region.hpp` | 在桶口安全圆内生成投放候选，并把候选偏移交回通用动作表解释器验证。 |
| `src/restaurant_navigation_only.cpp` | 仅导航流程控制器。按官方顺序经过走廊、餐具、餐余垃圾、垃圾桶和返航点；机械动作全部替换为停车 `1s`。 |
| `launch/restaurant_2026.launch` | 一键启动入口。默认启动 W2A 底盘、雷达、IMU、机械臂、导航、相机、图像校正、AprilTag 和比赛流程。 |
| `launch/restaurant_navigation_only.launch` | 仅导航入口。不启动相机或 AprilTag，默认启动自动 field 建系与 `0.5m` 网格 RViz，并等待显式开始服务。 |
| `rviz/restaurant_full.rviz` | 完整比赛 RViz：左下角显示带检测框的相机画面，地图叠加二维码红线。 |
| `scripts/restaurant_tag_rviz_publisher.py` | 只把 AprilTag 位姿投影成短时 field Marker，不控制机器人。 |
| `launch/mapping_session.launch` | 建图入口。启动必要底盘/雷达/IMU、GMapping、5Hz 轻量 RViz、原始 rosbag 和 required 诊断记录器，不启动相机或机械臂。 |
| `scripts/mapping_diagnostics_logger.py` | 用统一时间轴记录激光、里程计、IMU、TF、地图、速度与各关键进程负载，实时输出异常秒点并在退出时生成摘要。 |
| `config/restaurant_2026.yaml` | 视觉提前接管、显式抓取路径、垃圾桶区域投放、搬运/倾倒/存放姿态和杯子倾斜舵机参数。 |
| `config/navigation_route_2026.yaml` | 左下角原点的完整任务/仅导航唯一 `route_points`、每点独立位置/航向容差和 `timeout_s`、六步可选 `do`、可选整场时限开关、完整 footprint 与定位门槛。当前 `route_timeout_s: 0` 表示关闭整场累计时限。文件不再保存外参；地图专属外参只来自哈希绑定的 `maps/<地图名>.field.yaml`。 |
| `config/localization_recovery_2026.yaml` | 停车 scan-map 评分、失配后 `1s` 停稳复核、无进展时间、当前位姿两级搜索、可信 odom 锚点回退、`/initialpose` 协方差与连续验收帧数。完整和仅导航共用。 |
| `config/run_logging_2026.yaml` | 持久化运行日志的采样频率、TF 超时、刷盘间隔和日志根目录。 |
| `config/tags_2026.yaml` | AprilTag 配置。Tag 1/2 均为 `tag36h11`；官方打印图最外黑框为 12 格，而位姿估计边长为中间 8 格，外框 `0.05m` 对应检测尺寸 `0.0333333333m`。 |
| `CMakeLists.txt` | 声明依赖并编译完整任务与仅导航两个节点。 |
| `package.xml` | ROS 包信息与运行依赖，包括 actionlib、apriltag_ros、move_base、TF、geometry_msgs、std_srvs 和 upros_message。 |

包内只保留当前比赛使用的两个 C++ 流程节点和三个 launch；早期三维清洁流程已移入本机 `.ignored/other_competitions/`，不会参与构建或部署。

## 本赛项实际使用的模块

### `restaurant_3d_clean`

比赛业务层。它不直接驱动串口或舵机，而是调用下层 ROS topic、service 和 action，把导航、识别与机械臂动作组合成完整得分流程。

### `upros_bringup`

机器人整机启动层。`bringup_w2a.launch` 会启动或加载：

- `zoo_bringup`：W2A 底盘和硬件通信；
- `zoo_description`：W2A 机器人模型；
- `bluesea2`：激光雷达；
- `handsfree_ros_imu`：IMU；
- `orbbec_camera`：可选 Orbbec 深度相机，默认不启动；
- `upros_arm`：机械臂控制服务；
- `upros_odometry`：里程计/姿态融合；
- 机器人本体、雷达、IMU、相机、机械臂等 TF 静态变换。

W2A 建图时，`zoo_bringup` 的 `wheel_odom` 由轮子编码器积分得到，`robot_pose_ekf` 再将它与 `/imu/data` 独立融合并发布 `odom_combined -> base_footprint` TF，GMapping 使用这条 TF；`/odom` 是融合结果消息桥。不要把未启动或未稳定的 IMU 直接当作轮式里程计姿态；启动脚本会在放行操控前检查这条输入链。

### `upros_navigation`

导航层。`navigation.launch` 会启动：

- 地图服务器 `map_server`；
- AMCL 定位；
- `move_base` 全局与局部导航；
- 雷达数据过滤节点。

比赛总流程通过 `move_base` Action 发送地图坐标目标点。正式导航和固定地图标定把雷达有效量程统一限制为 `4.5m`。过滤器缓存约 `200Hz` 的 `/imu/data`，按每束 `time_increment` 对 z 角速度插值积分，将点束逐个旋转到扫描中点并重采样；输出 `/scan_filtered` 是中点时刻快照，原始 `/scan` 不改写。这只补偿旋转，不补偿底盘平移。scan 回调允许排队 `0.12s` 等末端 IMU；`0.05～0.08s` 的偶发调度空洞会插值并记录降级告警，超过 `0.08s` 或外推超过 `0.02s` 才丢帧并让现有新鲜度门禁停车，不能悄悄使用未补偿点云。AMCL 每次最多使用 120 束、以 5Hz 发布粒子云，并把似然场距离限制为 `0.5m`。比赛已知起点下 `recovery_alpha_slow/fast` 均为 `0`，不会在局部匹配变差时随机注入全局粒子；人工搬车后必须使用四点标定脚本的雷达重定位流程或在 RViz 重新给定初始位姿，不能等待它自动“猜回来”。旋转补偿已通过合成几何和严格语法检查，但仍须结合下一次原始 bag 验证，不能写成已经消除定位突跳。

### `apriltag_ros`（完整比赛默认开启）

物体近距离定位层。完整比赛到达抓取点的前一准备点后，先在 `0.8s` 内探测 4 个连续 Tag 帧；目标在车头前方且累计转角不超过 `25°` 时由视觉接管最后短段，否则自动继续地图导航。程序只取二维码中心点，经 TF 转换到 `arm_base_link` 后先旋转消除左右误差，再前后移动消除距离误差；不会读取二维码四元数控制机械臂。旋转控制先用 `atan2(左右误差, 前向距离)` 得到角差，再按 P 增益把速度限制在 `0.35–0.60rad/s`；大角差不再固定用最低速度慢慢点动。整段视觉微调不设总时限，但每批 Tag、每个脉冲、静态地图、实时雷达、odom、累计转角和误差收敛门禁仍有限且持续生效。快速值进入配置窗口后持续锁零，最终多帧停车中值另有最多 `12s` 并再次验证；其剩余中心残差作为 task-frame 偏移交给同一 YAML 动作表并重新验算整张路径。

码尺寸必须填写检测角点之间的边长，不能填写整张纸或 PDF 的最外黑框。当前打印图总宽 12 格，真正 `tag36h11` 方块宽 8 格，所以最外黑框实测为 `0.05m` 时，`standalone_tags[*].size` 应为 `0.05 × 8/12 = 0.0333333333m`。核对视觉链时启动完整模式但不要调用开始服务：

```bash
cd ~/restaurant_2026_ws
bash scripts/run.sh full --confirm-route --skip-build
```

完整模式会在预检后保持静止；此时可核对 Orbbec、`image_proc`、AprilTag 话题和 RViz，禁止调用 `/restaurant_2026/start`。结束时按 `Ctrl-C` 或运行 `bash scripts/run.sh full --stop`。深度交叉只能验证尺度与短时稳定性，不能替代卷尺真值，也不能代替 `camera_color_optical_frame -> arm_base_link` 外参标定。

只做单个物体的视觉微调和机械臂抓取时，先让画面中只保留一个目标并守在急停旁，然后执行：

```bash
cd ~/restaurant_2026_ws
bash scripts/run.sh vision-arm --skip-build
```

程序先保持零速等待第一帧新鲜有效 Tag，预热最长 `30s`；第一帧出现后才开始独立 `20s` 的连续 4 帧选择。`Tag 1` 选择水杯动作表，`Tag 2` 选择垃圾动作表；两种编号同时出现时保持零速，不按距离猜测。原始 ID、帧年龄、空帧和拒绝原因保存在 `target_selection.csv`。该模式不启动雷达、地图、定位导航、路线或 RViz，命令本身即授权一次真实底盘微调和机械臂动作。操作者必须提前清空微调范围并守在急停旁；程序仍要求新鲜轮式里程计并限制累计平移/转角。成功或失败后均自动关闭。它不会继续执行杯子倾倒/收纳或垃圾桶导航/投放，这些仍只属于 `full`。

### `upros_arm`

机械臂动作层。比赛节点使用以下服务：

| 服务 | 作用 |
| --- | --- |
| `/upros_arm_control/arm_position_service` | 普通 `move` 和 `path` 显式点使用；只有目标关节收到新鲜到位反馈才成功返回。 |
| `/upros_arm_control/arm_position_stream_service` | 仅供 `path` 自动生成的内部插值采样；完成逆解、限位检查和命令发布后立即返回，不得用作显式点完成判定。 |
| `/upros_arm_control/arm_pos_hor_service_open` | 张开夹爪并移动到抓取坐标。 |
| `/upros_arm_control/arm_pos_hor_service_close` | 保持夹持状态移动到搬运、投放、倾倒或存放坐标。 |
| `/upros_arm_control/zero_service` | 机械臂回零。 |
| `/upros_arm_control/grab_service` | 按历史固定值全闭夹爪；仅保留兼容旧程序。 |
| `/upros_arm_control/claw_position_service` | 按目标角度和速度闭合夹爪；当前比赛程序使用此服务。 |
| `/upros_arm_control/servo_position_service` | 控制腕部等单个舵机，并在对应位置反馈到位后返回实际角度。 |
| `/upros_arm_control/release_service` | 松开夹爪；只有 6 号舵机实际位置连续达到开爪阈值才成功返回。 |

### `upros_message`

定义比赛中使用的自定义 ROS 接口：

- `ArmPosition.srv`：传入机械臂 `x/y/z` 坐标，单位 mm，实机约定为车体右 `+x`、前 `+y`、上 `+z`；
- `ClawPosition.srv`：传入夹爪目标角和速度，返回命令是否被软件接受；
- `SingleServo.msg`：机械臂控制层与底盘驱动之间的内部单舵机命令；比赛与人工流程不得直接发布。
- `ServoPosition.srv`：传入舵机 ID、目标角和速度，返回是否收到到位反馈及最后实际角度。

### `/cmd_vel` 与内部舵机 topic

- `/cmd_vel`：Tag 对齐阶段的小范围底盘前后和转向控制；
- `/single_servo_topic`、`/multiple_servo_topic`：仅供 `upros_arm_control` 向底盘驱动发送底层命令；正式任务和人工脚本不得直接发布。唯一例外是控制层内部为 `path` 自动插值提供的 stream 服务，但下一段仍由显式点反馈门禁控制。

### `/servo_positions`

`zoo_driver` 以默认 `20Hz` 向主控板查询 1～6 号舵机位置，并发布 `std_msgs/Int32MultiArray`；数组下标 `0..5` 对应舵机 ID `1..6`，协议单位按 `0.1°` 处理。普通整臂/单舵机服务要求至少一帧新的反馈进入各关节容差，开爪再要求第 6 项 `>=550` 且连续稳定 3 帧。先用以下命令确认话题持续刷新，并观察手动张合或轻微阻挡时数值确实随物理位置变化；若它只立即跳到命令目标，则不能把当前固件返回值当作实际到位反馈：

```bash
rostopic hz /servo_positions
rostopic echo /servo_positions
```

若主控板没有返回 `ID_GET_SERVO_INFO`、反馈不刷新或 3 秒内未达到阈值，`release_service` 返回失败。水杯完整任务会把这段视为受保护动作并停在右侧收纳点，不允许故障恢复继续折叠；垃圾流程也不会进入桶口退出路径。

## 机器人端部署、编译与运行

比赛机器人使用独立工作区，不混入其他人的任何工作区：

```text
~/restaurant_2026_ws/src/
~/restaurant_2026_ws/scripts/
~/restaurant_2026_ws/src/restaurant_3d_clean/docs/
```

### 整个工作空间直接部署

仓库中的 `restaurant_2026_ws/` 与小车上的 `~/restaurant_2026_ws/` 使用同一种目录结构。Windows 仓库根目录只保留一个烧录入口：

```powershell
.\restaurant_2026_ws\scripts\flash_robot.bat
```

默认行为是全工作空间事务部署、编译并保留小车正式地图。常用选项：

```powershell
# 弱电脑限制单线程构建，同时保留小车正在调整的路线
.\restaurant_2026_ws\scripts\flash_robot.bat --jobs 1 --keep-route

# 只复制，不编译
.\restaurant_2026_ws\scripts\flash_robot.bat --copy-only --keep-route

# 只有明确决定覆盖正式地图时才添加
.\restaurant_2026_ws\scripts\flash_robot.bat --jobs 1 --with-map
```

BAT 内部仍使用 PowerShell 7 和受控事务实现：先检查网段、TCP 22、SSH 认证、活动 ROS/构建和全局锁，再生成 tar 与 SHA-256 清单；激活或构建失败会恢复旧 `src/scripts` 与 `build/devel`。运行日志不参与替换，也不会触碰其他人的工作区或 `~/restaurant_2026_ws_copy`。

烧录默认由系统调度单次构建内部线程；`--jobs 1` 或 `--jobs 2` 可限制负载。运行入口的 `--skip-build` 会检查任务二进制是否旧于 C++、公共头、CMake/package 和消息定义；若源码较新，先运行 `bash scripts/run.sh full --jobs 1 --build-only`，不能用旧二进制验证新源码。

一键入口会在地图检查或编译前创建 `logs/restaurant_2026_runs/launcher_*.log`，两个比赛 launch 还会保存同一运行目录下的 CSV 和原始 bag。建图入口把每一场的 bag、CSV、配置快照和时间对齐摘要保存在 `logs/mapping_sessions/mapping_<UTC>_<地图名>_<PID>/`。

新建 GMapping 诊断图使用：

```bash
bash ~/restaurant_2026_ws/scripts/mapping.sh map --map-name slam_test
```

如果小车 DHCP 地址变化，先更新 SSH 别名；不要为网络超时修改旧比赛工作区或盲目重装 SSH。
实机 GMapping、地图保存、AMCL 验证与导航点重录的完整步骤见 [建图操作手册](MAPPING_GUIDE.md)。

从本开发机登录机器人：

```bash
ssh robot-606
```

### 只编译，不启动硬件

```bash
bash ~/restaurant_2026_ws/scripts/run.sh full --skip-deps --build-only
```

该命令会先构建 `upros_message`，再构建完整底层工作区和赛项包。它不会启动 `roscore`、底盘、雷达、相机、机械臂或比赛节点。

### 编译并运行完整赛项

正式地图的 `.yaml` 和其引用的 `.pgm` 必须都位于：

```text
~/restaurant_2026_ws/src/upros_navigation/maps/
```

确认机械臂处于无干涉的安全姿态、场地安全、地图和参数已经标定后，执行：

```bash
bash ~/restaurant_2026_ws/scripts/run.sh full --confirm-route
```

`restaurant_2026.yaml` 是当前 `0.01m/格` 正式手工几何地图，固定障碍来自赛场尺寸配置。完整运行默认启动 W2A 底盘、雷达、IMU、机械臂、导航、相机、`image_proc`、AprilTag 和比赛节点。节点先等待必要 ROS 依赖和 AMCL 起点稳定，但首次回收前不读取机械臂当前关节状态、不等待整套机械臂服务逐项通过，也不使用可能因静止场景不重发而超时的 local costmap 消息阻塞机械臂；它会直接执行 `arm_bindings.idle` 指向的回收动作表，并且从不调用会让各关节回零并竖直展开的 `zero_service`。驱动接受该动作表后，程序恢复雷达和局部代价地图，再检查静态路线，最后才进入 `WAIT_START`。折叠命令、感知恢复和路线检查分别报错，不会再把 local costmap 超时混报成机械臂状态错误。正式 launch 同时在唯一运行目录保存原始导航 bag、5Hz 定位摘要和 1Hz 逐进程 CPU；手工地图不等于现场雷达验收，首次运行必须先在 RViz 检查实时激光与固定障碍重合。

动作点恢复参数位于 `config/navigation_route_2026.yaml`：默认停车稳定 `0.5s`、同一点额外精调 `2` 次；精调耗尽后直接交给统一恢复，不再按 YAML 相邻点连线倒回上一点。通用导航恢复配置同目标清图重试 `1` 次、路线回退 `2` 轮、最多检查前 `3` 个成功点、受保护短退 `0.08m@0.06m/s`。短退同时检查静态地图、实时后向雷达、定位和里程计；任何保护不通过就不发布倒车速度，只尝试由 `move_base` 规划的回退。

GitHub 包含当前 `restaurant_2026.yaml/.pgm/.field.yaml`、中文几何配置和生成器，因此干净克隆不会缺少地图；YAML 使用相对图像路径。修改几何后运行 `bash scripts/mapping.sh manual-map` 成套重建，提交或部署前用 `bash scripts/mapping.sh manual-map --check` 和 `python restaurant_2026_ws/scripts/internal/verify_repository_assets.py` 检查逐字节一致性与 Git 跟踪状态。

若统一入口提示地图不存在，先不要复制旧地图覆盖现场文件。地图唯一合法位置是 `src/upros_navigation/maps/`；曾有直接目录操作把整套地图误放到 `src/upros_navigation/rviz/maps/`。`run.sh` 在“正确目录完全不存在、误放目录内存在所请求地图”这一唯一无歧义场景下，会先取得共享构建锁、确认没有部署/构建/本项目 ROS 进程，再原子移回整个目录并逐文件核对 SHA-256。若两个目录同时存在，它会拒绝自动合并，必须先人工比较哈希。

### 只运行比赛导航

按 [NAVIGATION_ONLY_GUIDE.md](NAVIGATION_ONLY_GUIDE.md) 在当前地图复核全部点位后，执行：

```bash
bash ~/restaurant_2026_ws/scripts/run.sh navigation --confirm-route
```

预检完成后车辆仍保持静止；听到开始信号后，在另一个终端调用一次：

```bash
source ~/restaurant_2026_ws/devel/setup.bash
rosservice call /restaurant_navigation/start
```

### 完整比赛默认视觉模式

正常完整比赛直接使用以下命令；不需要额外添加视觉开关：

```bash
bash ~/restaurant_2026_ws/scripts/run.sh full --confirm-route
```

只有排查相机、AprilTag 或现场码问题时才临时添加 `--no-vision`。该模式按 field 停车误差补偿标称路径，不能作为正式抓取精度已经满足的依据。

### 运行模式与脚本选项

| 选项 | 作用 |
| --- | --- |
| `--skip-deps` | 跳过 `rosdep`/`rosdepc` 依赖安装。 |
| `--build-only` | 编译结束后退出，不启动任务。 |
| `--skip-build` | 跳过编译，直接启动；只在已确认编译产物最新时使用。 |
| `--no-stack` | 不启动 W2A 底盘、传感器和导航。 |
| `--with-vision` | 兼容旧命令；保持完整比赛默认视觉链开启。 |
| `--no-vision` | 排障模式：关闭相机、`image_proc`、AprilTag 和车辆视觉二次对准。 |
| `--no-apriltag` | `--no-vision` 的兼容别名。 |
| `navigation` | 第一参数；只导航，不启动相机、AprilTag 或机械臂。 |
| `navigation-arm` | 第一参数；导航同时启动机械臂服务，供人工联合调试。 |
| `full` | 第一参数；启动完整导航、视觉和机械臂比赛链。 |
| `vision-arm` | 第一参数；不启动雷达，自动识别单一 Tag 1/2，只做一次视觉微调和对应机械臂抓取，随后退出。 |
| `--no-rviz` | 不启动 RViz；只适合已通过图形审计后的无显示环境。 |
| `--jobs auto|n` | 默认 `auto`，由系统调度；也可使用 `1`、`2` 等正整数限制并行度。 |

> 首次全量构建可能暴露精简源码树尚未发现的底层依赖问题。不要在比赛计时或机械臂未收回时执行完整启动。

## 单一工作空间的手工构建与启动（参考）

目标环境为 Ubuntu 20.04 + ROS Noetic。无论是整目录复制还是克隆完整仓库，都只进入这一个 Catkin 工作空间：

```bash
cd ~/restaurant_2026_ws
source /opt/ros/noetic/setup.bash
rosdepc install --from-paths src --ignore-src --rosdistro=noetic -r -y
catkin_make --pkg upros_message
catkin_make
source devel/setup.bash
```

如果完整仓库克隆在 `~/RoboCup`，工作空间路径相应为 `~/RoboCup/restaurant_2026_ws`。

### 启动全部模块或复用已有底层节点

两个正式 launch 的 AMCL 初值参数没有 `0,0,0` 默认值，必须由启动脚本在验证地图、sidecar 和 `route_points` 后计算。不要直接手写 `roslaunch restaurant_2026.launch` 绕过这一步。

完整启动使用：

```bash
bash ~/restaurant_2026_ws/scripts/run.sh full --confirm-route --skip-build
```

节点完成预检并显示 `WAIT_START` 时，机械臂已经完成 `arm_bindings.idle` 回收动作且底盘保持静止；裁判吹哨并允许启动后调用以下服务，程序会直接开始导航，不再重复摆臂：

```bash
rosservice call /restaurant_2026/start
```

比赛中不需要、也不再提供 `/restaurant_2026/retry`。日志出现 `LOCAL_RELOCALIZATION_*` 表示自动局部重定位，`AUTO_ROUTE_SKIP` 表示定位可信但该目标已自动放弃，`AUTO_SAFE_STOP/FAULT_HOLD` 表示已无法证明继续运动安全。任务节点和 launch 在最终安全停机后仍不退出；赛后使用 `bash scripts/run.sh full --stop` 正常封口 bag，不要直接杀单个节点。

### 一键从编译到运行

工作空间提供 `scripts/run.sh`，会按顺序安装依赖、编译 `upros_message`、编译整个工作空间，然后按四种模式之一启动：

```bash
cd ~/restaurant_2026_ws
bash scripts/run.sh full --confirm-route
```

正式比赛时，把正式地图的 `.yaml`、`.pgm` 和同名 `.field.yaml` 成套放进 `src/upros_navigation/maps/`。sidecar 可以来自自动墙体建系，也可以来自受控的手工几何生成器；两者都必须为 `status: accepted` 且通过地图/参数哈希检查，否则启动脚本拒绝运行。常用选项：

```bash
bash scripts/run.sh full --confirm-route --jobs 1
bash scripts/run.sh full --confirm-route --no-stack --no-vision
bash scripts/run.sh navigation --skip-deps --build-only
bash scripts/run.sh vision-arm --skip-build
```

脚本要求在 Linux/ROS Noetic 环境运行；Windows 开发机不能直接执行 ROS 编译流程。

`run.sh` 和 `mapping.sh` 会统一导出 `LANG=C.UTF-8`、`LC_ALL=C.UTF-8`、
`PYTHONIOENCODING=UTF-8` 与 `PYTHONUTF8=1`，保证 Bash、roslaunch、C++ 和 Python
使用同一 UTF-8 编码。必须通过这两个正式入口启动；直接运行底层 roslaunch 不受该环境保证。

配置门禁报错采用可检索的结构化字段，不再只打印“参数验证失败”。机械臂路径错误至少包含：

- `code`：稳定错误类型，例如 `ARM_PATH_MARGIN`；
- `parameter` / `parameter_group`：准确 YAML 路径，例如 `arm_sequences/trash_pick[2]`；
- `step_number`、`step_name`、`segment_from_parameter`：具体动作和前一段；
- `sample`、`point_mm`：失败的插值编号与 XYZ；
- `failed_parameters`：违反的门限参数；
- `*_actual`、`*_required_min`、`problem`：实际值、要求值和原因。

例如关节余量不足会明确报告
`failed_parameters=arm_sequences/trash_pick[2]`，应修改真实动作点或路径，不能绕过逆解与舵机软件限位。

### 可覆盖的启动参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `start_stack` | `true` | 是否启动 W2A 底盘、传感器和导航。 |
| `start_camera` | `true` | 完整比赛默认启动 Orbbec 相机；仅导航或 `--no-vision` 强制关闭。 |
| `start_apriltag` | `true` | 完整比赛默认启动 AprilTag 检测节点。 |
| `start_image_proc` | `true` | 默认先把彩色原图去畸变后再交给 AprilTag。 |
| `use_vision_alignment` | `true` | 抓取点默认先用二维码短脉冲微调车辆；只有排障时显式设为 `false`。 |
| `map_name` | 必填 | `upros_navigation/maps/` 下的地图文件名；不再提供实验室地图回退值。 |
| `field_alignment_report_name` | `restaurant_2026.field.yaml` | 与地图同名的坐标 sidecar；可由手工几何生成器或 GMapping 自动建系生成，标准启动脚本会按 `map_name` 自动推导。 |
| `camera_name` | `/camera/color` | 相机命名空间。 |
| `image_topic` | `image_rect_color` | AprilTag 使用的校正彩色图像 topic 名。 |
| `tag_node_name` | `restaurant_apriltag` | AprilTag 节点名称。 |
| `confirm_route` | `false` | 必须在正式地图逐点复核后显式设为 `true`。 |
| `auto_start` | `false` | 保持 `false`，等待 `/restaurant_2026/start` 开赛触发。 |

## 参数说明与上场前标定

路线和场地坐标参数位于 `config/navigation_route_2026.yaml`，视觉和机械臂参数位于 `config/restaurant_2026.yaml`；后者与正式地图同名，但目录不同：

```text
restaurant_2026_ws/src/restaurant_3d_clean/config/navigation_route_2026.yaml
restaurant_2026_ws/src/restaurant_3d_clean/config/restaurant_2026.yaml
```

### 导航点

| `route_points` 内容 | 作用 |
| --- | --- |
| 第一行 | 唯一起点；必须带 `yaw_deg`，同时用于 AMCL 初值与起跑预检。 |
| 无 `do` 的行 | 只导航经过的普通过渡点；省略 `yaw_deg` 时按上一点到当前点的方向生成。 |
| `do: collect_cup` | 到点后用 Tag 1 微调车辆，执行 `arm_bindings.collect_cup` 指向的动作表，完成抓杯、倾倒和收纳。 |
| `do: pick_trash` | 到点后用 Tag 2 微调车辆，执行 `arm_bindings.pick_trash` 指向的动作表并进入搬运状态。 |
| `do: drop_trash` | 有垃圾载荷时投入车前垃圾桶并折叠机械臂；没有载荷时安全跳过。 |
| 最后一行 | 最终返航点，当前要求车头顺着长直廊进入出发区。 |

每行必须使用字典格式，并逐点填写 `position_tolerance_m`、`yaw_tolerance_deg` 与 `timeout_s`；绝对点写 `x/y`，相对点写 `ref` 加可选 `dx/dy`。`ref` 只决定停车坐标，不限制本行可写哪个 `do`；可选 `task_ref` 独立指定任务对象，未写时按最终停车坐标选择最近的同类物体。完整模式不再限制 `do` 数量或顺序。`timeout_s` 是该点一次完整到达尝试的总时限，`0` 表示不设点级总时限但不关闭传感器、碰撞和无进展看门狗。`yaw_deg` 使用 `0–360°`，普通点可以省略航向，但起点和带 `do` 的点必须填写。详细格式和三个 `do` 指令见《导航点位列表编辑》。

### 车体与避障距离

导航安全参数集中在两个中文精简文件中：

```text
restaurant_2026_ws/src/upros_navigation/config/costmap/costmap_common_params.yaml
restaurant_2026_ws/src/upros_navigation/config/planner/teb_local_planner_params.yaml
```

当前只需理解四类量：`robot_radius: 0.15` 是实体圆半径；`inflation_radius: 0.15` 表示 costmap 不在实体圆外增加蓝色软圈；`min_obstacle_dist: 0.010` 表示 TEB 希望实体外再留 `1cm` 强避障距离；每个路线点的 `position_tolerance_m/yaw_tolerance_deg` 是该点自己的到达范围。TEB 文件中的 `0.03m/0.12rad` 只是启动时的原始值，每次发目标前都会由路线点动态覆盖，任务结束或失败时再恢复。`inflation_dist` 与强避障距离同为 `0.010`，因此不启用第二层软缓冲。这里的 `1cm` 从车体外沿起算，不是从机器人中心起算；`inflation_radius` 绝不能写成 `0.01`。

当前正式手工地图和全局 costmap 都显式使用 `0.01m/格`。新建图会话的 GMapping 分辨率仍为 `0.02m/格`，建图雷达上限为 `3.5m`，雷达 10Hz 输入明确隔帧交给 GMapping，完整 `/map` 每 `5s` 发布一次；后者只减轻占据栅格重建和 RViz 软件渲染负载，不会把扫描匹配降成 5 秒一次。`4m×4m` 的局部滚动 costmap 独立使用 `0.025m/格`。手工图与 GMapping 图都不得只改 YAML 的 `resolution`；必须分别通过生成器或重新建图产生匹配的 PGM 与 sidecar。

配置已删除当前未启用的动态障碍预测、同伦多路径、costmap 转换器和振荡恢复附属项。`move_base` 每次启动会先清除旧参数，避免删掉的历史项继续残留在 ROS 参数服务器。

### 默认 Tag 对齐与通用启动门禁

| 参数组 | 作用 |
| --- | --- |
| `startup_timeout_s` | 等待每个必需 action/service 的最长时间，超时即拒绝启动任务。 |
| `tag_timeout_s` | 到达抓取点后等待第一批新鲜 Tag 帧的最长时间。 |
| `tag_max_age_s` | Tag 检测消息最大年龄；相机断流或数据过期时立即停车。 |
| `tag_lateral_tolerance_m` | 完整路径尚不可达时，继续向优选中心修正的横向控制死区；不是完整比赛抓取硬门限。 |
| `tag_distance_tolerance_m` | 完整路径尚不可达时，继续向优选中心修正的前后控制死区；不是完整比赛抓取硬门限。 |
| `tag_heading_gain` | 横向误差转换为角速度的比例。 |
| `tag_distance_gain` | 距离误差转换为线速度的比例。 |
| `max_align_linear_mps` | 对齐时最大线速度。 |
| `max_align_angular_rps` | 对齐时最大角速度。 |
| `tag_max_alignment_yaw_rad` | 对齐阶段允许的累计底盘转角；平移不设固定预判上限，每个增量都受地图、雷达、odom、误差闭环和总时限保护。 |
| `vision_pick_coarse_distance_threshold_m`、`vision_pick_coarse_linear_pulse_max_s`、`vision_pick_coarse_post_pulse_frames` | 远距离前后粗调的切换误差、单次最长脉冲和停车复核帧数；靠近目标后自动恢复精调参数。 |
| `vision_pick_max_translation_m` | `vision-arm` 一次性专项的累计平移上限，当前 `0.12m`。 |
| `vision_pick_max_yaw_deg` | 完整比赛和独立测试的视觉累计转角上限，当前 `25°`。 |
| `vision_pick_post_pulse_frames` | 完整比赛与独立视觉抓取每次短脉冲停车后必须等待的全新 Tag 帧数；当前为 4。 |
| `vision_pick_handoff_enabled`、`vision_pick_handoff_timeout_s` | 完整比赛是否在前一准备点探测 Tag，以及本次非阻塞探测上限；失败自动走地图动作点。 |
| `vision_pick_coarse_lateral_threshold_m`、`vision_pick_coarse_angular_pulse_max_s` | 完整比赛横向误差较大时的粗旋转分界和最长脉冲；进入分界内立即恢复精调上限。 |
| `vision_pick_angular_pulse_min_s`、`vision_pick_linear_pulse_min_s` | 两种入口共用的旋转/直线最短脉冲；当前为 `0.12/0.08s`。旋转需要跨过实车死区，直线保留毫米级末端步进。 |
| `vision_pick_linear_pulse_max_s`、`vision_pick_angular_pulse_max_s` | 最长短脉冲；先旋转再调距离，每次脉冲后都立即零速，不使用连续图像伺服。 |
| `vision_pick_alignment_timeout_s`、`vision_pick_final_verification_timeout_s` | 前者当前为 `0`，表示不限制整段视觉微调总时长；单批 Tag、雷达/odom、累计运动与每个脉冲仍有限。后者是最终停车帧独立的 `12s` 零速预算。 |
| `vision_pick_alignment_recheck_max` | 快速值进入标称窗口、最终停车中值又离开窗口时允许的重调次数；重调继续受累计运动、雷达和里程计保护。 |
| `vision_pick_measurement_frames`、`vision_pick_tag_batch_max_gap_s` | 停车复核帧数和同一批次允许的最大相邻检测间隔。当前为 `10 帧/0.50s`；超出间隔会保持零速并从恢复后的第一帧重新收集，禁止混用断流前后的样本。 |
| `vision_geometry.arm_frame` | AprilTag 中心点要变换到的机械臂坐标系，当前为 `arm_base_link`；相机到机械臂的平移/旋转读取 TF，不再维护重复的二维手写外参。 |
| `vision_pick_targets.cup/trash` | 完整比赛、`vision-arm` 和机械臂动作共用的唯一标称中心，当前均为 `(0,305)mm`；视觉先移动底盘进入该窗口，机械臂不会执行视觉实测残差。 |
| `arm_sequences` | 唯一机械臂动作表集合；支持 `move/path/claw/servo/wait/sequence` 六种动作。`path` 的每个点和插值必须通过逆解与舵机软件限位。 |
| `arm_bindings` | 把 `collect_cup/pick_trash/drop_trash/vision_*/manual_*/idle` 等用途映射到动作表名称；修改绑定即可复用动作表，不复制轨迹。 |
| `local_costmap_collision_threshold`、`local_costmap_stale_timeout_s` | 回收后的感知恢复/可选视觉对齐所用局部代价地图门禁；local costmap 已含整车膨胀，因此只检查车心格。当前阈值 `99` 只拒绝内切或致命碰撞，`1–98` 软代价允许规划退出。首次回收前不读取这两个条件，避免静止栅格未重发时把机械臂锁在原姿态。 |
| `post_action_sensor_timeout_s` | 比赛开始后，机械臂结束并清图后等待新雷达及三个 move_base 内部 costmap 更新周期的最长时间；静态场景无需强求完整 OccupancyGrid 重发。预检尚未开始比赛计时时复用 `startup_timeout_s`，条件满足即提前结束。 |
| `post_action_retreat_speed_mps` | 撤销程序亲自执行的视觉前移或垃圾桶短直进时的最高速度；不倒放 `move_base` 路径。程序按 `0.30m/s²` 逐步加速，并由静态地图与激光硬急停。 |
| `protected_reverse_completion_tolerance_m`、`protected_reverse_timeout_margin_s` | 受保护后退的里程计完成容差和启动/减速时间余量；当前为 `5mm/1s`。容差只处理采样离散，静态地图、后向雷达、定位和侧向偏移门禁仍必须全部通过。 |
| `motion_control.default_mode`、`route_points[].motion_mode` | 默认模式可选 `normal_navigation` 或 `precision_approach`；目标点也可单独覆盖“进入本点”的模式。第一行起点没有进入段，因此若全局默认精确模式，第一行必须显式写 `normal_navigation`；精确模式目标仍须有最终 `yaw_deg`。 |
| `motion_control.modes.normal_navigation` | `move_base + TEB` 普通导航模式；点级时限统一写在每行 `route_points.timeout_s`，这里的 `action_limits` 只限制仍由普通模式处理的 `do` 末段。 |
| `motion_control.modes.precision_approach.rotation/translation` | 前进专用的“小角差随直行纠偏；否则原地转向 → 正向直线 → 最终固定航向”控制参数。最终位置/角度采用该路线点自己的容差；大角度旋转按速度和加速度动态计算时限，低速无 odom 进展时自动提高最低有效转速。线速度命令永不为负；程序不限制直线段长度，但航向、横向偏差、碰撞或传感器门禁失败时仍停车。 |
| `motion_control.modes.precision_approach.safety` | 精确模式的 scan/odom 新鲜度、跳变、整段静态 footprint 采样、实时雷达前视扫掠和额外余量。任一传感器不可信即安全停止。 |
| `motion_control.common.action_arrival` | 两种模式共用的动作点停车稳定、`/request_nomotion_update` 次数/时限和同点复核重试。 |
| `motion_control.common.failure_recovery` | 两种模式共用的有界清图、同目标重试和路线回退；它只在正常执行已失败后介入，不会把倒车当作精确进场的正常步骤。 |

### `motion_control` 现场调试顺序

`navigation_route_2026.yaml` 的每个 `motion_control` 参数旁已经写明单位、数学有效性、增大/减小的效果和典型误调后果。解析器不再用经验区间或固定推荐值阻止现场调参；只拒绝非有限数、负的时间/距离/速度、非正的除数/采样间隔、最小值大于最大值等程序无法正确解释的输入。调试时不要同时改一组“看起来相关”的参数；一次只改一个量，通常按当前值的 `10%~20%` 小步修改，并让同一直线段从相同起姿重复至少 3 次。推荐顺序如下：

1. 先确认模式选择。普通长段、绕障段继续用 `normal_navigation`；只有“准备点到目标点”已现场确认是短而笔直的净空段，才在目标点写 `motion_mode: precision_approach`。`motion_mode` 属于进入目标点的那一段，不属于离开该点的下一段。
2. 只调旋转。先观察 `initial_rotation` 和 `final_rotation`：有角速度命令而 odom 不变时小幅提高 `min_angular_speed_rps`；能转但越过目标或左右摆时依次考虑降低最低角速度、P 增益和角加速度。
3. 再调直线速度。确认 `cmd_linear_x_mps` 始终非负；有正命令而 odom 不前进时才提高 `min_linear_speed_mps`，冲过目标则优先降低它，其次降低 P 增益或最高速度。不要通过放大完成容差伪装成“到得准”。
4. 再调直行纠偏。轻微持续偏航可小幅增加 `heading_gain`；出现 S 形先降低它。只有日志证明角速度修正长期顶到上限，才调整 `max_heading_correction_rps`。
5. 最后处理时限。只有命令方向正确、里程计持续进展、无打滑和无安全停止时，才增加相应 `timeout_s`、`timeout_scale` 或 `timeout_margin_s`。
6. 安全门限只按证据调整。`scan/odom stale`、odom jump、静态路径、雷达扫掠、侧偏和航向中止任何一项触发，都先检查 bag、TF、地图、雷达和轮式里程计；不能为了“先跑起来”直接放宽。

每次测试先用 `navigation` 模式、空载并折叠机械臂，清空该直线段周围，操作者守在急停旁。先执行仓库资产检查并通过统一部署入口同步文件；只改 YAML 时无需重编译，但必须完整重启运行入口才能重新加载参数，若 C++/头文件也有变化则先构建。路线仍必须在当前地图中逐点人工确认，工具不会代替提供 `--confirm-route`。结束时用 `bash scripts/run.sh navigation --stop` 正常封口日志，再分析整个运行目录，不能只看 RViz。

运行目录 `logs/restaurant_2026_runs/<run_id>/` 中，`metadata.yaml` 用来确认实际加载的参数和每段模式；`events.csv` 用来定位阶段；`trajectory.csv` 用来对照命令与 field 位姿；`navigation_diagnostics.bag` 用来核对 `/cmd_vel`、wheel odom、融合 odom、AMCL、雷达和 TF。精确段的正常事件顺序为 `NAV_START mode=precision_approach`，随后依次出现 `initial_rotation`、可选的 `initial_rotation_refine`、`forward_translation`、`final_rotation`，最后 `NAV_END`。

| 日志现象 | 优先检查 | 不应该先做 |
| --- | --- | --- |
| `bounded_timeout`，角速度有值但 odom 航向不变 | 查看是否出现 `PRECISION_ROTATION_DEADZONE_BOOST`；若提高到 `max_angular_speed_rps` 仍无 wheel odom，检查底盘驱动/轮阻 | 只增大旋转超时 |
| 旋转越过目标或左右摆 | `min_angular_speed_rps`、旋转 P 增益、角加速度 | 放宽 `tolerance_deg` 掩盖过冲 |
| `forward_translation` 有正线速度但 odom 不前进 | 直行死区、轮子卡滞、`min_linear_speed_mps` | 增大完成容差或总时限 |
| 直线冲过目标 | 最低线速度、平移 P 增益、最高线速度 | 增大 `completion_tolerance_m` |
| 直线呈 S 形 | `heading_gain` 是否过高、轮差和 odom | 增大最大纠偏角速度 |
| `heading_error_deg` / `lateral_m` 中止 | 初始转向、打滑、轮差、AMCL/odom 一致性 | 先放宽两个 abort 门限 |
| `static_path_blocked` | 路线、地图占据格、footprint 和外参 | 调速度、超时或雷达点数 |
| `scan_filtered 已陈旧` / 有效点不足 | 原始与过滤 scan、IMU 补偿、TF、CPU 时间线 | 增大陈旧时限或降低有效点数 |
| 精确段成功但动作点仍不准 | AMCL 稳定性、route point 容差、完成容差、停车惯性 | 增加恢复次数反复碰运气 |
| 出现 `NAV_RECOVERY_BACKOFF` | 向前查找最早的失败事件和 reason | 把恢复倒车当作正常进场 |

### 机械臂

| 参数 | 作用 |
| --- | --- |
| `vision_pick_targets.cup`、`vision_pick_targets.trash` | 车辆视觉对中与机械臂 task-frame 的零残差中心，当前均为 `(0,305)mm`；最终中值与它的差会平移 `frame: task` 点，二维码姿态角不参与。 |
| `arm_sequences` | 任意名称的通用动作表；`action` 只能写 `move/path/claw/servo/wait/sequence`。`move/path` 可用 `frame: task` 叠加本次停车或垃圾桶平面修正；`move` 还可用 `targets` 保存按任意选择键区分的多个互斥 XYZ。完整任务以当前 `task_ref` 选择，人工入口以 `--target` 选择。 |
| `arm_bindings` | 完整比赛、视觉专项和人工入口的用途映射。比赛抓杯、抓垃圾和投放分别读取 `collect_cup/pick_trash/drop_trash`，独立视觉读取 `vision_cup/vision_trash`。 |
| `arm_settle_s`、`grip_settle_s` | 普通 `move` / `claw` 已经反馈到位后追加的固定稳定时间，可由动作行 `settle_s` 覆盖。视觉结束后看似停住数秒，通常先检查首个 move 是否与待机点重复，以及这里是否仍为 `2.0s`；减小它不取消到位反馈。 |
| `pick_path_step_mm`、`pick_path_period_s` | `path` 内部采样的空间步长和相邻命令下发间隔。内部采样不逐点等反馈；`points` 中每个显式点仍必须反馈到位后才进入下一段。步长越小命令越密，间隔越小下发越快，都必须实机验证接收稳定性。 |
| `pick_path_final_settle_s` | 最后一个显式点已经反馈到位后，到闭爪或下一动作前追加的稳定时间。 |
| `arm_service_timeout_s` | 单次机械臂 ROS 服务故障看门狗；不受路线/视觉移动预算裁剪，超时后锁死后续臂命令并终止整条任务。 |
| `arm_pose_compensation_enabled` | 无视觉排障模式下，用动作点 AMCL 刷新后的实际底盘位姿修正 `frame: task` 的平面 `x/y`。不设人为距离上限，最终只由真实目标和 `path` 的逆解、舵机软件限位决定能否执行。 |
| `trash_bin_drop_region` | 垃圾桶区域投放的 9 项公开配置：启用开关、桶内安全圆、候选分度、优选机械臂半径、车心距离上下限、直进速度、航向门限和超时余量。 |
| `arm_sequences.trash_drop` | 垃圾桶投放、松爪、连续退出和折叠的完整动作表；所有 `frame: task` 点叠加同一桶内候选偏移。 |
| `arm_sequences.cup` | 抓杯、倾倒、收纳和折叠的完整动作表，可通过 `sequence` 复用 `cup_pick`。 |
| `arm_bindings` | 把完整比赛、视觉专项和人工入口映射到任意动作表名称；动作表名称本身没有杯子、垃圾或固定步骤语义。 |
| `action: move/path` | `move` 只校验并到达一个 XYZ；`path` 才按 `points` 明确执行并校验笛卡尔插值。 |
| `action: claw` | 配置 6 号夹爪的 `angle/speed`，可在一张动作表中出现任意次数。 |
| `action: servo` | 配置任意 1～6 号舵机的 `id/angle/speed`，杯子旋转不再使用独立的倾倒字段。 |
| `action: wait/sequence` | 分别等待指定秒数、复用另一张动作表。 |

舵机反馈参数不在比赛动作 YAML 中：查询频率和话题位于 `zoo_bringup/params/base_params_with_imu_w2a.yaml`；普通命令的超时、稳定帧数、最大帧龄、逐关节容差和有限重发参数，以及松爪专用参数，位于 `upros_arm/launch/control_center.launch`。当前 1/5 号容差为 `30`（3°），2 号为 `70`（7°），3 号为 `60`（6°），4/6 号为 `50`（5°）；其中 2/3/4 号按实机下降、前伸、杯子链和垃圾桶退出的稳定死区设置，目标命令本身没有改变。20Hz 六舵机查询与控制包之间在控制包前后各留 `0.05s` 静默窗，避免主控板总线事务撞包。总超时为 20 秒；完整任务的单次服务看门狗为 25 秒。若一个 `1.5s` 观察窗内最大关节误差没有改善至少 `5`（0.5°），控制层最多重发当前完全相同的命令两次；检测到持续进展时不重发，重试耗尽仍不到位则失败锁死。松爪阈值 `550` 即 `55.0°`，仍须连续 3 帧确认。

> 当前 `restaurant_2026.field.yaml` 由 1cm 手工几何配置生成，使用零外参并通过 version 2 文件一致性验收；路线点仍属于现场调试值，雷达叠图、机械臂外参和动作角也未完成全套实物标定。上场前必须逐项复核，只有固定障碍重合、垃圾桶位置、完整车体净空和机械臂动作全部确认后，才可使用 `confirm_route:=true`。

### 抓取姿态离线检查与标定

旧流程曾使用杯子 `x_offset=35mm`、垃圾 `x_offset=40mm` 和 Tag 实时横向量。当前默认模式按用户要求使用无视觉绝对坐标，两类抓取均为 `x=0mm`、固定前伸 `y=305mm`；显式视觉模式不再只修横向量，而是由 `相机前移 + Tag 深度 + 物体半尺寸` 得到物体前伸位置。旧流程还会在机械臂到位后让底盘开环前进约 `10–12cm` 再闭爪，当前实现不会照搬这个高风险动作。

机械臂流程现在完全由 `arm_sequences` 的动作顺序决定，没有“杯子必须两步、垃圾必须三步”之类的解析器规则。当前默认垃圾下探仍使用 `z=160→135→125mm`，杯子当前路径在 `y=250mm` 降到 `z=160mm` 后张爪，再到 `y=325mm`；这些只是可编辑的实机初值。普通 `move` 是一个关节目标，只检查终点是否符合真实水平逆解，不会因为它与上一点相距较远就虚构一条直线并拒绝。只有显式 `path` 才使用 `step_mm/period_s` 插值并检查真实中间点。`move`、夹爪、单舵机和每个 YAML 显式 path 点必须收到位置反馈；自动生成的内部插值点连续下发，不逐点阻塞。该实机候选尚不能写成无碰撞或抓取成功。

候选 XYZ 先写入一张临时命名的 `arm_sequences` 动作表，再运行
`manual_arm_sequence.py <名称>` 预览。预览不会连接 ROS 或移动硬件，并且与完整比赛
共用同一个动作表解释器和逆解门禁，不再维护第二套单点姿态检查脚本。

需要实机运动时统一启动：

```bash
cd ~/restaurant_2026_ws
bash scripts/run.sh navigation-arm --confirm-route --skip-build
```

不要再单独启动第二个底盘驱动；`navigation-arm` 已提供同一套机械臂服务。
需要视觉 TF 采样时改用 `run.sh full` 并停在 `WAIT_START`，不要调用开始服务。
AprilTag 启动且 `publish_tf=true` 时，可分别采集：

```bash
rosrun tf tf_echo arm_base_link tag_1
rosrun tf tf_echo arm_base_link tag_2
```

至少记录物体位于机械臂中心线、左侧和右侧时各 20 秒的稳定平移值，并实测“Tag 中心 → 夹爪应闭合中心”的前、左、上偏移。先用空场、张爪、较高的安全点验证关节方向，再以 `10mm` 为步长接近；夹爪中心未确认前不要闭爪，不要先恢复旧代码的底盘开环前冲。

真正的服务调用会立即移动机械臂。只有底盘固定、机械臂周围净空、人员守在急停旁且离线检查通过时，才从另一个终端执行脚本打印出的命令。当前所有正式机械臂服务都会等待新的位置反馈进入容差后才返回；这能证明主控板回报到位，但仍不能证明抓握力足够、物体没有滑落或运动路径无碰撞。

### 通用人工机械臂动作程序

通用人工程序与完整比赛、`vision-arm` 共用唯一正式配置
`config/restaurant_2026.yaml`。默认只打印动作，不连接 ROS：

```bash
rosrun restaurant_3d_clean manual_arm_sequence.py --list
rosrun restaurant_3d_clean manual_arm_sequence.py 任意动作表名称
rosrun restaurant_3d_clean manual_arm_sequence.py cup --target cup1
rosrun restaurant_3d_clean manual_arm_sequence.py cup --target cup2
```

真实执行前必须先通过统一入口启动机械臂环境；`rosrun` 不会自动启动 ROS Master：

```bash
bash scripts/run.sh navigation-arm --confirm-route --skip-build
```

确认预览和机械臂净空后，增加 `--execute` 即立即执行，不再要求输入确认文字。程序会先快速检查 ROS Master、机械臂服务和舵机驱动，但允许 `/move_base`、`/restaurant_2026` 或 `/restaurant_navigation` 同时运行，便于导航与机械臂联合调试：

```bash
rosrun restaurant_3d_clean manual_arm_sequence.py 任意动作表名称 --execute
rosrun restaurant_3d_clean manual_arm_sequence.py cup --target cup1 --execute
```

规则第 8 页明确规定，以机器人车头方向为准，左侧为泔水容器、右侧为餐具收纳装置。人工执行时直接填写 `arm_sequences` 中的动作表名称；解释器不根据名称增加隐藏步骤或限制张合爪次数。若希望比赛功能完整，应在动作表中显式写出抓取、倾倒/投放、退出和折叠。人工程序不启动二维码识别或车辆微调；实物与底盘没有先对准时不能用它代替 `vision-arm`。

人工程序不调用会将机械臂竖直展开的归零服务，也不会在 YAML 之外插入隐藏动作。启动前机械臂必须处于动作表第一步可安全到达的已知姿态；若上次被中断或断电后人为移动过机械臂，必须先守急停低速恢复并核对第一段动作，不能假定程序知道当前 XYZ。

规则第 11 页给出的上限是：泡沫垃圾边长不大于 `4cm`、质量不超过 `50g`；一次性纸杯底径不大于 `5.5cm`、高度不大于 `8cm`。角度单位为 `0.1°`，当前约定 `+600` 为全开、`-600` 为历史全闭；速度允许 `[1,1000]`。当前人工参数为纸杯 `-200/120`、垃圾 `-400/180`，纸杯更松且更慢。修改 YAML 后无需重新编译，但必须重新运行人工脚本或重启完整任务节点才能加载新值。当前已接入六路位置反馈并用于确认松爪，但仍没有夹持力或电流反馈，所以闭爪参数只是目标闭合程度和运动速度，不是恒力控制。

`restaurant_navigation_only.launch` 默认不启动机械臂；`run.sh navigation-arm` 会在同一个 `zoo_driver` 下同时启动导航和机械臂服务。不要在导航期间再启动第二套底盘驱动。

## 推荐测试顺序

1. 启动 `bringup_w2a.launch`，确认底盘、雷达、IMU、相机、机械臂和 TF 正常。
2. 单独测试 `/cmd_vel`、里程计和急停。
3. 加载正式地图，确认 AMCL 定位和单点 `move_base` 导航。
4. 单独启动 AprilTag，确认 Tag 1、Tag 2 的编号、尺寸、相机 frame 和 `tag_detections`。
5. 确认相机坐标能够转换到 `arm_base_link`。
6. 在安全高度分别测试机械臂回零、张开、闭合、抓取和释放服务。
7. 单独测试垃圾块抓取与垃圾桶投放。
8. 单独测试杯子抓取、倾倒舵机和存放位置。
9. 测试单个物体失败后的停车、取消导航、机械臂复位和继续任务行为。
10. 最后再运行 4 个物体加返航的完整流程。

## 小车连接

当前开发机统一使用 Windows Terminal 的 PowerShell 7 profile 和 Windows 系统 OpenSSH。烧录入口会自动执行网络、TCP 22 和 SSH 认证预检；只需交互登录时直接运行：

```powershell
ssh robot-606
```

错误按层处理：

- `NETWORK`：本机不在机器人网段、路由错误、AP/机器人离线或 TCP 22 不通；先检查是否连接 `606-robot-5g`，不要改密钥。
- `SSH_AUTH_OR_PROTOCOL`：TCP 22 已通，但 BatchMode 认证或 SSH 协议失败；再检查别名、用户、公钥、主机密钥和机器人 `sshd`。
- `REMOTE_*`、`41/42/63/64`：SSH 已经连通，是远端构建、运行门禁、部署锁或事务脚本拒绝；按返回的分类处理，不要统称为 SSH 故障。

不同终端可能分别解析到 Git 自带 SSH 与系统 SSH；项目 `.ps1` 已固定系统客户端，避免版本和参数解析漂移。换电脑时需要在新电脑生成新的 SSH 密钥，并把新公钥安装到小车。不要把密码或私钥提交到仓库。

## NoMachine 远程桌面

机器人端 NoMachine 用于图形化调试，与 ROS 节点无关。连接后画面可见但键鼠无响应时，先在 NoMachine 窗口按 `Ctrl+Alt+0` 打开菜单，在 `Input` 中确认键盘输入抓取已启用；再在机器人桌面的 NoMachine `M` 图标中，将当前连接切换为 `Interactive mode` / `Yield keyboard and mouse`。

机器人上的 Server 曾为 `8.13.1`，而开发机客户端为 `9.8.2`，存在跨主版本兼容风险。下面是于 2026-07-19 核对的 ARM64 更新流程。升级会断开 NoMachine 会话，但不会停止 SSH 或 ROS 节点。

```bash
set -e

mkdir -p ~/nomachine-backup
sudo cp -a /usr/NX/etc ~/nomachine-backup/etc-$(date +%F-%H%M%S)

cd /tmp
wget -O nomachine_9.8.2_1_arm64.deb \
  https://web9001.nomachine.com/download/9.8/Arm/nomachine_9.8.2_1_arm64.deb

echo 'a37b55297944b941d00973dd83b669fd  nomachine_9.8.2_1_arm64.deb' | md5sum -c -
sudo dpkg -i nomachine_9.8.2_1_arm64.deb
sudo systemctl restart nxserver

/usr/NX/bin/nxserver --status
dpkg-query -W -f='${Version}\n' nomachine
```

下载页和校验值以 [NoMachine ARM64 官方下载页](https://download.nomachine.com/download/?distro=arm&id=30&platform=linux) 为准；使用 `dpkg -i` 更新 DEB 是其 [官方 Linux 更新方式](https://kb.nomachine.com/SU01V00253)。

## 当前状态

- 赛项主流程、launch 和参数文件已经存在。
- 本 README 根据当前源码、launch 和配置整理。
- 尚不能把“代码存在”等同于“已在正式场地验证通过”。
- 正式地图、导航点、机械臂坐标、杯子倾斜角度和相机/TF 配置仍需实机标定与分阶段测试。

项目的详细状态、决定和工作日志保存在 `codex-work/`。
