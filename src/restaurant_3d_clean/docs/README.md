# 2026 餐厅三维清洁赛项包

`restaurant_3d_clean` 是本赛项的参数化任务编排包。

- [2026餐厅3D清洁赛项官方规则.pdf](2026餐厅3D清洁赛项官方规则.pdf)：自动化学会机器人竞赛与培训部发布的 2026 年度官方规则原文。
- [导航标定方法.md](导航标定方法.md)：五个餐桌任务点的对应关系、候选坐标、`map` 到 `field` 的换算和实机测量流程。
- [导航点位列表编辑.md](导航点位列表编辑.md)：仅导航模式的单一 YAML 顺序列表；新增一行就是新增一个停顿点，`yaw_deg` 可以省略。
- [OPERATION_GUIDE.md](OPERATION_GUIDE.md)：以三个统一入口为准的完整操作说明。
- [视觉二维码测距标定.md](视觉二维码测距标定.md)：Tag 尺寸、识别链与视觉专项验收说明。

官方任务顺序：进入就餐区；处理两个 Tag 1 杯子，倾倒杯内小柱并收纳空杯；再把两个 Tag 2 泡沫垃圾块投入固定垃圾桶；最后完全返回出发区。

完整比赛默认启动 Orbbec、`image_proc` 和 AprilTag。车辆到达抓取点的前一准备点后先用最多 `0.8s` 取得 4 帧正确 Tag；目标在车头前方且所需转角位于受保护包络时，立即取消 `move_base` 最后短段。程序只把二维码中心点通过 TF 换算到 `arm_base_link`，先旋转底盘消除左右误差，再前后移动到 `vision_pick_targets`；二维码姿态角不会控制机械臂。远距离前后误差使用最长 `0.80s/2帧` 粗调，进入 `40mm` 后自动切回 `0.20s/4帧` 精调；旋转速度按 `atan2(左右误差, 前向距离)` 得到的角差在 `0.35–0.60rad/s` 间变化。视觉微调整段不设总时限，但每个脉冲和等待仍检查地图、雷达、odom、Tag 新鲜度与累计转角；停车多帧中值的零速复核另有最多 `12s`。最终中心残差作为 `frame: task` 的 x/y 偏移，整张 `arm_sequences` 修正路径仍重新经过逆解和软件限位。只有排障时才显式添加 `--no-vision`，改用 field 停车误差补偿标称路径。

`full` 模式的 RViz 默认全屏。左下角 `Image` 面板订阅 AprilTag 检测器原生的 `/tag_detections_image`，直接显示相机画面、随距离和透视变化的实际角点框及 Tag ID，不在弱电脑上重复识别。地图中的 `/restaurant_vision/tag_markers` 把同一帧位姿按原时间戳转换到 `field`：红色短线表示二维码中心/外框投影，青色小点表示相机光心，黄色射线连接两者，明确显示解算从相机中心出发；丢码约 `0.6s` 后自动消失。它们只用于观察位姿解算和相机外参，绝不控制底盘或机械臂。所有未执行目标平时都保持 `0.4` 倍；当前目标在普通导航、视觉提前接管、垃圾桶专用直进和机械臂动作期间动态变为原尺寸纯红箭头，动作结束后恢复。显式 `--no-vision` 时继续使用不含空图像窗口的基础导航 RViz。

完整模式在机械臂运动期间会暂停全局/局部实时障碍层，避免机械臂或杯子污染代价地图；动作结束后恢复障碍层，必须收到新雷达并等待 move_base 完成三个内部 costmap 更新周期。静态场景不一定重复发布内容相同的完整 OccupancyGrid；若确实重发，程序会额外做车心硬碰撞复核。随后按里程计沿刚刚验证过的短直线进场段退出，并把视觉对准已经发生的前向位移一并撤销；即使视觉最终失败，该位移也不会再丢成 `0m`。受保护后退继续使用静态地图、实时后向激光、定位和里程计硬门禁，只把距目标 `5mm` 内的采样离散视为完成，再把控制权交回 `move_base`。这不是固定等待或盲退。

`run.sh` 固定提供四种模式：`navigation` 不启动相机、AprilTag 或机械臂，任务中的机械动作由底盘停车 `1s` 代替；`navigation-arm` 在同一导航链中额外启动机械臂服务供人工联合调试，但导航状态机仍不会自动调用机械臂；`full` 启动完整比赛链；`vision-arm` 不启动雷达、地图、AMCL、`move_base`、路线或 RViz，只连续识别一个 Tag 1/2，完成底盘视觉微调和对应机械臂路径后自动退出。

## 视觉专项一次性微调

车辆已人工放到单个物体前、桌箱与机械臂净空已经确认且有人守在急停旁时运行：

```bash
cd ~/restaurant_2026_ws
bash scripts/run.sh vision-arm --skip-build
```

该模式本身就是一次真实动作授权：先保持零速等待第一帧新鲜有效 Tag，最长预热 `30s`；第一帧出现后才开始独立 `20s` 选择预算。连续 4 帧只看到 Tag 1 时选择水杯路径，只看到 Tag 2 时选择垃圾路径；两种编号同时进入画面时不猜测目标，持续零速等待。每个检测数组的原始 ID、帧年龄和拒绝原因写入 `target_selection.csv`。该专项不启动或检查雷达，操作者必须提前清空底盘微调范围并守在急停旁；程序仍检查轮式里程计、累计 `0.12m/25°` 运动包络、相机到 `arm_base_link` 的 TF、配置数量的最终停车中值和完整机械臂路径。成功或任一门禁失败后都会发送零速度、写入 `logs/restaurant_2026_runs/<run_id>/summary.yaml` 并关闭本次 roslaunch。该专项只执行抓取动作表，不替代完整比赛的杯子倾倒/收纳、垃圾桶导航与投放流程。

完整和仅导航任务都不会再因某个 `move_base ABORTED` 退出主节点或关闭整条 launch。机器人连续 `12s` 没有明显靠近目标时会提前取消本次目标；停车后用最多 120 束激光独立检查 scan 与静态地图是否重合，必要时只在当前位姿附近做两级有界搜索、发布 `/initialpose`，并以连续新雷达帧验收。定位可信后程序再清图重试、返回更早的安全点；完整模式只对程序亲自执行的视觉前移或垃圾桶短直进做受静态地图、实时后向雷达、定位和里程计共同保护的短退。全部有限尝试耗尽但定位仍可信时自动跳过当前点继续比赛，不等待人工 `/retry`；最终回家点禁止跳过。程序不按连续跳点数量停机，只有无法证明定位或真实运动安全时才进入零速 `FAULT_HOLD`，节点、RViz 和日志仍保持在线。

当前编号按规则方位和执行顺序统一为：1 南侧餐具、2 北侧餐具、3 南侧垃圾、4 北侧垃圾；导航任务段固定为 `1 → 2 → 3 → 南侧投放 → 4 → 北侧投放`，最后从北侧安全点连续返回出发区。

## 导航+机械臂联合调试：完整命令

底盘固定、机械臂周围净空并有人守在急停旁后，在小车第一个终端启动 `navigation-arm`。如果只检查机械臂，不要调用导航开始服务：

```bash
cd ~/restaurant_2026_ws
bash scripts/run.sh navigation-arm --confirm-route --skip-build
```

该模式会启动同一套底盘、定位导航与机械臂服务，但不会启动相机或 AprilTag，也不会自行执行机械臂动作。它发现已有构建或部署事务时会拒绝启动。如果提示编译产物过期，先在没有 ROS 会话时执行：

```bash
cd ~/restaurant_2026_ws
bash scripts/run.sh navigation-arm --jobs 1 --build-only
```

另开第二个终端，所有人工命令先加载环境：

```bash
source /opt/ros/noetic/setup.bash
source ~/restaurant_2026_ws/devel/setup.bash
```

### 先预览，再执行整套动作

先列出 `arm_sequences` 下全部名称，再预览任意一张动作表。名称没有保留字，
即使动作表叫 `cup`，程序也不会要求它必须抓杯、倾倒或收纳：

```bash
rosrun restaurant_3d_clean manual_arm_sequence.py --list
rosrun restaurant_3d_clean manual_arm_sequence.py cup --target cup1
rosrun restaurant_3d_clean manual_arm_sequence.py cup --target cup2
rosrun restaurant_3d_clean manual_arm_sequence.py trash_drop
```

确认预览、物体位置和全部净空后，真实执行使用：

```bash
rosrun restaurant_3d_clean manual_arm_sequence.py 任意动作表名称 --execute
rosrun restaurant_3d_clean manual_arm_sequence.py cup --target cup1 --execute
```

`--execute` 会立即真实运动，不再要求输入 `EXECUTE`。完整比赛、独立
`vision-arm` 和通用人工脚本只读取同一份正式机械臂配置：

```bash
nano ~/restaurant_2026_ws/src/restaurant_3d_clean/config/restaurant_2026.yaml
```

修改 YAML 后无需编译，但必须重新运行人工脚本或重启已经运行的任务节点。
当前坐标单位为毫米：`x` 是左右横向、`y` 是车头前伸、`z` 是向上高度；
舵机角度单位为 `0.1°`。全部动作位于 `arm_sequences`，用途到动作表名称的
唯一映射位于 `arm_bindings`；车辆对准后的标称目标位于
`vision_pick_targets.cup/trash`。人工脚本不进行车辆视觉对准，直接执行命令行指定的
动作表名称，因此运行前必须把底盘和物体放到已经确认的位置。

动作只有六种：`move` 到一个 XYZ；`path` 沿 `points` 做笛卡尔插值；`claw`
配置 6 号夹爪角度和速度；`servo` 配置任意 1～6 号舵机；`wait` 等待；`sequence`
复用另一张动作表。`name` 只用于日志，可省略或重复；额外 YAML 字段会被当作备注，
不会因为词条名称或无害元数据拒绝运行。预检查只校验有限数字、动作所需字段、舵机
协议/软件边界和真实运动学：`move` 只检查终点，只有明确写成 `path` 才检查它实际
要发送的插值点。程序不再因为两个独立 `move` 相距较远而假设中间必须走直线。
一个 `move` 也可以不用固定 x/y/z，改写 `targets: {任意键: XYZ}`。完整比赛使用
当前路线点已经解析的 `task_ref` 选择，人工入口使用 `--target <键>`；缺少该键或
拼错键会在连接 ROS 前报出可用选项，不会发送机械臂指令。当前杯子收纳释放点分别为
`targets.cup1/cup2`，两者可以独立标定，不影响前面的抓取、倾倒和夹爪动作。
执行阶段不是“发出即成功”：`move`、`claw` 和 `servo` 必须收到对应舵机的新鲜
位置反馈并连续进入容差；`path.points` 中每一个操作者显式填写的途径点/终点也
必须用同样反馈确认，到位后才进入下一段。程序在两个显式点之间自动生成的内部
插值采样只做逆解、软件限位和命令接受检查，然后按配置间隔连续下发，不逐点等待
物理到位。显式点未确认、反馈超时或任一服务失败时立即终止整张动作表。
完整任务日志会在每步真正完成后写出 `ARM_SEQUENCE_STEP_CONFIRMED`，
每个 path 显式点另写 `ARM_PATH_WAYPOINT_CONFIRMED`；人工入口会逐点打印到位确认，
再打印“已完成，允许执行下一条动作”。
`path.period_s`（省略时使用 `pick_path_period_s`）是相邻内部插值命令的下发间隔，
不是整条轨迹总时间；`path.settle_s` 则只在最后一个显式点已经反馈到位后追加。

抓取后的倾倒、收纳、投放、退出和回收也都在同一文件中，例如：

```yaml
vision_pick_targets:
  cup:   {x: 0.0, y: 305.0}
  trash: {x: 0.0, y: 305.0}

arm_sequences:
  cup_pick:
    # 每一行都是真实动作；此处仅示意，正式文件保存完整动作表。
    - {name: "张开纸杯夹爪", action: claw, angle: 600, speed: 300}
    - name: "伸到杯心"
      action: path
      frame: task
      points:
        - {x: 0.0, y: 325.0, z: 160.0}
    - {name: "轻夹纸杯", action: claw, angle: -200, speed: 120}
  cup:
    - {action: sequence, sequence: cup_pick}
    - name: "右侧餐具收纳盒释放点"
      action: move
      targets:
        cup1: {x: 145.0, y: 0.0, z: 200.0}
        cup2: {x: 145.0, y: 0.0, z: 200.0}
    - {name: "松开水杯", action: claw, angle: 600, speed: 300}

arm_bindings:
  collect_cup: cup
  vision_cup: cup_pick
```

`arm_sequences.trash_drop` 不会从投放点直接横扫到折叠姿态：松爪后先沿
同一动作表中的 `path` 连续退出，从
`(0,330,160)mm` 依次边后撤边抬高到 `(0,310,175)`、`(0,305,190)`、
`(0,305,200)mm`，再退回 `(0,300,200)mm`，最后调用 `arm_sequences.idle`。完整
比赛使用同样的退出几何。低于雷达的垃圾桶继续作为静态地图障碍保留；底盘在桶外准备点先做 scan-map 定位复核，再沿 YAML 已验证的固定航向低速直进。程序每隔约 `0.15s` 在桶内安全圆中搜索机械臂候选，并用同一个通用解释器验证平移后的 `drop_trash` binding：所有 `move` 终点必须可达，只有动作表中明确写出的 `path` 才逐点检查插值。任何真实动作不可达都不会松爪，直进失败则沿实际 odom 距离安全退回并自动跳过本次投放。

人工程序不调用会把机械臂竖直展开的 `zero_service`，也不插入 YAML 之外的隐藏动作。
动作表必须自行写明起始安全点、退出、折叠和待机合爪。若上次流程被中断或机械臂被
手动挪动，程序并不知道当前 XYZ，必须先低速人工恢复到动作表预期的安全姿态再运行。

### 单点 XYZ 和夹爪调试

先把候选 XYZ 写入一张临时命名的 `arm_sequences` 动作表，再使用
`manual_arm_sequence.py <名称>` 预览；这样离线校验与完整比赛使用同一个解释器，
不会维护第二套姿态检查脚本。`navigation-arm` 已启动后，可以逐步真实调用。
以下示例依次为松爪、高位移动、
纸杯轻夹、保持夹持移动、旋转 5 号腕部、释放：

```bash
rosservice call /upros_arm_control/claw_position_service "target_angle: 600
speed: 300"

rosservice call /upros_arm_control/arm_position_service "x: 0.0
y: 305.0
z: 200.0"

rosservice call /upros_arm_control/claw_position_service "target_angle: -200
speed: 120"

rosservice call /upros_arm_control/arm_position_service "x: 0.0
y: 300.0
z: 200.0"

rosservice call /upros_arm_control/servo_position_service "servo_id: 5
target_angle: -1350
speed: 50"

rosservice call /upros_arm_control/claw_position_service "target_angle: 600
speed: 300"
```

当前夹爪约定为 `+600` 全开、`-600` 历史全闭；纸杯当前为 `-200/120`，垃圾为 `-400/180`。控制链已经接入六路位置反馈，服务只有在对应目标进入容差后才成功；但仍没有夹持力、电流或堵转反馈，所以到位不等于抓稳，也不能判断纸杯是否被压坏。

### 回收机械臂并结束

停止最小环境前，先在第二个终端把无负载夹爪闭合并送入当前折叠待机点：

```bash
rosservice call /upros_arm_control/claw_position_service "target_angle: -600
speed: 120"

rosservice call /upros_arm_control/arm_position_service "x: 0.0
y: 130.0
z: 200.0"
```

确认机械臂已经安全折叠后，回到运行 `run.sh navigation-arm` 的第一个终端按 `Ctrl+C`，或在第二终端运行 `bash scripts/run.sh navigation-arm --stop`。不要把 `/upros_arm_control/zero_service` 当作收回命令；它是旧的机械零位测试，会让机械臂竖直展开。

需要导航和人工机械臂联合调试时，始终使用同一底盘驱动链：

```bash
cd ~/restaurant_2026_ws
bash scripts/run.sh navigation-arm --confirm-route --skip-build
```

该模式的导航状态机不会自动执行机械臂；仍需在第二个终端运行上述人工脚本。`--confirm-route` 只能在当前地图和现场路线已经逐点确认后由操作者填写。

核心文件：

- `src/restaurant_2026.cpp`：机械臂集成比赛总流程；动作点姿态略超门限时先原地精调，导航无进展或 `ABORTED` 时先做 scan-map 定位复核，再清图、短退并回到历史安全点；
- `include/restaurant_3d_clean/arm_sequence.hpp`：完整任务使用的通用动作表解析、binding 和复用展开器；
- `include/restaurant_3d_clean/trash_drop_region.hpp`：垃圾桶安全圆候选生成器；每个候选交回通用动作表解释器验证，不再另写一套路径规则；
- `src/restaurant_navigation_only.cpp`：按当前列表逐点测试导航；允许 0 个 `do`，与完整模式共用自动局部重定位、路线回退和自动跳点逻辑；
- `launch/restaurant_2026.launch`：完整任务一键启动入口；
- `rviz/restaurant_full.rviz`：完整比赛专用全屏布局；左下角显示带动态检测框的相机图，主地图显示二维码 field 红线；
- `launch/restaurant_navigation_only.launch`：仅启动底盘、定位导航、RViz 和导航流程；
- `launch/navigation_calibration.launch`：只启动底盘定位链、正式 field sidecar 发布器和 RViz，明确不启动 `move_base`，供四点场地标定使用；AMCL 初值必须由一键脚本验证后显式传入；
- `launch/mapping_session.launch`：建图、低负载 RViz、原始 rosbag、持久化诊断与底层整机启动入口；
- `config/restaurant_2026.yaml`：视觉提前接管、底盘标称中心窗口、垃圾桶区域投放、机械臂、夹爪和舵机参数；`arm_sequences` 保存全部真实移动、连续路径、夹爪、舵机、等待和复用步骤，`arm_bindings` 把完整比赛、视觉专项和人工入口映射到这些动作表，不再维护第二套配置或在 C++/Python 中隐藏生成路径；
- `config/navigation_route_2026.yaml`：以场地左下角为 `(0,0)`、右为 `+x`、上为 `+y` 保存五个物品 `reference_points` 和唯一 `route_points` 顺序列表；停车点可写绝对 `x/y`，也可写 `ref + dx/dy`。`ref` 只计算停车坐标，不与 `do` 绑定；可选 `task_ref` 独立指定任务对象，未写时选择离停车点最近的同类物体。完整任务、仅导航、RViz 和日志共同解析它；`yaw_deg` 统一为 `0–360°`，省略 `do` 只导航经过，三个高层机械臂指令为 `collect_cup`、`pick_trash`、`drop_trash`，其数量和顺序不受预检限制。
- `config/localization_recovery_2026.yaml`：完整/仅导航共用的停车 scan-map 评分、当前 AMCL 两级局部搜索、最近可信 map/odom 锚点预测、AMCL `/initialpose` 验收、无进展触发和自动跳点上限；不修改静态地图，也不启用随机全局撒粒子。
- `config/run_logging_2026.yaml`：持久化轨迹/定位摘要、逐进程 CPU、TF 等待和落盘频率；
- `config/tags_2026.yaml`：Tag 1/Tag 2 的 `tag36h11` 尺寸配置。官方 PDF 最外黑框为 12 格、检测边长为中间 8 格，因此现场外框为 `5cm` 时必须填写 `size=3.333cm`，不能直接写 `5cm`。
- `scripts/manual_arm_sequence.py`：按名称列出、预览或执行任意 `arm_sequences` 动作表。
- `scripts/restaurant_run_logger.py`：记录每个时刻的 field 位姿、最近路线点、速度命令和动作；另以 5Hz 汇总雷达、轮速、AMCL、粒子云及 `map→odom`，以 1Hz 保存逐进程 CPU/RSS，并保存地图、PGM、sidecar、路线哈希及可获得的 Git 提交；正式 launch 同目录保存原始 `navigation_diagnostics.bag`；
- `scripts/restaurant_field_position_publisher.py`：按固定 `5Hz` 广播 `/restaurant_navigation/field_position`，消息中直接给出统一 field `x/y`；
- `scripts/restaurant_route_marker_publisher.py`：发布全部导航点和顺序；所有点平时缩到 `0.4`，当前点在普通导航或 `do` 的视觉接近、垃圾桶接近和机械臂执行期间动态使用原尺寸红色箭头，完成后恢复；同时发布可独立开关的 field `0.1m` 网格、field 轴与原始 map 原点对照层；
- `scripts/restaurant_tag_rviz_publisher.py`：只读订阅 AprilTag 位姿，按检测时间戳把相机光心和二维码中心变换到 `field`，发布红色码线、青色光心与黄色诊断射线；不发布速度、导航目标或机械臂命令；
- `scripts/restaurant_trajectory_image_recorder.py`：作为独立 subscriber 记录上述 `x/y` 流，拒绝零时间戳、陈旧或未递增样本，并在任务结束时自动生成地图轨迹 SVG；
- `scripts/plot_restaurant_run.py`：生成场地轨迹、时间—位置和时间—动作 HTML 报告。
- `scripts/plot_trajectory_on_map.py`：输入任意数量的有序点和 ROS 地图/普通图片，生成从冷色到暖色的自包含 SVG 轨迹图；兼容现有 `trajectory.csv`。
- `scripts/navigation_field_calibrator.py`：按右下、左下、右上、左上采集四个底盘中心参考点；可在人工搬车后自动调用 AMCL 全局定位与静止雷达更新，质量合格后拟合并输出 `field_origin_in_map`。
- `scripts/restaurant_field_frame_aligner.py`：只在 GMapping 建图链中从 `/map` 外框计算候选坐标；严格检查起点模型误差，建图保存时生成带 UTC 时间、完整参数指纹和地图 YAML/PGM SHA-256 的 `<地图名>.field.yaml`。固定地图标定和预览不再调用它。
- `scripts/mapping_diagnostics_logger.py`：建图时按统一 UTC/会话时间记录逐帧激光时序、扫描结束后传输延迟、GMapping 有效更新、三路位姿、IMU、TF 修正、地图刷新、速度命令以及各关键进程 CPU/内存/温度；高频原始消息全部进 bag，CSV 采用低开销索引采样，每 2 秒输出摘要，退出时生成 `summary.json`。
- `scripts/vision_guided_pick.py`：`run.sh vision-arm` 使用的一次性视觉微调实现，不直接作为操作者入口；完整比赛仍由 `run.sh full` 启动。
- `config/manual_field_map_2026.yaml` 与 `scripts/generate_manual_field_map.py`：用中文尺寸配置生成 1cm 正式占据栅格、零外参 field sidecar，并支持逐字节只读校验；桌子、垃圾桶和走廊挡板均进入静态地图，出发区标记不作为障碍。
- 工作空间 `scripts/internal/mapping_watchdog.sh`：由 `mapping.sh` 调用，核验主脚本和 roslaunch 的 PID/启动时钟；主终端异常关闭时只停止该次建图独立进程组。
- `scripts/field_asset_validator.py`：正式启动前验证 sidecar 状态、完整质量指标、生成参数、地图哈希、任务字段和目标完整 footprint，并从 `route_points` 第一行计算 AMCL map 初值；完整与仅导航模式都允许任意数量、任意顺序的合法 `do`。
- `scripts/restaurant_field_frame_publisher.py`：正式运行、固定地图四点标定和只读预览都只从验证通过的 sidecar 发布唯一静态 `map -> field`；不再在线重算第二套外参。
- `launch/field_frame_preview.launch` 与 `bash scripts/mapping.sh preview`：不启动底盘或导航，先验证正式 sidecar，再只读显示同一套 `map -> field` 和 `0.5m` field 网格。
- `docs/自动场地坐标系.md`：自动建系原理、当前外参、建图联动、独立预览和正式运行约束。
- `bash scripts/mapping.sh calibrate`：固定加载正式地图，一键启动底盘、雷达、AMCL、RViz 和带雷达重定位的四点采集器；不启动 `move_base`。
- `logs/`：Git 跟踪目录占位，但忽略实际运行内容；比赛运行写 `restaurant_2026_runs/`，每次建图无论成功失败都把 CSV、配置快照、终端摘要和原始 `mapping.bag` 持久化到 `mapping_sessions/mapping_<UTC>_<地图名>_<PID>/`。
- `upros_navigation/maps/restaurant_2026.yaml/.pgm`：按 `3m × 3m` 赛场尺寸生成的 `400 × 400`、`0.01m/格` 正式手工几何地图；`restaurant_2026.field.yaml` 把 `map` 与 `field` 设为重合，并绑定几何配置、YAML、PGM 的 SHA-256。该绑定只证明文件内部一致，首次实机运行前仍须检查雷达与围板、桌子、垃圾桶重合。

## 保留模块与职责

| 模块 | 比赛中的作用 |
| --- | --- |
| `restaurant_3d_clean` | 编排导航、到点直接执行 `do`、机械臂抓取/投放/倾倒和失败恢复。 |
| `upros_bringup` | 一键启动 W2A 底盘、雷达、IMU、机械臂和 TF；相机默认关闭。 |
| `zoo_bringup` | 通过串口驱动 W2A 底盘、读取编码器并收发舵机命令。 |
| `zoo_description` | 提供 W2A 的 URDF 和三个实际引用的网格。 |
| `bluesea2` | 发布 E200 激光雷达 `/scan`。 |
| `handsfree_ros_imu` | 发布 B9 原始 IMU，并校准后输出 `/imu/data`。 |
| `orbbec_camera` | 发布 Orbbec 彩色/深度图像和相机信息，供 AprilTag 使用。 |
| `upros_odometry` | 融合 `wheel_odom` 与 IMU，提供 `odom_combined` 和 `/odom`。 |
| `upros_lidar_filter` | 清理无效距离与孤立回波，并用 IMU z 角速度把每束雷达旋转补偿到扫描中点，发布 `/scan_filtered`。 |
| `upros_navigation` | 启动 GMapping，或启动地图服务器、AMCL 与 `move_base`。 |
| `teb_local_planner` | 为 W2A 生成低速局部轨迹。 |
| `costmap_prohibition_layer` | 将比赛禁行区域加入导航代价地图。 |
| `upros_arm` | 校验逆运动学目标并发布机械臂/夹爪舵机指令。 |
| `upros_message` | 定义机械臂服务及单/多舵机消息。 |

其他赛项、车型和教学示例已移入本机 `.ignored/other_competitions/`，不会部署或上传 GitHub。

## 三个操作者入口

`restaurant_2026_ws/scripts/` 顶层只保留三个入口：

```powershell
# Windows：事务烧录；默认部署、编译并保留小车地图
.\restaurant_2026_ws\scripts\flash_robot.bat --help
```

```bash
# Linux/小车：建图、四点标定、只读 field 预览和手工地图生成
bash scripts/mapping.sh --help

# Linux/小车：只导航、导航+机械臂、完整比赛、视觉专项
bash scripts/run.sh --help
```

运行模式固定为：

```bash
bash scripts/run.sh navigation --confirm-route --skip-build
bash scripts/run.sh navigation-arm --confirm-route --skip-build
bash scripts/run.sh full --confirm-route --skip-build
bash scripts/run.sh vision-arm --skip-build
```

前三种导航模式都保留 field/路线确认；`vision-arm` 不读取地图或路线，也不启动雷达，但保留构建/部署互斥、ROS 硬件独占、轮式里程计、累计运动包络、TF 和机械臂安全门禁。正式手工地图只改中文几何配置：

```bash
bash scripts/mapping.sh manual-map
bash scripts/mapping.sh manual-map --check
```

生成入口会取得工作空间构建锁，并在检测到部署、构建或 ROS 进程时拒绝改图；该命令不编译，也不启动 ROS。
W2A 底盘驱动还会对 `/cmd_vel` 做有限值检查、速度限幅和 `0.5s` 断流停车；这层看门狗独立于键盘操控脚本的按键超时。

启动完整系统必须使用工作空间脚本，让它先验证地图/sidecar/路线并计算 AMCL 初值：

```bash
bash scripts/run.sh full --confirm-route --skip-build
```

完整任务会在预检阶段直接执行 `arm_bindings.idle` 指向的回收动作表，从不调用会使机械臂竖直展开的归零服务。首次回收前不读取机械臂状态，也不检查可能刚好超过消息年龄门限的 local costmap；回收完成后才清图、等待新雷达和 move_base 内部代价地图更新，再检查静态路线并进入 `WAIT_START`。此时底盘保持静止，裁判吹哨并允许启动后调用 `rosservice call /restaurant_2026/start`，程序会直接开始导航，不再重复摆臂。路线预检只检查字段、任务顺序、场地边界和每个目标处半径 `0.15m` 的完整圆形 footprint（另加 `0.01m` 目标净空），不限制相邻点距离、进场方向或容差与段长关系，也不把点间连线误当成真实轨迹。运行时继续检查递增且新鲜的定位、定位跳变、局部代价地图硬碰撞、视觉微调的雷达扫掠圆与里程计、机械臂整段逆解和服务超时。每个 `route_points` 点都必须单独填写 `position_tolerance_m`、`yaw_tolerance_deg` 与 `timeout_s`；普通 `move_base` 使用该点时限，精确进场的初转、直行和末转共享同一个点级截止时间，`0` 表示不设点级总时限。两类执行器都会在超时前复核逐点容差，已经进入允许范围就接受。任意可恢复失败先立即取消目标并停车；若 scan-map 失配，再保持零速 `1s` 获取静止扫描、局部重定位后重发目标。当前正式手工地图和全局 costmap 均为 `0.01m/格`；新 GMapping 诊断会话仍使用 `0.02m/格`。正式上场前仍必须复核雷达叠图、导航点、相机/Tag 外参和机械臂坐标，并分阶段守急停验证。
正式导航把雷达/AMCL 有效量程限制为 `4.5m`、每次最多使用 120 束，并关闭已知起点比赛中的随机全局恢复。比赛状态机在每个普通路线点停车时用静态地图做独立 scan-map 复核，并保存同时刻 map/odom 锚点；后续 AMCL 若偏出普通 `±0.35m` 搜索范围，会先用该锚点和连续 odom 预测新的局部中心，而不是在 3m 对称场地全局撒粒子。低于雷达的垃圾桶没有回波并不会被当成定位错误，因为评分只检查实际激光端点能否落在地图障碍附近。垃圾桶仍留在静态地图中阻止全局路径穿越实体，最后接近则使用其 `reference_points.bin` 几何、odom、固定航向和实时雷达硬保护，不依赖桶产生回波。人工搬车后仍须显式雷达重定位；锚点恢复只适用于机器人由轮子连续运动后的比赛内漂移。正式 launch 还会在同一个运行目录保存原始 scan/轮速/AMCL/`/initialpose`/TF bag、5Hz 定位摘要和 1Hz 逐进程 CPU。这些定位与机械臂参数仍须实机验收。

默认完整任务会启动并等待相机检测链；抓取点必须完成二维码车辆二次对准。仅为排查相机或现场码问题时，才在完整启动命令末尾显式添加 `--no-vision`；该模式不代表正式比赛抓取精度已经满足。

仅导航方案及候选路线见 [NAVIGATION_ONLY_GUIDE.md](NAVIGATION_ONLY_GUIDE.md)，六个作业停车点的现场测量和换算见 [导航标定方法.md](导航标定方法.md)，运行日志与轨迹报告见 [RUN_LOGGING_GUIDE.md](RUN_LOGGING_GUIDE.md)，完整操作说明见 [OPERATION_GUIDE.md](OPERATION_GUIDE.md)，实机建图流程见 [MAPPING_GUIDE.md](MAPPING_GUIDE.md)。

提交或推送前可在仓库根运行 `python restaurant_2026_ws/scripts/internal/verify_repository_assets.py`，检查代码、脚本、配置、launch、地图及文档是否都被 Git 跟踪，并核对每份地图 YAML 都引用同仓库内的 PGM。
