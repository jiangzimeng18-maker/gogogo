# 餐厅赛项实机建图操作手册

本手册适用于已部署到比赛机器人的 ROS Noetic / W2A 工作区。目标是为规则规定的 `3m x 3m` 餐厅场地制作一张可供 AMCL 和 `move_base` 使用的地图，并据此重新标定比赛导航目标点。

机器人上的相关路径：

```text
~/restaurant_2026_ws/src/
~/restaurant_2026_ws/scripts/
```

机器人上的文档路径：

```text
~/restaurant_2026_ws/src/restaurant_3d_clean/docs/MAPPING_GUIDE.md
```

## 0. 先理解坐标与边界

规则中出发区是固定的物理区域，尺寸为 `0.5m x 0.5m`；整个场地为 `3m x 3m`。这使每次把机器人摆在相同位置和朝向变得可复现，但**并不自动固定 ROS 的 `map` 坐标原点**。

GMapping 使用 `map` 坐标系。通常在出发区以固定朝向启动底盘和建图，里程计从接近 `(0, 0, 0)` 的位置开始，出发区便会落在地图中心附近。摆放误差、轮胎打滑和激光匹配都会带来偏差，所以每次重新建图后都必须重新检查地图目标点。

路线使用固定的比赛场地 `field` 坐标：左下角为 `(0, 0)`，向右为 `+x`，向上为 `+y`，右上角为 `(3, 3)`。建图会同步运行自动外框识别服务，在保存 `PGM/YAML` 时额外生成同名的 `<地图名>.field.yaml`；该报告是 `field_origin_in_map` 的唯一真值，路线文件不再保存第二份外参。

当前 `upros_navigation/launch/gmapping.launch` 中的参数为：

```xml
<param name="xmin" value="-4.0"/>
<param name="ymin" value="-4.0"/>
<param name="xmax" value="4.0"/>
<param name="ymax" value="4.0"/>
<param name="delta" value="0.02"/>
<param name="throttle_scans" value="2"/>
<param name="map_update_interval" value="5.0"/>
<param name="maxUrange" value="3.4"/>
<param name="maxRange" value="3.5"/>
<param name="kernelSize" value="1"/>
<param name="lskip" value="1"/>
<param name="particles" value="12"/>
```

`delta=0.02` 是每格 `2cm`。初始画布直接预留 `8m x 8m`，看似比旧 `4m x 4m` 大，但可避免 GMapping 的分块地图在首圈远距射线和后续移动时反复按 2 的幂扩张；2026-07-27 的失败日志中旧配置最终扩成 `15.36m x 14.08m`。实测有效雷达最远约 `3.44m`，因此建图链统一裁到 `3.5m`。1800 束激光隔束后仍约 900 束，12 个粒子足以覆盖这个封闭小场地；同一段 rosbag 隔离回放中，候选配置处理了预期的每两帧一帧，GMapping 平均 CPU 从约 `81.6%` 降到 `32.4%`。

雷达原始 `/scan` 时间戳位于一圈扫描起点，扫描本身约需 `0.10s`。建图专用 `/scan_filtered` 会把时间戳移到扫描中点，使 GMapping 的单姿态近似在转弯时更对称；原始消息不改写并完整保存在 bag 中。`map_update_interval=5.0` 只把完整 `/map` 重建与 RViz 刷新降低到约每 5 秒一次，5Hz 的 GMapping 输入和运动阈值更新不受它影响。

W2A 的建图输入链应保持以下分工：

```text
轮子编码器 -> wheel_odom（位置和轮式航向） ┐
                                             ├-> robot_pose_ekf -> odom_combined TF -> GMapping
/imu/data ----------------------------------┘
```

底盘驱动不再把 IMU 航向直接复制进 `wheel_odom`；`robot_pose_ekf` 负责将编码器和 IMU 独立融合，并发布 GMapping 使用的 `odom_combined -> base_footprint` TF。`/odom` 是融合结果的消息桥，供检查和其他节点使用。这样即使 IMU 短暂抖动，也不会把同一份错误航向同时作为两路输入重复放大。正式上场前仍须实机确认左右轮方向和 `diff_wheel_track` 标定值。

## 1. 建图前必须做的准备

1. 将机器人放入规则规定的出发区，保持每次建图相同的朝向。机械臂保持已回收状态；建图 launch 不启动机械臂。
2. 取走杯子、销钉、垃圾块等可移动赛项物体；保留赛场围板、餐桌、垃圾桶等正式固定结构。建图期间不要让人员频繁走入激光区域。
3. 一名人员保持在机器人旁，准备急停或断电。当前默认直行速度为 `0.06m/s`、弧线角速度为 `0.15rad/s`；`j/l` 原地旋转单独使用 `0.35rad/s`，避免低于底盘电机有效死区。不要使用默认高速遥控值。
4. 确认电池充足、雷达无遮挡、底盘轮子可自由转动。不要在机器人已运动时插拔雷达、IMU 或底盘线缆。
5. 先在机器人上做一次纯编译检查。该命令会先构建 `upros_message`，再构建完整底层工作区和赛项包；它不会启动硬件：

```bash
bash ~/restaurant_2026_ws/scripts/run.sh full --skip-deps --build-only
```

6. 当前正式比赛地图名为 `restaurant_2026`，它是由尺寸配置生成的 1cm 手工几何图；新的 GMapping 诊断建议使用 `slam_test` 等名字，避免误覆盖正式图。

仓库现附带 `restaurant_2026.yaml/.pgm`，由 `config/manual_field_map_2026.yaml` 生成，包含外围挡板、走廊挡板、餐桌和垃圾桶。YAML 使用相对图像路径，可在任意克隆目录加载；`map` 与 `field` 坐标重合。几何图不会体现施工误差、雷达外参误差或现场临时物体，因此每次部署后仍须复核全部路线点和雷达叠合效果。

只修改中文几何配置后，成套重新生成或校验正式图：

```bash
cd ~/restaurant_2026_ws
bash scripts/mapping.sh manual-map
bash scripts/mapping.sh manual-map --check
```

## 2. 一键启动建图会话（推荐）

仓库提供一键会话脚本，自动启动建图必需的 W2A 底盘、雷达、IMU、TF、GMapping、低负载 RViz、原始 `rosbag` 和诊断记录器，并额外打开一个键盘操控终端。相机和机械臂在建图时关闭，以降低弱电脑负载并避免无关硬件动作：

```bash
source /opt/ros/noetic/setup.bash
source ~/restaurant_2026_ws/devel/setup.bash
chmod +x ~/restaurant_2026_ws/scripts/mapping.sh
bash ~/restaurant_2026_ws/scripts/mapping.sh map --map-name slam_test
```

操控窗口按键：

```text
i       前进                 ,       后退
j       左转                 l       右转
u/o     前进并转向           m/.     后退并转向
k 或空格 停止
+/-     调整速度
Ctrl-C  退出操控终端
```

建图完成后，回到**启动脚本所在的主终端**输入 `q` 并回车。脚本会调用 `map_saver` 保存：

```text
~/restaurant_2026_ws/src/upros_navigation/maps/restaurant_2026.yaml
~/restaurant_2026_ws/src/upros_navigation/maps/restaurant_2026.pgm
~/restaurant_2026_ws/src/upros_navigation/maps/restaurant_2026.field.yaml
```

随后脚本只关闭本次会话启动的 `roslaunch`、GMapping、RViz 和操控终端；不会使用全局 `pkill`，也不会主动关闭脚本启动前已经存在的 ROS 主节点。正常退出先停止遥控并发布零速，再给 roslaunch 最多 5 秒正常收尾，必要时只升级停止本次独立进程组。独立看门狗会在主终端被直接关闭或脚本异常消失时接管清理，避免留下孤儿 GMapping/RViz/rosbag。若地图文件已存在，脚本会拒绝覆盖，确认后可加 `--force`。

若自动 field 质量未通过，正式地图不会被替换；本次失败的地图、`needs_review` sidecar、原因和 roslaunch 日志会保留到 `logs/calibration/field_needs_review_<时间>_<地图名>/`，供定位雷达外参或地图问题。

每次会话无论成功还是失败，日志都会持久化到：

```text
~/restaurant_2026_ws/logs/mapping_sessions/mapping_<UTC时间>_<地图名>_<PID>/
```

主终端每 2 秒输出一行带 UTC 和会话秒数的摘要，并在激光断流、时间戳落后、里程计断流、TF 缺失、`map->odom` 修正突跳、CPU 饱和、内存不足或过热时立即输出 `WARN`。目录中的关键文件为：

| 文件 | 内容 |
| --- | --- |
| `mapping.bag` | `/scan`、`/scan_filtered`、GMapping entropy、IMU、三路里程计、TF、地图、速度和 ROS 日志的原始消息，可精确回放 |
| `diagnostics_console.log` | 与主终端一致的 2 秒摘要和异常秒点 |
| `diagnostic_events.csv` | 只保留异常/启动事件，适合先按时间筛查 |
| `teleop_events.csv`、`cmd_vel.csv` | 每次按键和底盘实际收到的 10Hz 速度命令 |
| `scan_raw_stats.csv`、`scan_filtered_stats.csv` | 每帧激光的接收时间、消息时间、帧间隔及“扫描结束后传输延迟”；1800 束有效点统计按 2Hz 抽样，空列不是零点 |
| `wheel_odom.csv`、`fused_odom.csv`、`ekf_odom.csv`、`imu.csv` | 编码器、融合里程计和 EKF 位姿；IMU CSV 为 20Hz 索引，200Hz 原始消息仍在 bag |
| `gmapping_updates.csv` | 每次 GMapping 有效更新的 entropy 与时间，可直接看运动期间是否算不过来 |
| `tf_pose.csv` | 5Hz 的 `map/odom_combined/base_footprint` 位姿、单步跳变量和机器人所在位置 |
| `system_metrics.csv` | 1Hz 整机 CPU、负载、可用内存、温度、频率、磁盘/网络吞吐、bag 大小，以及 GMapping/RViz/rosbag/诊断器/雷达/EKF 各进程 CPU 与内存 |
| `rosparams_start.yaml`、`config_snapshot/` | 本次实际参数与关键配置快照，防止事后把不同版本混在一起 |
| `summary.json` | 正常关闭时生成的整场最大间隔、最大延迟、最大位姿跳变和异常清单 |

因此看到地图在某次转弯开始错位时，先记住主终端显示的 UTC 或 `+秒数`；即使没来得及记，`diagnostic_events.csv` 也会保存候选异常秒点。不要删除或只截取单个 CSV，分析时应把整个会话目录取回。

主脚本还支持：

```bash
bash ~/restaurant_2026_ws/scripts/mapping.sh --help
bash ~/restaurant_2026_ws/scripts/mapping.sh map --map-name slam_test --linear 0.06 --angular 0.15 --spin-angular 0.35
```

脚本要求在有图形桌面（`DISPLAY`）的 Ubuntu/ROS Noetic 终端运行；通过纯 SSH 无图形转发的终端不能自动打开 RViz 和操控窗口。

如果当前机器人还没有这些脚本，在 Windows 仓库根目录使用唯一烧录 BAT；不要直接 `scp -r` 覆盖工作空间，也不要再分别拼接底层包和赛项包：

```powershell
.\restaurant_2026_ws\scripts\flash_robot.bat --jobs 1 --keep-route
```

烧录入口会执行网段/TCP 22/SSH 认证预检、事务切换、单一构建锁、哈希验收和失败回滚；默认保留小车地图，`--keep-route` 额外保留小车路线。本版包含 C++ 雷达中点时间戳修正，必须编译；弱电脑可用 `--jobs 1`。建图产生的新地图必须先拉回本机、纳入 Git；只有明确决定覆盖正式地图时才在烧录命令中添加 `--with-map`。

## 3. 核对 GMapping 保守基线

仓库已经把初始地图边界设置为：

```xml
<param name="xmin" value="-4.0"/>
<param name="ymin" value="-4.0"/>
<param name="xmax" value="4.0"/>
<param name="ymax" value="4.0"/>
```

当前完整地图发布间隔为 `5s`、线/角更新阈值为 `0.08`、粒子数为 `12`、激光隔束匹配、GMapping 输入 5Hz，雷达上限为 `3.5m`。这些值由同一份实测 rosbag 的隔离对照得出，仍需下一次短距离实机复核地图闭合质量；它们不能替代轮径、轮距、雷达固定或错误里程计的物理修复。

## 4. 手工启动方式（脚本不可用时）

以下每个终端都在机器人上执行。除 `roscore` 外，均加载 ROS 和底层工作区：

```bash
source /opt/ros/noetic/setup.bash
source ~/restaurant_2026_ws/devel/setup.bash
```

### 终端 1：ROS 主节点

```bash
roscore
```

保持该终端运行。

### 终端 2：底盘、雷达、IMU 与 TF

```bash
source /opt/ros/noetic/setup.bash
source ~/restaurant_2026_ws/devel/setup.bash
roslaunch upros_bringup bringup_w2a.launch start_camera:=false start_arm:=false
```

该命令会启动 W2A 底盘驱动、激光雷达、IMU、`robot_pose_ekf` 以及 `base_footprint`、`base_link`、`laser_link` 等 TF；建图不启动相机和机械臂服务。

### 终端 3：GMapping

```bash
source /opt/ros/noetic/setup.bash
source ~/restaurant_2026_ws/devel/setup.bash
roslaunch upros_navigation gmapping.launch
```

当前 `gmapping.launch` 会启动 `blob_lidar_filter` 和 `slam_gmapping`。它将过滤后的 `/scan_filtered` 作为 scan 输入，使用 `odom_combined -> base_footprint` 作为里程计链，并发布 `/map`。

新建图会话使用 `delta=0.02m/格`，当前正式手工几何图独立使用 `0.01m/格`。两个分辨率服务于不同资产：GMapping 用于实测诊断，手工图用于规则尺寸导航。该参数只在对应生成过程启动时读取；严禁只修改现有地图 YAML 的 `resolution`，否则会把整张地图的物理尺寸错误缩放。GMapping 新地图保存后必须重新生成并验收同名自动 field sidecar；手工图则必须由 `manual-map` 命令成套重建。导航局部滚动 costmap 仍独立使用 `0.025m/格`。

### 终端 4：RViz 观察地图

```bash
source /opt/ros/noetic/setup.bash
source ~/restaurant_2026_ws/devel/setup.bash
rosrun rviz rviz -d "$(rospack find restaurant_3d_clean)/rviz/mapping_diagnostics.rviz"
```

建图专用 RViz 固定坐标系为 `field`，帧率限制为 `2Hz`，只显示 `/map`、`/scan_filtered`、机器人模型、融合里程计和自动坐标标记；不会订阅导航 costmap/path。地图保持灰度、网格使用低透明度中性灰、过滤后激光统一显示为红色单像素点，不再按强度生成彩虹色，也不再使用会被米制尺寸放大的方块样式；场地坐标轴与机器人朝向仍保留必要的区分色。建图前确认激光点随机器人姿态正确移动，地图不会持续漂移。

### 终端 5：低速键盘遥控

机器人已安装标准 ROS 包 `teleop_twist_keyboard`。先确保键盘焦点位于这个终端，再执行：

```bash
source /opt/ros/noetic/setup.bash
rosrun teleop_twist_keyboard teleop_twist_keyboard.py _speed:=0.06 _turn:=0.35
```

常用按键：

```text
      u    i    o          i: 前进
      j    k    l          ,: 后退
      m    ,    .          j/l: 左/右转

k 或空格: 立即发送零速度
q/z: 同时增/减线速度与角速度上限
w/x: 仅增/减线速度上限
e/c: 仅增/减角速度上限
Ctrl-C: 退出遥控程序
```

任何异常、雷达数据丢失、机器人接近围板或行人进入场地时，先按 `k` 或空格停车，再处理问题。

## 5. 建图前的 60 秒检查

在任意已加载工作区的终端依次检查：

```bash
rostopic hz /scan
rostopic hz /scan_filtered
rostopic echo -n 1 /map/info
rostopic echo -n 1 /wheel_odom
rostopic echo -n 1 /robot_pose_ekf/odom_combined
rostopic echo -n 1 /odom
rosrun tf tf_echo odom_combined base_footprint
```

- `/scan` 和 `/scan_filtered` 都应持续输出频率；`/scan_filtered` 没有数据时，不要开始建图。
- `/wheel_odom` 静止时位置和航向应接近零；缓慢原地转动时，航向应连续变化，不能突然跳变。
- `/robot_pose_ekf/odom_combined` 和 `/odom` 都应持续有消息，且不能出现 `NaN`/`Inf`。
- `/map/info` 应能看到地图的 `resolution`、`width`、`height` 和 `origin`。
- `tf_echo` 应持续刷新平移和姿态；静止时数值只能小幅抖动，推动或遥控时应连续变化。

按 `Ctrl-C` 可以结束 `rostopic` 或 `tf_echo` 的观察，不会结束其他终端中的节点。

## 6. 实际行驶路线与建图动作

1. 在出发区原地等待 3 到 5 秒，让雷达、IMU 和里程计稳定。
2. 缓慢驶离出发区，沿走廊中心前进。保持机器人与围板、桌腿和垃圾桶至少有安全余量。
3. 以低速沿场地可通行区域做闭环路线：先走主走廊，再绕桌子和垃圾桶外侧，最后沿接近围板的通道回到出发区附近。
4. 每次转弯尽量平滑、慢速。避免原地高速旋转、撞围板、车轮空转和急停急起；这些都会破坏里程计与激光匹配。
5. 让同一段围板、桌子或垃圾桶至少被从两个方向观测一次。回到已走过的区域时，RViz 中已有墙线应重合，而不是产生平行重影。
6. 若墙线明显弯曲、重复墙体越来越多或机器人模型脱离激光点，立即按 `k` 停车，放弃本次地图并检查里程计/TF；不要带着错误地图继续跑完整圈。

建图时不要求精确覆盖桌面下方不能通行区域；地图应表达底盘实际能到达的走廊与桌旁操作点。赛项地图主要服务于从出发区到桌边、垃圾桶旁和返航点的导航。

## 7. 保存地图

**保存必须发生在 GMapping 终端仍运行、`/map` 仍在发布时。** 遥控停止后保持终端 2 和终端 3 不退出，另开一个终端执行：

```bash
source /opt/ros/noetic/setup.bash
source ~/restaurant_2026_ws/devel/setup.bash
roslaunch upros_navigation save_map.launch map_name:=1
```

这里的 `map_name` **不带** `.yaml`。`map_saver` 会写入：

```text
~/restaurant_2026_ws/src/upros_navigation/maps/restaurant_2026.pgm
~/restaurant_2026_ws/src/upros_navigation/maps/restaurant_2026.yaml
```

立即核对文件和 YAML 关键字段：

```bash
ls -lh ~/restaurant_2026_ws/src/upros_navigation/maps/1.*
grep -E '^(image|resolution|origin):' \
  ~/restaurant_2026_ws/src/upros_navigation/maps/restaurant_2026.yaml
```

确认保存成功后，保留终端 1 的 `roscore`，再依次在终端 5、4、3、2 按 `Ctrl-C` 结束遥控、RViz、GMapping 和底盘启动。先确保遥控端已发送零速度再退出。

## 8. 用 AMCL 验证保存后的地图

关闭 GMapping 后，重新打开以下终端。若终端 1 的 `roscore` 仍在运行，继续使用它；只有此前已关闭 `roscore` 时才重新运行该命令：

```bash
# 终端 1（仅在 roscore 已关闭时执行）
roscore

# 终端 2
source /opt/ros/noetic/setup.bash
source ~/restaurant_2026_ws/devel/setup.bash
roslaunch upros_bringup bringup_w2a.launch

# 终端 3
source /opt/ros/noetic/setup.bash
source ~/restaurant_2026_ws/devel/setup.bash
roslaunch upros_navigation navigation.launch map_name:=restaurant_2026.yaml

# 终端 4
source /opt/ros/noetic/setup.bash
source ~/restaurant_2026_ws/devel/setup.bash
roslaunch upros_navigation view_nav.launch
```

将机器人摆回建图时的出发区和朝向。在 RViz 选择 **2D Pose Estimate**，在地图上拖拽箭头到机器人的实际位置和朝向；然后小幅前进、后退和转向，使 AMCL 收敛。

验证标准：

- 机器人模型与 RViz 中的墙线、围板和桌子位置一致；
- 小范围移动后模型不应明显跳到另一条走廊；
- 用 RViz 的 **2D Nav Goal** 在安全空旷位置发送一个短距离目标，确认 `move_base` 能规划、避障并到达；
- 第一次导航测试必须有人员在机器人旁准备停车。

## 9. 标定场地坐标并重新检查导航点

重新建图会改变 `map` 坐标。必须使用建图脚本生成并验收同名 `<地图名>.field.yaml`；完整任务与仅导航测试只从其中加载 `field_origin_in_map`。视觉和机械臂参数继续保存在 `config/restaurant_2026.yaml`，不要与 `maps/restaurant_2026.yaml` 混淆。

自动建系实现、质量门槛和独立 RViz 预览命令见 `自动场地坐标系.md`。以下手工点击方法只作为自动识别未通过时的诊断后备，不能绕过 `status: accepted` 的正式报告要求。

先在 RViz 使用 **Publish Point**，分别点击物理场地左下角 `P0` 和右下角 `P1`，从 `/clicked_point` 读取两点的 `map x/y`。诊断计算为：

```text
field_origin_in_map/x   = P0.x
field_origin_in_map/y   = P0.y
field_origin_in_map/yaw = atan2(P1.y - P0.y, P1.x - P0.x)
```

`P0` 到 `P1` 的地图距离应接近 `3m`；偏差明显时先排查地图比例或漂移，不要用坐标变换掩盖坏图。该两点结果只用于诊断，不能手工塞回路线 YAML 或把 `needs_review` 改成 `accepted`；正式 sidecar 必须通过自动建系或四点标定流程生成并保留地图/参数指纹。

完整任务和仅导航共同使用唯一 `route_points` 列表。仅导航调点可以完全不写 `do`；完整比赛才要求在六个作业点写入固定顺序。需要重新记录的内容包括起点、走廊/入口、桌边安全目标和返航到最终出发区的过渡点。

记录方式：使用 RViz 的 **2D Nav Goal** 把机器人带到每个安全操作位。机器人静止后，在终端执行：

```bash
source /opt/ros/noetic/setup.bash
source ~/restaurant_2026_ws/devel/setup.bash
rosrun tf tf_echo map base_footprint
```

输出中记录 `Translation` 的 `map x/y`，以及 `RPY (radian)` 中的 map yaw；按 `Ctrl-C` 停止查询。ROS/TF 内部仍使用弧度，写回完整任务或仅导航路线时需在最后一步转成 `0–360°`。其中 `ox/oy/θ` 就是 `field_origin_in_map`：

```text
dx = map_x - ox
dy = map_y - oy
field_x   =  cos(θ) * dx + sin(θ) * dy
field_y   = -sin(θ) * dx + cos(θ) * dy
field_yaw_deg = degrees(map_yaw - θ) mod 360
```

再把对应格式的数值填写到：

```text
~/restaurant_2026_ws/src/restaurant_3d_clean/config/navigation_route_2026.yaml
```

YAML 在任务 launch 时读取，改完后重新启动任务即可，无需仅为 YAML 改动而重新编译。所有 `field x/y` 都必须位于 `[0, 3]`；导航节点会转换回 `map` 后检查每个目标的半径 `0.15m` 完整圆形 footprint，并额外保留 `0.01m` 目标预检余量，目标之间由 `move_base` 依据代价地图绕障。导航点要以“整个车体跨过区域边界、机械臂有足够操作空间、底盘不碰桌腿、Tag 在相机视野内”为准，而不是只追求坐标精确。垃圾桶安装并重新建图前，不得确认两行 `do: drop_trash` 投放点。

## 10. 常见问题

| 现象 | 优先检查 |
| --- | --- |
| RViz 没有地图 | `gmapping.launch` 是否运行，`rostopic echo -n 1 /map/info` 是否返回。 |
| `/scan_filtered` 无数据 | 雷达驱动、`/scan`、`blob_lidar_filter` 是否运行；不要仅检查 `/scan`。 |
| GMapping 提示 TF 错误 | `rosrun tf tf_echo odom_combined base_footprint`；确认 `bringup_w2a.launch` 与 `robot_pose_ekf` 正常。 |
| 转弯后地图整体剪切/墙线错位 | 保留整个 `logs/mapping_sessions/mapping_*`；优先对齐 `diagnostic_events.csv`、`teleop_events.csv`、`tf_pose.csv` 与 `system_metrics.csv`，判断同一秒是激光断流、TF 修正突跳还是 CPU 饱和。 |
| 主终端显示 `scan_rate_low`/`scan_gap` | 先按 `k` 停车；检查原始与过滤激光速率、GMapping CPU、RViz CPU 和温度，不要继续用坏数据跑完整圈。 |
| `j/l` 有命令但车不转 | 比较 `teleop_events.csv`、`cmd_vel.csv` 和 `wheel_odom.csv`；前两者有角速度而 wheel_odom 不变时属于底盘死区/驱动问题，可小幅提高 `--spin-angular`，不要提高弧线速度。 |
| RViz 地图约 5 秒才刷新 | 这是 `map_update_interval=5.0` 的预期显示节奏，不等于 GMapping 只有 0.2Hz；看 `gmapping_updates.csv` 和主终端 `slam=`。 |
| 输入 `q`/关闭终端后仍有建图进程 | 看当前会话的 `watchdog.log` 与 `session_metadata.txt`；新脚本会在主脚本消失后只清理记录的 roslaunch 进程组。 |
| 地图墙线重影/扭曲 | 低速重建；检查轮胎打滑、碰撞、人员移动、雷达松动和 IMU/里程计漂移。 |
| 保存后找不到地图 | `save_map.launch` 的名称不带扩展名，且保存时 GMapping 必须仍在发布 `/map`。 |
| AMCL 一启动就跳位 | 机器人未放回正确起点，或 2D Pose Estimate 的位置/朝向不对；重新设初始位姿并缓慢移动收敛。 |
| 任务导航到旧位置 | 检查当前地图同名 `.field.yaml` 的哈希/状态，以及 `navigation_route_2026.yaml` 的 `route_points`，按第 9 节重新标定。 |

## 11. 建图完成后的交付物

完成一次可用建图后，应保留并备份以下内容：

```text
upros_navigation/maps/restaurant_2026.pgm
upros_navigation/maps/restaurant_2026.yaml
upros_navigation/maps/restaurant_2026.field.yaml
restaurant_3d_clean/config/restaurant_2026.yaml
upros_navigation/launch/gmapping.launch
logs/mapping_sessions/mapping_<UTC时间>_<地图名>_<PID>/
```

地图文件、GMapping 边界和比赛目标点是一个整体。只替换其中一个文件会导致定位、导航或任务执行坐标不一致。正式确认后，把机器人上的实测变更同步回本仓库并提交到 GitHub。

## 当前验证边界

- 已核对本手册中的工作区路径、GMapping 参数、地图保存 launch、AMCL/move_base launch、RViz 配置和键盘遥控包。
- 尚未用正式 `3m x 3m` 场地、正式赛项物体或实车运行完成本流程；每一步均须由现场人员确认安全后执行。
