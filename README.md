# 餐厅 3D 清洁机器人 - RoboCup 2026

北京工业大学 2026 年中国机器人大赛智能清洁机器人挑战赛项参赛代码。

## 任务

模拟餐厅真实 3D 清洁场景，机器人在 3m x 3m 场地内全自主完成:

1. 从出发区导航至餐桌
2. 识别并抓取纸杯，将残余食物倾倒至车载泔水容器，收纳空杯
3. 识别并抓取桌面垃圾方块，投放至垃圾桶
4. 重复完成第二处清洁
5. 返回出发区

## 硬件

- 底盘: W2A 二轮差速，轮径 9.9cm，轮距 21.6cm
- 主控: ARM 板 + ROS Noetic (Ubuntu 20.04)
- 传感器: 单线激光雷达、Orbbec RGBD 相机、IMU
- 执行器: 6-DOF 伺服机械臂 + 夹爪
- 识别: AprilTag Tag36h11

## 运行

```bash
# 完整比赛
./scripts/run.sh full --confirm-route

# 跳过编译（仅改 YAML 时）
./scripts/run.sh full --skip-build --confirm-route
```

## 调参

`tuning_parameters.yaml` 包含所有可调参数的说明和建议值。配合 `scripts/apply_tuning.py` 可一键注入到源 YAML 文件。

## 路线

全部路点使用 precision_approach（旋转-直走-旋转）。
