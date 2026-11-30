# KYBOT 独立精准停车实验

在已启动的 `kybot_fastlio_localization_chassis.launch.py` 上运行。RViz 使用 **2D Pose Estimate** 完成初始定位。停车节点以 `map → base_link` 为位姿来源，以 YHS `/odom` 确认实测车速，通过 `/cmd_vel_final` 使用现有底盘控制桥、速度仲裁和急停。

## 启动

在项目根目录另开终端。

```bash
cd /home/nvidia/Remote_ctrol
bash scripts/ros2_local.sh run kybot_precision_parking precision_parking
```

默认地图为 `maps/fastlio/map.pcd`。如果定位 launch 指定了其他 PCD，停车节点启动时也加上 `--ros-args -p pcd_map:=/绝对路径/地图.pcd`。单个目标位姿保存在 `~/.ros/kybot_precision_parking/goal.json`，按 PCD 路径和文件版本绑定。

节点启动后等待显式开始。软件急停由操作者解除。实验区域应净空，前向 `/scan` 覆盖范围内的近障碍会中止停车。

```bash
bash scripts/ros2_local.sh topic pub --once /emergency_stop std_msgs/msg/Bool '{data: false}'
```

## 记点和测试

1. 手动把车停到目标姿态，在地面贴停车线和车身中心线。停稳后保存停车点。

   ```bash
   bash scripts/ros2_local.sh service call /precision_parking/save_goal std_srvs/srv/Trigger '{}'
   ```

2. 首次试验从目标倒出去约 1 m，使车头朝向目标，然后停稳并释放手动接管。也可以另开终端启动以下键盘节点。先用小写 `z` 把显示的速度调到约 0.10 m/s，再按方向键位。空格停车，退出键盘节点后再启动实验。

   ```bash
   bash scripts/ros2_local.sh run teleop_twist_keyboard teleop_twist_keyboard \
     --ros-args -r cmd_vel:=/cmd_vel_teleop
   ```

3. 开始停车。停车节点的终端会显示状态和最后误差，在 RViz 也可添加 `Path` 显示并订阅 `/precision_parking/path`，将 Durability Policy 设为 Transient Local。

   ```bash
   bash scripts/ros2_local.sh service call /precision_parking/start std_srvs/srv/Trigger '{}'
   ```

   查看状态或取消。

   ```bash
   bash scripts/ros2_local.sh service call /precision_parking/status std_srvs/srv/Trigger '{}'
   bash scripts/ros2_local.sh service call /precision_parking/cancel std_srvs/srv/Trigger '{}'
   ```

## 首版控制与标定

- 从实际起点计算一条固定的三次贝塞尔路径，端点切线使用实际朝向和记点朝向。起点到目标的直线距离上限默认 3.5 m，停车超时按规划路径长度和速度计算。全程前进，按 0.80 m 最小转弯半径校验和限幅。无法从当前姿态单向进入时，开始命令给出原因。
- 沿路径纯追踪，默认最高 0.10 m/s，最后约 0.35 m 减速至 0.04 m/s。根据当前实测车速与刹车提前量发出零速，然后持续确认底盘停稳。
- 当前刹停提前量由 `stop_margin`、`braking_delay` 和 `braking_deceleration` 估算。先用胶带测直线停车的实际余程，比较多次停车误差，再在节点启动时用 `--ros-args -p stop_margin:=0.03` 这类参数调整。单位分别为米、秒、米每二次方秒。
- 成功条件是停稳后平面距离 ≤ 10 cm 且朝向误差 ≤ 5°。终态时记录纵向、横向和朝向误差。停稳后超差返回失败，等待下一次显式开始。
