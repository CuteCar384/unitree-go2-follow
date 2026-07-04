# go2_follow

GO2 激光雷达跟随包，参考 [jie_deamon](https://github.com/6-robot/jie_deamon) 的跟随算法，点云转 2D 扫描参考 [unitree-go2-slam-toolbox](https://github.com/FishPlusDragon/unitree-go2-slam-toolbox)。

## 架构

```
/utlidar/cloud_base
    -> cloud_accumulation (累积 + 高度滤波)
    -> /go2_follow/cloud_accumulated
    -> pointcloud_to_laserscan
    -> /scan
    -> follow_node (势场避障 + 目标跟随)
    -> /cmd_vel
    -> sdk_bridge (unitree_sdk2_python) -> SportClient.Move()
```

## 依赖（已内置到本仓库）

| 路径 | 说明 |
|------|------|
| `src/go2_follow` | 主功能包 |
| `src/go2_cmd_processor` | 可选 ROS 速度桥接 |
| `src/unitree_api` | unitree ROS 消息 |
| `third_party/unitree_sdk2_python` | Unitree SDK2 Python |

系统依赖：ROS 2 Foxy、`pointcloud_to_laserscan`、CycloneDDS（`~/cyclonedds_ws`）

## 编译

```bash
~/go2_follow_ws/build.sh
source ~/go2_follow_ws/install/setup.bash
```

## 启动

```bash
# 一键启动（推荐）
~/go2_follow_ws/go2_follow.sh

# 首次或改代码后
~/go2_follow_ws/go2_follow.sh --build

# 允许立即运动
~/go2_follow_ws/go2_follow.sh --moving
```

手动启动：

```bash
source /opt/ros/foxy/setup.bash
source ~/cyclonedds_ws/install/setup.bash
source ~/go2_follow_ws/install/setup.bash
ros2 launch go2_follow go2_follow.launch.py
```

启动后浏览器访问 `http://<机器狗IP>:8080`（与 jie_deamon 相同）：
- HTTP `8080`：Web 控制界面
- WebSocket `8890`：雷达点云实时推送
- 双击画布设置跟随目标

## 控制跟随

```bash
# 设置目标点（机器人前方 0.6m）并启动运动
ros2 run go2_follow set_follow_target 0.6 0.0 --start

# 或通过 service
ros2 service call /follow/start std_srvs/srv/Trigger {}
ros2 topic pub /follow/target geometry_msgs/msg/Point "{x: 0.6, y: 0.0, z: 0.0}"

# 停止
ros2 service call /follow/stop std_srvs/srv/Trigger {}

# SDK 动作（趴下/站起/跳舞等）
ros2 topic pub /go2_follow/action_cmd std_msgs/msg/String "{data: 'liedown'}"
ros2 topic pub /go2_follow/action_cmd std_msgs/msg/String "{data: 'standup'}"
ros2 topic pub /go2_follow/action_cmd std_msgs/msg/String "{data: 'dance1'}"

# 列出所有可用动作名
ros2 service call /go2_follow/list_actions std_srvs/srv/Trigger {}
```

## 参数

| 参数 | 默认 | 说明 |
|------|------|------|
| `cloud_in` | `/utlidar/cloud_base` | 输入点云（也可用 `/utlidar/cloud_deskewed`） |
| `moving_enabled` | `false` | 是否发布速度指令 |
| `active` | `true` | 是否启用跟随逻辑 |