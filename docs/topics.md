# 话题契约

`<r>` = robot_01 … robot_06。

## 仿真原生（域 10）

| 话题 | 类型 | 方向 |
|---|---|---|
| `/<r>/control/hardware_commands` | robot_interfaces/JointCommands | zl → sim |
| `/<r>/driver/joint_states` | robot_interfaces/JointStates | sim → zl |
| `/<r>/driver/status` | robot_interfaces/DriverStatus | sim → zl |
| `/<r>/imu/nav_all` | yesense_interface/NavAll | sim → zl |
| `/<r>/camera/{color,depth}/...` | sensor_msgs | sim（默认关闭） |
| `/sim/ball_pose`、`/sim/ball_twist` | geometry_msgs | sim |
| `/sim/ball_contact` | std_msgs/String（JSON） | sim → match |
| `/sim/goal_team_a`、`/sim/goal_team_b` | geometry_msgs/Point | sim |
| `/sim/set_ball_pose`、`/sim/set_ball_twist` | geometry_msgs | match → sim |
| `/sim/set_robot_pose_0N` | geometry_msgs/Pose2D（世界系 x, y, theta） | 工具 → sim（把该机器人站立放到指定位姿 / place the robot there, standing） |
| `/sim/record` | std_msgs/String：`start <绝对路径>.mp4` / `stop` | 工具 → sim（录制 3D 视口：渲染线程 mjr_readPixels，≤30 fps，经 ffmpeg/libx264 写 mp4；视口尺寸变化则自动停止 / record the viewport to an mp4） |
| `/sim/statelog` | std_msgs/String：`start <绝对目录>` / `stop` | 工具 → sim（把 qpos 以 30 Hz 记到 `<目录>/state.bin`，另写 `model.mjb`、`meta.json`，供 `sim_replay` 离线渲染；headless 也可用 / log the state for offline replay, see below） |
| `/sim/view` | std_msgs/String：`lookat_x lookat_y lookat_z distance azimuth elevation`（自由相机）或 `track <1-6> distance azimuth elevation` | 工具 → sim（设置窗口相机 / set the window camera） |
| `/reload_robot_0N`、`/reload_all_robot`、`/reset_robot_0N`、`/reset_ball` | std_srvs/Trigger | 工具 → sim |

## zl 控制栈（域 10）

| 话题 | 类型 | 方向 |
|---|---|---|
| `/<r>/state` | robot_interfaces/RobotState | zl → brain |
| `/<r>/rl_manager/status` | robot_interfaces/RlManagerStatus | zl → brain |
| `/<r>/router/active_intent` | robot_interfaces/RobotIntent | zl → brain |
| `/<r>/odometry/odom` | nav_msgs/Odometry | zl（可选） |
| `/<r>/recovery_state` | std_msgs/UInt8MultiArray | zl（可选） |
| `/<r>/cmd_vel` | geometry_msgs/Twist | brain → zl |
| `/<r>/input/intent` | robot_interfaces/RobotIntent | brain → zl |
| `/<r>/external/head_control` | robot_interfaces/HeadControl | brain → zl |
| `/robot/head_to_base/<r>` | geometry_msgs/PoseStamped | zl → brain（头部相机 optical→torso） |

## 中继与 GT（域 10）

| 话题 | 类型 | 说明 |
|---|---|---|
| `/soccer/ground_truth_pose/<r>` | geometry_msgs/Pose2D | A 队 180° 翻转；brain 直接消费 |
| `/soccer/ground_truth_ball/<r>` | geometry_msgs/Point | 同上 |
| `/<r>/perception/ball` | robot_interfaces/Ball | 基座系球 |
| `/<r>/perception/target_point` | geometry_msgs/Point | 基座系球 |
| `/<r>/perception/target_destination` | geometry_msgs/Point | 基座系进攻球门 |
<<<<<<< HEAD
| `/<r>/perception/target_goal_normal` | geometry_msgs/Vector3 | 基座系进攻方向 |
| `/<r>/perception/obstacles` | geometry_msgs/PoseArray | YOLO 对手/人（相机光学系；`--ball-source yolo`） |
| `/<r>/soccer/debug/detection_img` | sensor_msgs/CompressedImage | YOLO 标注图（jpeg q70，≤15 fps，机器人视觉节点同款绘制；`--yolo` / `--ball-source yolo`；match manager 的 Camera 页与 `tools/rerun_camera.py` 订阅） |

`--ball-source yolo` 时中继的 `perception/ball` 与 `perception/target_point` 由 `tools/yolo_perception.py` 接管，球位置用 `/<r>/head_to_base`（相机光学系→躯干系；该话题无发布者时用 `/<r>/driver/joint_states` 的 `head_yaw/head_pitch` 按 Z01 头部链计算）转到基座系；GT 的 `ground_truth_ball/pose` 仍由中继发布。

`--ball-source fov` 时中继仍发布 GT 球，但只有球在头部相机视场内（Z01 头部链 + `fov_h_deg`/`fov_v_deg`，默认 89°×58°）才发布真实位置；视场外发布 `confidence=0` 的零位球与零 `target_point`。
=======
| `/<r>/perception/target_goal_normal` | geometry_msgs/Vector3 | 基座系门外法线（从门内指向场内；`goal_dir = atan2(-n_y, -n_x)`） |
>>>>>>> 3ca6f5bec8d788d11036fbbb7534eee5ab96c220

## 比赛（域 100，经桥到 10）

| 话题 | 类型 |
|---|---|
| `/soccer/game_controller` | game_controller_interface/GameControlData |
| `/soccer/brain_strategy/<r>` | std_msgs/String |

## 桥接白名单

- 10 → 100：state、joint_states、driver/status、nav_all、rl_manager/status、
  router/active_intent、odometry/odom、recovery_state、GT pose/ball。
- 100 → 10：cmd_vel、input/intent、external/head_control、brain_strategy、GC（可选回读）。
- 不桥接 `/sim/*`、`hardware_commands`、`perception/*` 等内部话题。

## State log format (`/sim/statelog`)

`start <absolute dir>` creates the directory (inside the container: a path the sim can write, e.g.
`/ws/zl_robocup_sim/results/<name>`) and writes three files; `stop` (or the sim shutting down) flushes and closes them.

| File | Content |
|---|---|
| `model.mjb` | the live MuJoCo model (`mj_saveModel`; large, it embeds the meshes) |
| `meta.json` | `nq`, `nbody`, `timestep`, `log_hz`, `robots` (`name` robot_01..06, `body` base body name, `index`, `team`, `active`), `ball` (`body`, `index`) |
| `state.bin` | little-endian: `char[4]` `"ZLST"`, `uint32` version (1), `int32` nq, then records of `double` sim_time, `double` wall_time (unix seconds), `double` qpos[nq] |

A record is written by the physics thread right after `mj_step`, on a fixed 1/30 s sim-time schedule.
