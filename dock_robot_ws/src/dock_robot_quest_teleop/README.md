# dock_robot_quest_teleop

Meta Quest 3S 双手柄 **VR 遥操作 dock_robot 双臂（5 轴）**。

移植自 `guohua_ws/src/quest_dual_arm_teleop`（智枢 7 轴 / EtherCAT 那台）。
**TCP 协议与 Unity 端完全一致**，所以 Quest 里可以直接用原来那个 APK，
`QuestDualArmTeleop.apk`，不需要重新打包。

---

## 1. 数据链路

```text
Quest 左右手柄 OpenXR 位姿 / 侧握键 Grip / 扳机键 Trigger
        -> Unity（Quest 内 APK，TCP 二进制 104 字节定长包，约 72 Hz）
        -> quest_dual_arm_teleop_node            ← 本包
             · 速度映射（不是绝对坐标），按下 Grip 不会跳到世界原点
             · 一阶低通 + 限幅 + 跳变剔除 + 超时保护
        -> /left_servo/delta_twist_cmds
        -> /right_servo/delta_twist_cmds
        -> moveit_servo ×2（各自做奇异点 / 碰撞 / 关节限位检查）
        -> left_arm_controller / right_arm_controller
        -> ros2_control + CAN（dock_robot_hardware）
```

手柄操作：

| 动作 | 效果 |
|---|---|
| 按住某侧 **Grip（侧握键）** | 该侧机械臂使能，手柄移动速度映射为末端速度 |
| 松开 Grip | 该侧立即停止（发一次零速度） |
| 按一下 **Trigger（扳机）** | 该侧夹爪开/合切换（本机无夹爪硬件，默认只做诊断） |
| 两侧同时按住 | 双臂同步遥操作 |
| Quest 断连 / 超过 0.15 s 没数据 | 两臂零速度并复位手柄基准；夹爪状态保持 |

坐标映射：

```text
Quest +Z 前  ->  ROS +X 前
Quest +X 右  ->  ROS -Y 右
Quest +Y 上  ->  ROS +Z 上
```

---

## 2. ⚠️ 与智枢那台的关键差异（务必先看）

| 项 | 智枢（guohua_ws） | 本机（dock_robot） | 本包的处理 |
|---|---|---|---|
| 臂自由度 | **7 轴** | **5 轴**（joint1..5 / jointr1..5） | 5 轴无法实现任意 6 维末端速度，**旋转遥操默认关闭**（`enable_rotation: false`） |
| 夹爪 | 有控制器 | 未接入 ros2_control | **夹爪下发默认关闭**（`enable_gripper: false`），扳机只发诊断话题 |
| ROS 版本 | Jazzy | **Humble** | Humble 的 Servo 是独立 `servo_node`，且**必须调用 `start_servo` 服务**才会接收指令 |
| 末端控制器 | EtherCAT CSP | CAN 位置控制 | 无需改动，Servo 输出 `trajectory_msgs/JointTrajectory` 到控制器 |
| 组名 | left_arm / right_arm（7 关节） | left_arm / right_arm（5 关节） | Servo 的 `move_group_name` 已改 |

**5 轴为什么不能完整做 6 维遥操作**：笛卡尔 Servo 需要求解
`J⁺ · twist`，J 是 6×5 矩阵，最多只能精确满足 5 个速度分量。
平移（3 个）通常没问题，旋转（3 个）只能部分满足，手感会很"别扭"。

如果确实想试旋转，`enable_rotation:=true` 打开即可，但预期：某些方向的手腕转动会几乎不响应，或者引起其他关节补偿性摆动。

---

## 3. 安装依赖

```bash
sudo apt update
sudo apt install -y \
  ros-humble-moveit-servo \
  ros-humble-moveit-ros-move-group \
  ros-humble-moveit-configs-utils \
  ros-humble-controller-manager \
  ros-humble-joint-trajectory-controller
```

编译：

```bash
cd ~/dock_arm_wheel_robot/dock_robot_ws
colcon build --symlink-install --packages-select dock_robot_quest_teleop
source install/setup.bash
```

> 前置：`dock_robot_moveit_config`、`dock_robot_bringup`、`dock_robot_hardware`
> 必须已经编译好；`config/my_robot.ros2_control.xacro` 里的插件要是
> `arm_hardware/ArmHardwareInterface`（本仓库默认已是真机）。

---

## 4. Quest 端（复用原 APK，不用改）

```bash
# USB 连接 Quest，开开发者模式
adb devices
adb reverse tcp:5005 tcp:5005
adb reverse --list

# 安装原 APK（路径按你实际的 guohua_ws 位置）
adb install -r ~/guohua_ws/src/quest_dual_arm_teleop/QuestDualArmTeleop.apk
```

APK 内 Unity 脚本的 Host 固定 `127.0.0.1`、Port `5005`，配合 `adb reverse` 走 USB。
想走 WiFi 的话，在 Quest 里把 Host 改成机器人 IP（需要重新打包 APK，或改用 Unity 里可配置的入口）。

---

## 5. 启动

**⚠️ 不要同时启动 `dock_robot_bringup/dock_robot_moveit.launch.py`**，两者都会 spawn
`left_arm_controller` / `right_arm_controller`，会争用同一批关节。

```bash
cd ~/dock_arm_wheel_robot/dock_robot_ws
source install/setup.bash
ros2 launch dock_robot_quest_teleop dock_robot_quest_teleop.launch.py
```

可选参数：

```bash
# 不启动 RViz（性能紧张时）
ros2 launch dock_robot_quest_teleop dock_robot_quest_teleop.launch.py launch_rviz:=false

# 打开旋转遥操（5 轴，见上文说明）
ros2 launch dock_robot_quest_teleop dock_robot_quest_teleop.launch.py enable_rotation:=true

# 改 TCP 端口
ros2 launch dock_robot_quest_teleop dock_robot_quest_teleop.launch.py tcp_port:=5006
```

---

## 6. 验证清单（按顺序）

```bash
# ① 控制器必须是 active
ros2 control list_controllers
#    期望：joint_state_broadcaster / left_arm_controller / right_arm_controller = active
#    不应有 dual_arm_controller / mobile_controller

# ② 硬件真的连上了（应有 10 行 "读取初始位置成功"）
#    在 launch 终端里看，出现 "有 N 个电机初始位置读取失败" 就停下排查

# ③ Servo 状态，0 表示正常
ros2 topic echo /left_servo/status
ros2 topic echo /right_servo/status

# ④ Servo 是否已 start（Humble 必须）
ros2 service list | grep start_servo
```

### 摆到 servo-ready 姿态

全零姿态手臂接近伸直，笛卡尔 Servo 的条件数很差，很容易触发奇异点保护。

```bash
ros2 run dock_robot_quest_teleop move_to_servo_ready.py
# 或只动一侧
ros2 run dock_robot_quest_teleop move_to_servo_ready.py --arm left
```

对应 SRDF 里的 `left_arm_servo_ready` / `right_arm_servo_ready`
（`joint2=-0.45, joint3=-0.85, joint4=0.45`，其余 0）。
也可以在 RViz 的 MotionPlanning 面板里 Goal State 选这两个命名位姿。

### 不接 Quest，先做低速冒烟测试

```bash
ros2 run dock_robot_quest_teleop servo_smoke_test.py --arm left  --axis linear_x --speed 0.01 --duration 2.0
ros2 run dock_robot_quest_teleop servo_smoke_test.py --arm right --axis linear_x --speed 0.01 --duration 2.0
```

方向不对**不要提高速度**，先确认 `base_link` 的 X/Y/Z 方向（RViz 里看 TF 轴）。

### 接 Quest

```bash
adb reverse tcp:5005 tcp:5005     # 每次 USB 重连都要重新执行
# 戴上 Quest，启动 APK
ros2 topic echo /quest/connected                  # 应为 true
ros2 topic hz /quest/left_controller/pose         # 约 72 Hz
ros2 topic echo /quest/left_controller/deadman    # 按住 Grip 时为 true
ros2 topic hz /left_servo/delta_twist_cmds        # 有数据说明链路通
```

---

## 7. 参数调优

全部在 [config/quest_teleop.yaml](config/quest_teleop.yaml)（改 yaml 后重启 launch 即可，
`--symlink-install` 下不用重编）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `translation_scale` | 0.70 | 手柄速度 → 末端速度的倍率 |
| `max_linear_speed` | 0.08 | 末端线速度硬上限 m/s。**第一次上机建议 0.03~0.05** |
| `max_angular_speed` | 0.40 | 末端角速度硬上限 rad/s |
| `grip_threshold` | 0.65 | Grip 按下判定阈值 |
| `input_timeout` | 0.15 | 超过这么久没数据就两臂停机 |
| `filter_alpha` | 0.35 | 一阶低通，越小越平滑越滞后 |
| `invert_vertical_command` | false | 上下方向反了就改 true |
| `enable_rotation` | false | 旋转遥操开关（5 轴） |
| `enable_gripper` | false | 夹爪下发开关（本机无硬件） |

调参顺序：

1. 先只动 `max_linear_speed`（0.03 → 0.05 → 0.08），确认不撞东西、方向对；
2. 再调 `translation_scale` 找跟手感；
3. **不要**靠加大 `filter_alpha` 解决延迟，先查 `ros2 topic hz /quest/*/pose` 是不是掉了。

对应的 servo 侧还有第二层限幅，见
[config/left_servo.yaml](config/left_servo.yaml) / [config/right_servo.yaml](config/right_servo.yaml)
里的 `scale.linear` / `scale.rotational`，两处要一起调。

---

## 8. 排查

### 手柄有数据但机械臂不动

```bash
# ① 看 servo 状态码，非 0 就说明被拦了（奇异点 / 碰撞 / 关节限位）
ros2 topic echo /left_servo/status

# ② 看 servo 是否 start 过
ros2 service call /left_servo/start_servo std_srvs/srv/Trigger {}

# ③ 看伺服是否收到命令
ros2 topic hz /left_servo/delta_twist_cmds
ros2 topic echo /left_servo/delta_twist_cmds

# ④ 看控制器是否在真的输出
ros2 topic hz /left_arm_controller/joint_trajectory
```

常见原因：

| 现象 | 原因 |
|---|---|
| `/quest/connected` 是 false | `adb reverse` 没执行，或 Quest 应用没启动 |
| `delta_twist_cmds` 一直是 0 | Grip 没按到 `grip_threshold`，看 `/quest/*/deadman` |
| 有 twist 但不动、`status` 非 0 | 撞奇异点或碰撞。先 `move_to_servo_ready.py` 退回弯臂姿态 |
| 一按 Grip 就朝一个方向猛冲 | 首帧基准没建立好，或 `max_packet_translation_jump` 设太大；先降 `max_linear_speed` |
| Z 方向上下相反 | `invert_vertical_command: true` |
| 平移对、旋转基本不响应 | 5 轴臂的固有限制，属正常 |

### Servo 报 "Unable to identify any set of controllers"

本 launch 已用 [config/moveit_controllers_teleop.yaml](config/moveit_controllers_teleop.yaml)
覆盖默认控制器表（默认表里 `mobile_controller` 的关节名在当前 URDF 里不存在）。
如果还报，检查 `ros2 control list_controllers` 里两条臂控制器是否 active。

---

## 9. 安全要求

- **Quest 按键不是急停**，操作员必须能直接够到实体急停。
- 第一次运行：悬空、低速（≤0.03 m/s）、单臂、清场。
- **不要**在遥操作期间同时跑 MTC 执行或 MoveGroup 的轨迹执行。
- Servo 的碰撞/奇异点/关节限位检查是软件保护，**不能替代硬件限位和急停**。
- 本机 5 轴臂 work space 有限，双臂同时动时注意互相干涉——Servo 的
  `check_collisions: true` 会做自碰撞检查，但基线是 URDF 里的碰撞模型。

---

## 10. 文件说明

```
dock_robot_quest_teleop/
├── src/quest_dual_arm_teleop_node.cpp   TCP 接收 + 速度映射（协议与 guohua_ws 一致）
├── config/
│   ├── quest_teleop.yaml                遥操作节点参数（速度、阈值、保护）
│   ├── left_servo.yaml                  MoveIt Servo 左臂配置
│   ├── right_servo.yaml                 MoveIt Servo 右臂配置
│   └── moveit_controllers_teleop.yaml   遥操作时 move_group 用的控制器表
├── launch/dock_robot_quest_teleop.launch.py
└── scripts/
    ├── move_to_servo_ready.py           摆到 servo-ready 弯臂姿态
    └── servo_smoke_test.py              不接 Quest 的低速 Servo 冒烟测试
```

SRDF 里新增了两个命名位姿：`left_arm_servo_ready` / `right_arm_servo_ready`
（在 `dock_robot_moveit_config/config/my_robot.srdf`）。
