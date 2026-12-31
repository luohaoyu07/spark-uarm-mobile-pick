# BehaviorTree.CPP 安全联锁、Nav2 与精确 URDF 数字孪生

## 1. 行为树职责划分

本项目的机械臂原子动作（如一次完整的下降、保压、抬升、吸起核验、失败重定位重试）封装在机械臂桥 `bridge/arm_web_bridge.py` 的状态机内部；BehaviorTree.CPP 负责**任务级编排与安全抢占**：

- **安全门控优先**：顶层使用 `Parallel`（`success_threshold="1" failure_threshold="1"`）配合 `KeepRunningUntilFailure` 持续监控安全条件。一旦监控分支条件恶化返回 `FAILURE`，顶层立即 `halt` 正常任务子树。
- **插网线/安全联锁禁动底盘**：`CableSafetyGate`（`src/safety_nodes.cpp`）支持 `mode="blackboard"` 读取黑板布尔键，无端口映射时 fail-closed（缺键视为不安全返回 FAILURE），不允许在插线状态下发送导航目标。
- **到点停稳再动手（`WaitRobotSettled`）**：抓取或放置前必须确认底盘线速度、角速度低于阈值（默认 `max_lin_vel=0.03` m/s、`max_ang_vel=0.06` rad/s）并持续保持 `dwell_ms`（默认 400 ms）才算停稳。没有速度数据源时同样 fail-closed，绝不「假装车已停稳」直接下压。
- **抓取与备选目标切换（`PickSubTree` 与 `Fallback`）**：主目标在 `RetryUntilSuccessful`（如 2 次）内仍吸空时，`Fallback` 自动切换到备选抓取点尝试；全部抓取失败直接返回 FAILURE，**绝不空着手继续跑去执行放置**。

对应源码与文件：
- 插件源码：`behavior_tree/src/safety_nodes.cpp`（安全门、停稳）、`behavior_tree/src/arm_nodes.cpp`（桥 WS 客户端动作节点）。
- 主行为树：`behavior_tree/behavior_trees/mobile_pick_place.xml`（顶层结构 `MainTree`，子树 `PickSubTree` / `PlaceSubTree`，通过 `use_sim` 黑板参数区分仿真与真桥执行）。

## 2. 放置深度复检严格门控（`place_verified`）

机械臂放置轻放后，桥会用深度复检目标位置是否真的有物块，并在桥结果与遥测中返回：
- `place_verified = true`：复检确认物块已到位；
- `place_verified = false`：复检发现目标位置无物块（例如高速搬运途中盒子滑落，结果空放）；
- `place_verified = null`（或缺失字段）：本次跳过深度复检（例如放置后吸盘仍停在目标上方遮挡视野，或对接的旧版桥不带该字段）。

在 `src/arm_nodes.cpp` 的 `BridgePlaceAt` 节点中：
- 参数 `require_place_verified="true"`（Nav2 任务建议开启）时，`place_verified == false` 返回 `FAILURE`，让行为树触发补救逻辑，而不是把「空放」当成功往下走；
- 当复检因合理原因被跳过（`null`）时返回 `SUCCESS`（不误杀正常流程）；兼容旧版桥缺失字段时也返回 `SUCCESS`。

仓库 `behavior_tree/tests/test_place_verified_port.cpp` 配合 `mock_place_verify_ws.py` 对以上 5 种组合做了自动化测试（5/5 PASS）。运行方式：

```bash
python3 behavior_tree/tests/run_place_verified_port_test.py
```

## 3. 插件编译与接入 Nav2 `bt_navigator`

编译见主 `README.md`（在 `behavior_tree/` 下执行 `cmake -B build && cmake --build build`）。

接入 Nav2 `bt_navigator` 时，把插件动态库路径和自研 XML 写进参数文件：
- 参考模板：`nav2/param/bt_navigator_plugin_snippet.yaml` 与 `nav2/param/spark_nav2_pick_params.yaml`。
- 关键两项：
  1. 启动 `bt_navigator` 的环境变量 `LD_LIBRARY_PATH` 包含 `<repo>/behavior_tree/build:/opt/ros/humble/lib`（同时确认主桥插件与 Nav2 加载的 BehaviorTree.CPP 主库 ABI 一致——本项目全部链接同一个 `libbehaviortree_cpp_v3.so`）。
  2. `plugin_lib_names` 列表加入 `pick_safety_bt`、`arm_bridge_bt`（若同时加载里程计插件再加 `odom_io_bt`），以及 Nav2 自身所需标准插件列表。

**Nav2 参数路径说明**：`nav2/param/*.yaml` 中的 `default_nav_to_pose_bt_xml` 和 `map_server.yaml_filename` 用了 `__REPO_ROOT__` 和 `__MAP_YAML_PATH__` 占位符，使用前替换为你场地实际的路径。场地地图需要用你的激光雷达通过 SLAM（如 `slam_toolbox`）建立并用 `map_saver_cli` 保存为 `.yaml` + `.pgm`。

## 4. 纯软件行为树仿真器与网页看板（零风险验证逻辑）

`behavior_tree/src/bt_sim_runner.cpp` 是一个独立的仿真运行器（HTTP 默认 19095）：
- 它用与 Nav2 相同的方式 `factory.registerFromPlugin(...)` 加载**真实编译出来的 `.so` 插件**；
- 但把导航 `NavigateToPose` 注册为内置模拟动作（带一阶惯性时间常数模拟加减速），**绝不向真实底盘或真实机械臂桥发送运动命令**；行为树黑板强制 `sim_mode = true`，`BridgePickAt` / `BridgePlaceAt` 走内部脚本模拟分支（如模拟吸空重抓、掉盒急停等场景）。
- 内置多个测试场景，支持网页按钮手动「下一场景」或指定 `?scen=N` 注入场景。

构建后运行（`--dir` 指向 `behavior_tree/` 目录，它会自动找到 `build/` 下的 `.so` 和 `behavior_trees/` 下的 XML，并自动去上级 `../web/` 目录读取网页文件）：

```bash
LD_LIBRARY_PATH=/opt/ros/humble/lib ./behavior_tree/build/bt_sim_runner --dir ./behavior_tree --port 19095
```

浏览器打开：
- `http://<机器IP>:19095/`：实时行为树节点状态高亮、黑板键值、速度曲线与安全门检查成绩单；
- `http://<机器IP>:19095/3d`：三维数字孪生交互页（离线 WebGL 模型，不连仿真器时也能用滑条手动摆姿态）；
- `http://<机器IP>:19095/replay`：实车跑 Nav2 + 行为树时的里程计轨迹回放与成绩单；
- `http://<机器IP>:19095/viewer`：主控制台页面。

Groot 调试：仿真器默认在 `16661` / `16662` 端口发布 BehaviorTree.CPP v3 兼容的 ZMQ 调试流（若同时跑多个实例，可用环境变量 `BT_ZMQ_PORT_PUB` 和 `BT_ZMQ_PORT_SRV` 修改端口避免冲突）。使用与 v3 匹配的 Groot 1.x 客户端连接即可看到行为树动态执行过程。

## 5. 固件级精确 URDF 原理与关节映射

很多现成 uArm URDF 的连杆符号和末端偏置是按近似外形画的，接到 ROS `robot_state_publisher` 后与机械臂真实 `P2220` 坐标最大偏差可达几十厘米。

本项目 `description/uarm_scene_description/urdf/uarm_scene.urdf` 严格从固件正运动学公式 `getXYZFromAngle` 推导：
- 平行四边形连杆结构：下臂长 `LA = 142.07` mm、上臂长 `UA = 158.81` mm，偏置常数 `L1 = 106.6`、`L2 = 13.2`、`HO = 74.55`、`FO = 56.65`（后两者来自实机 EEPROM 参数读取）；
- 固件 P2220 参考点在水平径向偏移 `L2 + FO = 69.85 mm`（对应 URDF `shoulder_offset_joint` 的 `xyz="0.069850 0 0"`），高度位于肩支点下方对应关系见模型原点；
- **被动水平补偿关节 `wrist_level_joint`**：抵消大小臂俯仰角，保证吸盘连杆始终竖直向下。

给定固件逆解角度（单位：度）`rot`（底座转角）、`left`（下臂角）、`right`（上臂角），在 `sensor_msgs/JointState` 中给四个关节赋以下弧度值即可让 URDF 与实机完全一致：

```python
import math
q_base  = math.radians(rot) - math.pi / 2.0   # joint: base_revolute_joint (axis 0 0 1)
q_lower = math.radians(left)                  # joint: lower_arm_joint    (axis 0 -1 0)
q_upper = math.radians(left + right)          # joint: upper_arm_joint    (axis 0 1 0)
q_wrist = math.radians(-right)                # joint: wrist_level_joint  (axis 0 1 0)
```

`P2220` 坐标 `(x, y, z)`（mm）对应 URDF 世界坐标为 `(x, y, z + 137.5)` mm（模型地面位于世界 `Z=0`）。
纯 Python 校验脚本 `description/verify_urdf_fk.py` 直接解析 URDF XML 链式矩阵与固件公式比对：501 组随机姿态位置误差小于 `1e-6 mm`（实测为 0.0），吸盘竖直度误差小于 `1e-9 rad`。
