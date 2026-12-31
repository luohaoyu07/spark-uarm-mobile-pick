# Spark-I + uArm 移动拣选全栈系统（Web 点选抓放 + 外边缘深度框 + BehaviorTree.CPP + Nav2 + 精确 URDF）

一套面向 **NXROBO Spark-I 移动底盘 + uArm Swift Pro 机械臂 + Intel RealSense D435 顶视深度相机** 的移动抓取软件栈。特点是不依赖重型框架也能跑通完整闭环：单文件网页点选抓取、基于深度的物理外边缘识别框、非定点重定位重抓、两段剥离抬升、BehaviorTree.CPP 安全联锁行为树、Nav2 参数套件、固件级零误差 URDF 与数字孪生。

![Web 点选抓放主界面](docs/images/ui_live_pick_box.png)

## 功能亮点（均为真机实测指标）

- **纯点选式 Web 控制台（无需鼠标拖臂）**：打开网页直接点击绿色物块外框即可自动对准物块物理中心抓取，吸起后点击地面位置轻放。画面只保留干净的外边缘框与细准星，不铺大面积色块遮挡视线。
- **绿/红可达性外边缘框**：绿框表示当前位姿下抓取预检三点逆运动学（接近点、预压点、接触点）全部可达，红框表示超臂展范围。框线来自深度点云拟合的顶面物理矩形投影（`quad_px`），而非 2D 检测框贴图案，一个物块只画一个外框。YOLO 负责给框配上中文类别名称。
- **约 10.8 Hz 深度框主动推送**：桥后台专用计算线程检测新深度帧、预计算投影网格加速，单次计算约 28 ms；推送间隔中位数约 92 ms。抓取执行期间周围实时框照常更新，被手臂短暂遮挡的目标用虚线保留框标示。
- **紧邻同高方块自动拆分**：两个同高方块紧挨时会被普通连通域算法当成一个大平板滤掉；内置沿长轴按单盒宽度等分（`minAreaRect`）的拆分逻辑，自动拆出独立外框。

![紧邻方块自动拆分贴合效果](docs/images/touching_boxes_split.jpg)

- **稳吸与非定点重抓**：针对开关式真空泵实测整定的保压与两段抬升（前段慢剥离防拽掉、后段快抬跳出固件小段速度天花板）。吸空重试前退回高空重新获取深度中心并重拍对比图，不在原地盲目重复下压。
- **底盘安全桥（端口 9095）与臂车互锁解耦**：雷达轨迹避障、电子围栏、防跌落、松手即停、单控制器仲裁。抓取接触期锁车；**放置时吸盘一抬离接触区立即放行底盘**，机械臂在半空安全层自行退回观察位并做深度复检，实现「车顿一下抓完接着走」。

![抓取过程中实时识别框保留](docs/images/ui_boxes_keep_during_pick.png)

- **固件级精确 URDF 与数字孪生**：URDF 与 uArm 固件 `getXYZFromAngle` 正运动学严格对应（平行四边形水平补偿关节保证吸盘始终竖直），501 组随机姿态校验位置误差为 `0.000000 mm` 量级。附带 3D 数字孪生交互页与轨迹回放页。

![固件级 URDF 三维模型](docs/images/urdf_3d_model_iso.png)

## 系统组成与端口一览

| 模块 | 文件 | 默认端口 | 职责 |
|---|---|---|---|
| 机械臂主桥 | `bridge/arm_web_bridge.py` | WS `9092` | 串口通信（115200）、运动执行与任务锁、Kabsch 手眼标定、深度外框计算与推送、抓取/放置状态机 |
| 网页主控台 | `web/viewer.html` | 由 `19095` 提供静态页 | 实时视频、绿/红外框、点选抓放、四步进度提示、底盘控制面板与日志 |
| YOLO 识别服务 | `vision/yolo_detect_service.py` | WS `9093` | YOLOv5-Lite 实时推理，输出类别与中英文名，约 11 Hz |
| 高清视频流 | `bridge/spark_hd_stream.py` | WS `9094` | 二进制 JPEG Q92 实时推送（只发新鲜帧，不发过期缓存图） |
| 备用 MJPEG 流 | `web_video_server`（ROS 包） | HTTP `8080` | 9094 异常时的 `<img>` 兜底流，与 9094 严格单流互斥 |
| 底盘安全桥 | `bridge/spark_chassis_guard.py` | WS `9095` | 网页到底盘 `/cmd_vel` 的唯一受控通道：限速、雷达避障、围栏、臂车互锁 |
| 行为树与看板 | `behavior_tree/` | HTTP `19095`、Groot ZMQ `16661/16662` | BehaviorTree.CPP 插件、纯软件行为树仿真器、实时看板、Groot 图形调试接口 |
| 视觉标定配置 | `config/` | — | 手眼 Kabsch 矩阵 `calib_3d_v2.json`、平面单应配置 `pick_calib.json` |

## 目录结构

```text
bridge/                 机械臂桥、底盘安全桥、高清视频流、相机首帧等待脚本
vision/                 YOLO 服务、自包含加载器 lite_loader.py、自训练 best.pt、最小模型定义与独立测试
web/                    点选抓放主控台 viewer.html、3D 数字孪生页、行为树/Nav2 轨迹回放页
behavior_tree/          C++ 行为树插件源码、仿真器 bt_sim_runner、CMake 构建、XML 行为树与离线测试
description/            固件级精确 URDF ROS2 包（uarm_scene_description）、FK 校验脚本与 STL
nav2/                   移动拣选 Nav2 参数、插件加载片段与行为树 XML
config/                 相机-机械臂标定示例文件与相机 udev 规则
systemd/                systemd 服务模板（需替换占位符后使用）
tools/                  手眼标定工具（Kabsch + LOO）、健康自检脚本
docs/                   详细原理与排坑笔记、标定盲测原始数据与展示图
```

## 硬件与软件环境

**硬件平台**
- NXROBO Spark-I 移动底盘（差速双主动轮）+ 车载 Intel NUC（x86_64）
- uArm Swift Pro 机械臂（串口 115200，吸盘真空泵）
- Intel RealSense D435 深度相机（顶视俯拍）
- YDLIDAR G6 单线激光雷达（用于底盘避障）

**软件环境与已验证版本**（Ubuntu 22.04.5 x86_64 + ROS 2 Humble）

| 组件 | 实测版本 | 备注 |
|---|---|---|
| Python 库 | `numpy 1.26.4`、`opencv 4.8.1`、`websockets 16.1.1`、`torch 2.14.1+cpu`、`pyserial 3.5` | `websockets` 需 `>=14`（代码使用新版 `websockets.asyncio` API） |
| ROS 2 | Humble | `rclpy`、`sensor_msgs`、`nav_msgs`、`web_video_server` |
| 行为树 | BehaviorTree.CPP v3（`behaviortree_cpp_v3` 头与库） | 与 ROS 2 Humble Nav2 `bt_navigator` 插件接口一致 |
| 编译工具 | `cmake >= 3.16`、`colcon` | URDF 包为 `ament_cmake` 包 |

**第三方版权与前置环境说明（重要）**
- 底盘底层驱动 `spark_base`、相机 launch 包 `camera_driver_transfer`、雷达驱动 `ydlidar_ros2_driver` 属于 **NXROBO 原厂 `spark_humble` 工作空间**，版权与许可归原厂商所有，本仓库**不打包其源码**，请通过 NXROBO 官方渠道获取并编译。`systemd/` 中的底盘、相机、雷达 unit 默认假设原厂工作空间位于 `~/spark_humble`（若路径不同请自行修改对应 unit）。
- 视觉模型定义文件（`vision/yolov5lite/` 下 11 个文件）来自 **YOLOv5-Lite（GPL-3.0）**，因此本仓库整体以 **GPL-3.0** 开源。详情见 `THIRD_PARTY_NOTICES.md`。

## 快速开始

### 1. 克隆仓库与安装依赖

```bash
git clone https://github.com/luohaoyu07/spark-uarm-mobile-pick.git
cd spark-uarm-mobile-pick
export REPO_ROOT="$PWD"

# Python 依赖（建议在虚拟环境或确认与系统 ROS 包兼容后安装）
pip3 install -r requirements.txt

# ROS 依赖（Ubuntu 22.04 / ROS 2 Humble，注意包名带 -v3 后缀以匹配 v3 头文件）
sudo apt-get update
sudo apt-get install -y ros-humble-web-video-server ros-humble-behaviortree-cpp-v3
```

> 注：BehaviorTree.CPP v3 库在 ROS 2 Humble 下通常位于 `/opt/ros/humble/include` 与 `/opt/ros/humble/lib`（`libbehaviortree_cpp_v3.so`），本仓库 `behavior_tree/CMakeLists.txt` 会自动查找该路径。

### 2. 配置机械臂串口与相机权限

默认串口设备为 `/dev/uarm`（找不到时回退 `/dev/ttyACM0`）。可用环境变量覆盖：

```bash
export UARM_DEV=/dev/ttyACM0        # 机械臂串口
# 标定配置目录默认为 <仓库>/config，可用环境变量覆盖：
export SPARK_PICK_CONFIG_DIR="$REPO_ROOT/config"
```

若 RealSense 相机出现权限问题，参考 `config/99-spark-d435-camera.rules` 放置 udev 规则并重新加载。

### 3. 手眼标定（如果你的相机安装角度与示例配置不同）

仓库 `config/` 自带一套实测标定参数（俯角调整后重新标定的结果：25 点 Kabsch 拟合留一交叉验证 LOO 均值 **2.47 mm**，4 点独立盲测均值 **1.83 mm**、最大 3.08 mm，盲测原始数据在 `docs/data/blind_verify_result.json`）。

- **相机支架角度与示例完全一致**：可直接使用示例参数启动测试。
- **相机位置或俯角有变动**：必须重新标定，参考 `docs/calibration.md` 与 `tools/calibrate_hand_eye.py`：

```bash
# 纯算法自检（不需要硬件）
python3 tools/calibrate_hand_eye.py --self-test

# 交互式采集（安全模式：脚本绝不主动移动机械臂，只读取你手动摆好的位置与深度）
python3 tools/calibrate_hand_eye.py --interactive --out config/calib_new.json
```

### 4. 构建行为树 C++ 插件与仿真看板

```bash
cd behavior_tree
source /opt/ros/humble/setup.bash   # 若使用 ROS 内置 BehaviorTree.CPP
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
cd ..
```

编译产物位于 `behavior_tree/build/`：
- `libpick_safety_bt.so`：网线安全门、停稳确认 `WaitRobotSettled` 等安全插件；
- `libarm_bridge_bt.so`：对接机械臂桥 WS 的抓取/放置行为树节点（支持深度复检 `place_verified` 严格门控）；
- `libodom_io_bt.so`：里程计速度输入插件（有 `rclcpp` 环境时自动构建）；
- `bt_sim_runner`：独立仿真与 Web 看板服务（纯软件仿真，不连接真实运动硬件）。

### 5. 启动服务

**方式 A：systemd 开机自启部署（推荐，接近真机实战用法）**

参考 `systemd/README.md` 一键把 `systemd/*.service.example` 中的 `__REPO_ROOT__` 和 `__USER__` 替换为真实路径与用户名并安装。共 9 个单元模板，全部配置 `Restart=always` 自愈重启。

**方式 B：手动逐终端调试启动（方便看日志）**

```bash
# 终端 1：D435 顶视相机（需原厂 spark_humble 环境）
source /opt/ros/humble/setup.bash && source ~/spark_humble/install/setup.bash
ros2 launch camera_driver_transfer d435.launch.py pointcloud.enable:=false

# 终端 2：底盘底层驱动 + 雷达（需原厂环境；若只调试机械臂可暂不开底盘）
source /opt/ros/humble/setup.bash && source ~/spark_humble/install/setup.bash
ros2 run spark_base spark_base_node --ros-args -p serial_port:=/dev/sparkBase -p base_frame_id:=base_footprint -p odom_frame_id:=odom

# 终端 3：机械臂桥（含深度识别与抓放）
source /opt/ros/humble/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
python3 -u bridge/arm_web_bridge.py

# 终端 4：YOLO 识别（需先能收到相机 RGB 帧）
source /opt/ros/humble/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
python3 -u vision/yolo_detect_service.py

# 终端 5：高清视频流（9094）
source /opt/ros/humble/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
python3 -u bridge/spark_hd_stream.py

# 终端 6：底盘安全桥（9095，可选）
source /opt/ros/humble/setup.bash
python3 -u bridge/spark_chassis_guard.py

# 终端 7：行为树看板与静态网页托管（19095）
LD_LIBRARY_PATH=/opt/ros/humble/lib behavior_tree/build/bt_sim_runner --dir "$REPO_ROOT/behavior_tree" --port 19095
```

启动后在浏览器访问：
- 主控台：`http://<NUC局域网IP>:19095/viewer`（网页会自动以当前浏览器地址的主机名连接各端口，无需手填 IP）
- 行为树实时看板：`http://<NUC局域网IP>:19095/`
- 3D 数字孪生：`http://<NUC局域网IP>:19095/3d`
- 轨迹回放：`http://<NUC局域网IP>:19095/replay`

![3D 数字孪生联动仿真](docs/images/digital_twin_simulation.png)

## 行为树、Nav2 与 URDF 深入使用

- **行为树 XML 与插件加载**：`nav2/param/bt_navigator_plugin_snippet.yaml` 给出了 Nav2 `bt_navigator` 加载 `libpick_safety_bt.so`、`libarm_bridge_bt.so` 的配置片段（记得把 `LD_LIBRARY_PATH` 和 XML 路径改成你的实际路径）。多个自研行为树 XML 在 `nav2/behavior_trees/`。
- **离线行为树测试**（无需真机，插件单测 9/9、放置复检端口测试 5/5 已验证）：

```bash
cd behavior_tree
./build/bt_v2_plugin_test ./build          # 纯内存插件测试（不加 --live 参数）
python3 tests/run_place_verified_port_test.py   # 内置 mock WS 19094，不连接真实机械臂
```

- **URDF 与 FK 自检**：

```bash
# 将精确 URDF 包放入你的 ROS2 工作空间编译
cp -r description/uarm_scene_description <你的ws>/src/
colcon build --packages-select uarm_scene_description

# 纯 Python 校验 URDF 与固件正解一致性（501 组随机姿态）
python3 description/verify_urdf_fk.py
```

关节角映射公式见 `description/urdf_joint_mapping.md` 与 `docs/behavior_tree_and_digital_twin.md`。

## 可调参数与功能开关

### 机械臂在线调参（TUNE）

连接桥 WebSocket（默认 `9092`）发送文本命令 `TUNE <键> <值>` 即可在线修改运行参数（写入内存即时生效；`TUNE_GET` 查询当前值）：

| 参数 | 当前默认 | 说明 |
|---|---|---|
| `press_hold_s` | `0.80` | 下压接触后保压抽真空时间（秒），过短容易吸不牢 |
| `press_feed` | `2000` | 下压进给速度，实测高于 2500 易导致弹簧过冲弹跳 |
| `peel_feed` / `peel_lift_mm` | `7000` / `22` | 抬升第一段慢剥离速度与高度（mm） |
| `lift_feed` | `18000` | 抬升第二段快抬速度 |
| `release_wait_s` | `0.45` | 放置松泵后排气等待时间（秒） |
| `pick_max_retries` | `1` | 首次吸空后的自动重定位重试次数（`0` 表示失败后直接回空闲，需人工重点） |

### 底盘安全桥（`spark_chassis_guard.py`）

- 默认开启：**雷达轨迹避障与贴脸急停、电子围栏（默认前 100cm / 后 80cm / 左右 60cm）、防跌落/轮悬空保护、松手即停、单控制器会话仲裁、臂车互锁**。
- **网线转动角度保护开关**：默认 `enable_cable_yaw_limit: False`（不限制旋转角度）。如果你的机器需要插着网线长时间运行、担心网线缠绕，可通过配置命令把 `enable_cable_yaw_limit` 设为 `true`（可选 `cable_yaw_limit_deg` 设置角度上限，默认 `90`），即恢复偏角限位与超限锁死保护。

## 安全须知与免责声明

1. **真机调试风险**：机械臂和移动底盘均可能造成夹伤、碰撞或设备损坏。首次运行请务必在净空场地进行，手放在物理断电/急停可达的位置。
2. **首次测试顺序建议**：先不开底盘驱动，只调通相机、机械臂桥与网页点选抓放；再单独测试底盘锁定/解锁与低速方向键；最后验证臂车互锁与移动中抓放。
3. **硬编码保护红线**：本项目机械臂桥遵循原厂固件约束——不写 EEPROM、不使用 `M112` 急停复位协议陷阱、不发送 `M204/M500` 改写加速度、不使用存在栈值风险的单关节内圈 `G2202` 指令、不使用会导致固件 ADC 卡死的查询命令。修改运动速度参数时请勿绕过固件物理极限。
4. **免责声明**：本仓库按「现状」提供，仅供学习、研究与竞赛参考。使用者需自行承担机械、电气与人身安全责任。

## 许可证与署名

- 本仓库整体采用 **GPL-3.0** 许可证（见 `LICENSE`）。
- 第三方依赖、原厂驱动与模型说明见 `THIRD_PARTY_NOTICES.md`。
- 维护者：[`@luohaoyu07`](https://github.com/luohaoyu07)
