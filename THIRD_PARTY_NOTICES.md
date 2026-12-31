# 第三方组件与许可证声明

本仓库只包含作者自研的上层控制、视觉接入、行为树插件、标定工具与文档，以及下述明确标注许可证的最小第三方文件。以下外部软件包与硬件驱动**不随本仓库再分发源码**，请按各自官方渠道获取并遵守其许可证。

## 随仓库包含的第三方代码
- **YOLOv5-Lite**（`vision/yolov5lite/` 下 11 个 `.py` 文件）：许可证 **GPL-3.0**，上游项目 `https://github.com/ppogg/YOLOv5-Lite`（作者 Xiangrong Chen / Ziman Gong 等）。本仓库整体采用 GPL-3.0 与该组件兼容。自研推理封装 `vision/lite_loader.py` 仅调用其模型加载接口并提供纯 PyTorch NMS/letterbox 实现。
- **自训练模型权重**（`vision/best.pt`）：由作者采集数据标注并训练得到，共 7 个类别（`clock`、`cup`、`bear`、`water`、`red`、`vegetables`、`banana`），可用于学习与竞赛复现。

## 外部依赖（不打包源码，需自行安装/获取）
- **NXROBO Spark-I 官方驱动工作空间 `spark_humble`**：版权与知识产权归原厂商（深圳创想未来机器人有限公司）所有。截至本项目整理时，其公开 GitHub 仓库未声明开源许可证（License 字段为空），因此本仓库**不包含也不镜像其任何源码**。底盘驱动 `spark_base`、相机启动包 `camera_driver_transfer`、雷达驱动 `ydlidar_ros2_driver` 请通过 NXROBO 官方渠道获取并遵守其使用条款。
- **uArm Swift Pro**：机械臂固件与串口协议归 UFactory 所有，本项目通过公开串口协议与其通信。
- **ROS 2 Humble**（Apache-2.0 等）、**Nav2**（Apache-2.0）、**BehaviorTree.CPP v3**（MIT）、**PyTorch**（BSD 风格）、**OpenCV**（Apache-2.0）、**Intel RealSense SDK / ROS wrapper**（Apache-2.0）、**websockets**（BSD-3-Clause）——各自由其上游项目维护，遵循各自许可证。
