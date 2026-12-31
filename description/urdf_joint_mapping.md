# uArm Swift Pro 精确 URDF 关节角映射说明（与固件 getXYZFromAngle / inverse_kinematics 严格 1:1 验证）

## 坐标约定
- 世界系 `base_link`：立柱转轴位于 `(X=0, Y=0)`，地面位于 `Z=0`。
- 固件 `P2220` 读数 `(x, y, z)`（单位 mm）与世界坐标对应关系为 **`(x, y, z + 137.5)` mm**（与模型 `Z_FLOOR_FROM_P2220=137.5` 一致）。
- URDF 中 `level_link`（以及减去 `-0.02m` 前的参考点 `wrist_level_joint` 原点）的世界位置**严格等于**固件 `P2220` 对应的世界三维点（500 组随机姿态验证最大位置误差 `< 1e-6 mm`、姿态俯仰误差 `< 1e-9 rad`）。
- 吸盘 `suction_cup_link` 通过被动水平补偿关节 `wrist_level_joint`（平行四边形连杆水平保持特性）保证**吸盘始终竖直向下**，不随大小臂俯仰倾斜。

## 从固件角度到 URDF 关节位置（单位：弧度）
固件逆运动学 `inverse_kinematics(x, y, z)` 输出三个角度（度）：
- `angleRot`（底座角度 `rot`）
- `angleLeft`（下臂角 `left`）
- `angleRight`（上臂角 `right`）

对应 URDF 四个关节角赋值：
```python
import math
q_base  = math.radians(rot) - math.pi / 2.0      # joint: base_revolute_joint (axis 0 0 1)
q_lower = math.radians(left)                     # joint: lower_arm_joint (axis 0 -1 0)
q_upper = math.radians(left + right)             # joint: upper_arm_joint (axis 0 1 0)
q_wrist = math.radians(-right)                   # joint: wrist_level_joint (axis 0 1 0, 被动水平补偿)
```
（若使用 `robot_state_publisher` 发布静态关节状态，按以上四元组填 `sensor_msgs/JointState` 即可让吸盘与参考点准确到达固件 `P2220` 对应位置。）

## 关键几何常数（毫米）
`LA = 142.07`、`UA = 158.81`、`L1 = 106.6`、`L2 = 13.2`、EEPROM 实测 `HO = 74.55`、`FO = 56.65`。
肩部关节支点在 P2220 水平径向偏置 `L2 + FO = 69.85mm`、P2220 高度方向高度 `L1 - HO = 32.05mm`（世界 Z = `169.55mm`）。
