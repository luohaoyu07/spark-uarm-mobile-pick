# systemd 服务部署说明

本目录包含 9 个 `.service.example` 模板，覆盖从相机、雷达、底盘驱动到机械臂桥、视觉与行为树的完整自启链路。模板中的占位符必须在复制到 `/etc/systemd/system/` 前替换：

- `__USER__`：运行服务的 Linux 普通用户名（必须拥有串口 `/dev/uarm`、`/dev/sparkBase`、`/dev/ydlidar` 的读写权限）。
- `__REPO_ROOT__`：本仓库在 NUC 上的绝对路径（例如 `/home/<你的用户名>/spark-uarm-mobile-pick`）。

## 1. 生成并安装服务单元

在仓库根目录执行以下命令（生成 `.service` 文件到当前目录的临时子目录，不污染模板）：

```bash
REPO_ROOT="$PWD"
RUN_USER="${USER}"

mkdir -p build_systemd
for f in systemd/*.service.example; do
  base=$(basename "$f" .example)
  sed -e "s|__REPO_ROOT__|${REPO_ROOT}|g" -e "s|__USER__|${RUN_USER}|g" "$f" > "build_systemd/${base}"
done

sudo cp build_systemd/*.service /etc/systemd/system/
sudo systemctl daemon-reload
```

## 2. 原厂工作空间路径检查（重要）

以下 3 个单元会执行 `source /home/__USER__/spark_humble/install/setup.bash`（替换后即 `/home/<你的用户名>/spark_humble/install/setup.bash`），用于启动原厂相机、底盘和雷达节点：

- `spark-camera-d435.service`
- `spark-base-driver.service`
- `spark-lidar-g6.service`

如果你的原厂工作空间不叫 `spark_humble` 或不在 home 根目录，请先编辑这三个生成的 `.service` 文件中的 `source` 路径再安装。串口设备节点（`/dev/sparkBase`、`/dev/ydlidar`）也依赖原厂 udev 规则正确配置。

## 3. 启动顺序与说明

各单元内部已写好 `After=` / `Before=` 与看门狗依赖，可按顺序启动或一次性启用：

```bash
sudo systemctl enable \
  spark-camera-d435.service \
  spark-video-stream.service \
  spark-hd-stream.service \
  spark-arm-bridge.service \
  spark-yolo.service \
  spark-bt-sim.service \
  spark-lidar-g6.service \
  spark-base-driver.service \
  spark-chassis-guard.service

sudo systemctl start spark-camera-d435.service spark-video-stream.service spark-hd-stream.service
sleep 3
sudo systemctl start spark-arm-bridge.service spark-yolo.service spark-bt-sim.service
sudo systemctl start spark-lidar-g6.service spark-base-driver.service spark-chassis-guard.service
```

安全默认行为：
- 桥与底盘安全桥启动后**机械臂不自动解锁、底盘默认锁定**（`unlocked=false`）。
- 网页打开后也不会自动给机械臂发解锁运动指令；你点击绿框抓取或手动点「气泵」时才解锁运动。
- 底盘必须在网页点击「解锁底盘」后才会响应方向键。安全桥重启后同样默认锁车，需要重新点击解锁。

## 4. 故障自愈机制说明

以下服务启用了 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`（强制本机 UDP 回环传输、禁用共享内存传输）与整进程退出自愈，避免 DDS 订阅卡死后假在线：

- `spark-arm-bridge`（桥）：连续 15 秒收不到深度帧即退出进程，由 systemd 约 3 秒后拉起干净进程。
- `spark-hd-stream`（9094）：连续 6 秒收不到彩色帧即退出进程，由 systemd 拉起干净进程。
- `spark-yolo`（9093）：连续 10 秒收不到图像帧即退出进程，由 systemd 拉起干净进程（重启约 4 秒恢复推理）。

查看状态与日志：

```bash
systemctl is-active spark-arm-bridge spark-chassis-guard spark-hd-stream spark-yolo
journalctl -u spark-arm-bridge -f
journalctl -u spark-chassis-guard -f   # 排查底盘拦截时重点看 GUARD_LIMIT_NOTE 与 GUARD_DO_LOCK
```

本仓库还附带一个健康自检脚本，可汇总检查服务状态、话题帧率与设备连接并输出 JSON：

```bash
python3 tools/spark_health_check.py
```
