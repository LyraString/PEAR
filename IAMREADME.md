# PEAR 部署到双 PiPER 实机

模型在 A100（vLLM），站端（`pear-station`）在接机械臂的本机，两边经 SSH 端口转发通信。
PiPER 插件：`pear/deploy/station/control/robots/piper/`，站端配置：`examples/models/qwen3_8_27b_pear/deploy/piper_station.yaml`。

## 固定参数

- 固件 `v189`，CAN 1 Mbps；接口名 can0~can3 会变，站端按 USB-CAN 序列号匹配：左从臂 `002200364648570C20303731`，右从臂 `002500224648570B20303731`。
- 相机 RealSense 640x480：左腕 `939622073651`，右腕 `017322071360`，顶视 `033422070009`。
- 基座间距 0.595 m，工具偏移 0.145 m（沿法兰 +Z），夹爪量程 0.1 m（实测最大开口 0.990~0.991）。
- Home、速度（20%）、使能对齐（10%）、各容差：见插件 `config.yaml`。

## 步骤

标 **[可跳过]** 的是检查或一次性步骤。**最短路径：2 → 3 → 6 → 7。**
本机命令都在 `~/PEAR` 下运行，前缀 `env -u ...` 用于去掉代理和 ROS 的环境变量，不能省。

**1. 装站端环境（一次，需联网）[已装过可跳过]**：`WORK_DIR=/home/wwd/PEAR_work bash scripts/install.sh station`

**2. A100 上启动模型**（前台运行，Ctrl+C 停止；先 `nvidia-smi` 选两张空闲卡，脚本会拒绝有他人进程的卡）：

```bash
cd /data0/zhj/pear
WORK_DIR=/data0/zhj/pear_work GPUS=1,2 RUN=/data0/zhj/pear_work/runs/pear_server_a100 \
  bash examples/models/qwen3_8_27b_pear/deploy/run_server_a100.sh
```

只启动一次。[可跳过] 另开终端验证：`curl http://127.0.0.1:8000/v1/models` 返回模型名 `pear`。

**3. 本机 SSH 转发**（占一个终端）：`ssh -N -L 127.0.0.1:18000:127.0.0.1:8000 zhj@10.13.21.170`。[可跳过] 验证：`curl http://127.0.0.1:18000/v1/models`。

**4. 只读检查（不使能）[可跳过]**。两臂上电、示教模式灯灭（这一点第 6 步也需要）：

```bash
cd ~/PEAR
# check：CAN 为 up、三个相机序列号、motion_blockers 为空；preflight：两臂关节、夹爪、法兰位姿
env -u PYTHONPATH -u ALL_PROXY -u all_proxy -u HTTP_PROXY -u http_proxy -u HTTPS_PROXY -u https_proxy \
  /home/wwd/PEAR_work/envs/station/bin/pear-station piper check \
  --config examples/models/qwen3_8_27b_pear/deploy/piper_station.yaml
env -u PYTHONPATH -u ALL_PROXY -u all_proxy -u HTTP_PROXY -u http_proxy -u HTTPS_PROXY -u https_proxy \
  /home/wwd/PEAR_work/envs/station/bin/pear-station piper preflight \
  --config examples/models/qwen3_8_27b_pear/deploy/piper_station.yaml
env -u PYTHONPATH -u ALL_PROXY -u all_proxy -u HTTP_PROXY -u http_proxy -u HTTPS_PROXY -u https_proxy \
  /home/wwd/PEAR_work/envs/station/bin/pear-station piper snapshot --frames 3 \
  --config examples/models/qwen3_8_27b_pear/deploy/piper_station.yaml run_dir=/home/wwd/PEAR_work/runs/piper
```

CAN 接口不是 up 时，参照 lerobot 仓库的 `teleoperate_piper.sh`（调用 `scripts/setup_piper_can.sh`）配置。

**5. 首次上机冒烟 [可跳过，仅首次上机用]**（手放急停，桌面清空）：左臂 J1 来回动约 1.7°，结束时两臂失能，要托住。

```bash
cd ~/PEAR
env -u PYTHONPATH -u ALL_PROXY -u all_proxy -u HTTP_PROXY -u http_proxy -u HTTPS_PROXY -u https_proxy \
  /home/wwd/PEAR_work/envs/station/bin/pear-station piper smoke --side left --yes \
  --config examples/models/qwen3_8_27b_pear/deploy/piper_station.yaml run_dir=/home/wwd/PEAR_work/runs/piper
```

**6. 运行站端**

```bash
cd ~/PEAR
env -u PYTHONPATH -u ALL_PROXY -u all_proxy -u HTTP_PROXY -u http_proxy -u HTTPS_PROXY -u https_proxy \
  WORK_DIR=/home/wwd/PEAR_work \
  STATION_CONFIG=examples/models/qwen3_8_27b_pear/deploy/piper_station.yaml \
  SERVER=127.0.0.1:18000 NAME=pear RUN=/home/wwd/PEAR_work/runs/piper \
  bash examples/models/qwen3_8_27b_pear/deploy/run_station.sh
```

成功时终端停住并打印 `PiPER Control listening on ...` 和登录链接；立即回到提示符即为失败，上一行就是原因（如 `行 11: STATION_CONFIG: ...` 表示该变量为空）。

在 Chrome 打开它打印的登录链接：Enable（两臂低速对齐）→ Home → 输入任务。任务记录、图片和视频在 `$RUN/tasks/<任务编号>/`，每个任务约 400 MB。

**7. 退出**：页面 Home → Disable Motors → 终端 Ctrl+C。

## 常见问题

- **`Unknown scheme for proxy URL 'socks://…'`**：shell 里设了代理，命令前加 `env -u ...`（见第 6 步）。pytest 或站端报 `/opt/ros/...` 的 `lark` 缺失：同一原因（ROS 的 `PYTHONPATH`）。
- **Ctrl+C 退不出、终端刷 `Camera worker exited`**：站端电机未关时拒绝退出（页面提示 `Exit deferred`）。先页面 Disable Motors；仍卡住就强制结束进程组，两臂会保持在原姿态，不会掉：
  `kill -KILL -- -$(ps -u $USER -o pgid,cmd | grep pear.deploy.station.cli | grep -v grep | awk '{print $1}' | head -1)`
- **Home 报 `opening endpoint was not reached`**：夹爪到位容差太紧，`gripper_tolerance` 须不小于 0.03。
- **使能被拒或臂搁在止挡上**：止挡处 J2、J3 比限位超出约 2°，使能会先低速对齐；超出超过 10° 则拒绝。
- **`stale aggregate feedback`**：反馈延迟超过 0.1 s 即锁存故障，页面 Recover 无效，须重启站端。持续出现时先查对应臂是否掉电。
- **`missing aggregate feedback`**：该臂没有反馈，多为臂未上电或线缆松动。
- **示教**：臂上靠近夹爪的按键切换示教模式（绿灯），可手动摆姿态或收臂；运行站端前须切回正常（灯灭）。
- **上下文**：每轮思考约 3k~5k token，131072 上限约 20 轮，复杂长任务会提示 context full 后停止。
- **模型服务**：别重复启动；停止后用 `nvidia-smi` 确认两张卡的显存已释放。
