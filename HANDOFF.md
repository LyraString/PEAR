# PEAR 双 PiPER 实机部署交接

部署步骤、启动命令与故障处理见 `IAMREADME.md`。本文件以当前仓库提交为准。

## 当前状态

- 控制机仓库 `~/PEAR`（站端环境 `~/PEAR_work/envs/station`，记录 `~/PEAR_work/runs/piper/tasks/`）与远端 A100 `zhj@10.13.21.170`（内网 `172.16.5.30`，仓库 `/data0/zhj/pear`）已合并统一到同一 `main` 提交。
- 双机分支均统一指向 `origin`（`https://github.com/LyraString/PEAR.git`），A100 持久化 BF16 环境位于 `/data0/zhj/pear_work/envs/vllm033`。
- PiPER 站端插件位于 `pear/deploy/station/control/robots/piper/`，A100 与站端启动脚本位于 `examples/models/qwen3_8_27b_pear/deploy/`。
- 2026-12-08 晚间实机测试（3 轮任务完成 2 轮完整闭环）：蓝碗叠绿碗任务（18 轮）与拔试管并插入邻孔任务（16 轮）均零样本完成操作并自主退回 Home 位。
- 实机已验证关节限位 IK 诊断引导、`stopped_before_open` 夹爪张开停稳保护、`top_k: 20` 原生采样与流式重复熔断重采样均按预期生效。

## 关键决策

- 站端直连 `pyAgxArm`（固件 `v189`，正常运行采用 `move_js` MIT 关节 PD 模式，`speed_percent: 20`，`gripper_tolerance: 0.03`，`gripper_force_n: 1.0`，`disable_on_close: false`）；保留 `1.0` 夹持力作为被动顺应保护。
- 夹爪张开受阻保护：`PiperGripperOperation` 对张开与闭合统一启用 `0.5 s` 停稳判据（张开受阻返回 `stopped_before_open` 并锁定当前宽度，避免超时抛 `FAULT`；`Home` 仍严格要求完全张开）。
- IK 拒绝诊断对齐 YAM 并指明限位关节：`PiperKinematics.unreachable_message` 输出各轴可达比例及具体饱和关节（如 `wrist pitch J5 hit +70° limit` 及负 `roll` / 内转 `yaw` 解锁方向）。
- 采样参数回归原生稳定点：`piper_station.yaml` 采用权重自带 `top_k: 20`、`repetition_penalty: 1.0`、`max_output_tokens: 16384`。
- 流式防退化熔断：`VLLMClient` 流式检测连续单字符（`≥ 64`）或低多样性符号循环（`200` 字符内 `≤ 5` 种字符），秒级断流并自动重采样最多 2 次。
- 双臂共享基座中心坐标系（`+x` 前、`+y` 左、`+z` 上），基座间距 `0.595 m`（`y = ±29.75 cm`），法兰 `+Z` 工具偏移 `0.145 m`，夹爪满行程触发（正值全开、负值闭合至接触停稳、`0` 保持）。
- 4 卡 A100 BF16 / 两卡 NVFP4 与站端默认预算统一为 `260096` token / `180` 图；2 卡 BF16 保留 `65536` / `60`。
- `PiperKinematics.solve_arm` 保持 SDK 硬件限位不变（`MAX_IK_EVALUATIONS = 150`），初值未收敛时回退正/反弯腕部多初值并取 `||q - start||` 最小解。

## 已验证结果

- 实机闭环验证：遇到 `J5 +70°` 限位报错后，模型可在下一轮主动输出 `roll: -0.55, yaw: +0.15` 跨过中线死区完成叠碗；松爪停在 `9.3 cm` 时经 `stopped_before_open` 正常放行归位；流式熔断可在 `< 1 s` 内拦截开局复读并重抽恢复。
- 腕部俯仰与内摆耦合：`roll ≈ 0` 仅限近桌面，`-0.45 ~ -0.30` 覆盖 `z ≈ 0~16 cm`，`z ≈ 16~28 cm` 需放平至 `-1.1 ~ -0.7`；跨中线顺转 `yaw`（右臂 `+yaw`、左臂 `-yaw`）可释放腕部扭转。
- 相机标定：指尖触桌 `z ≈ 0 cm`；`head` 浅俯角（上 `+x`、左 `+y`）；腕部相机位于夹爪背侧（`+x`）支架平行指尖观察，画面中心在指尖前方数厘米，捏合点位于画面底边两指之间。

## 接手须知

- 双机多人共用：不做全局修改；只按进程组清理自己的进程；临时文件用完即删；掉电重启 CAN 后执行 `setup_piper_can.sh`。
- 控制机命令前必须加 `env -u PYTHONPATH -u ALL_PROXY -u all_proxy -u HTTP_PROXY -u http_proxy -u HTTPS_PROXY -u https_proxy` 隔离 ROS 与代理；迁往新机器时替换 `piper_station.yaml` 中的 CAN 序列号与 RealSense 序列号。
- 电机开启时站端拒绝 Ctrl+C，须先在页面 Disable Motors。
- 启动模型服务、使能或移动真机由用户亲自执行；离线验证仅用单元测试或无硬件脚本。

## 明确待办

1. 推送远端仓库（用户执行）：在任一机器执行 `git push origin main` 输入 GitHub 凭据，即可将统一后的 `main` 同步至 `LyraString/PEAR` 供新机器直接 `git clone`。
2. 拓展任务评测（按需）：进一步测试双臂协同传递、遮挡抓取等复杂场景下的零样本边界。
