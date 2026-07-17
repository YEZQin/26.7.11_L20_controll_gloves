# 统一仓库低延迟发布与 README 设计

## 目标

把已验证的 L20 相机低延迟版本完整反映到统一仓库
`YEZQin/26.7.11_L20_controll_gloves` 的 `main`，同时保留统一仓库现有的
SpringVR、Miiglove SDK、相机遥操和样例回放功能。

## 仓库对照结论

- 统一仓库 `gloves/main` 已包含低延迟代码提交 `516e71d` 与 `1924f24`。
- 低延迟代码参数已经是相机 `low_pass_alpha=0.35` 和相机专用
  `3000 raw-unit/s`；无需重复合并或改动控制架构。
- 统一仓库尚缺低延迟验证提交 `da8efb0` 中的使用说明和验证记录。
- 原仓库 README 的常用命令已经被统一 README 更完整地覆盖，应保留统一 README
  的结构并补充说明，不回退或整文件覆盖。

## README 设计

相机章节增加一个明确的首次初始化流程：先在项目目录运行
`scripts/setup_windows.ps1` 创建/修复 Python 3.12 环境，再运行
`scripts/setup_camera_wsl.ps1` 安装 Windows 相机依赖和 WSL Pinocchio/
dex-retargeting，最后运行 `camera-validate --hand both`。

相机启动状态说明应覆盖：

- `DISARMED` 是启动安全状态；系统在等待相机、匹配的左右手、MediaPipe 21 点、
  WSL 优化器和首个有效 16 关节命令。
- 默认相机模式只在首个有效优化结果到达时自动 ARM；使用
  `--no-camera-auto-arm` 时必须手动 ARM。
- `HOLD` 不是开手校准。ARM 后超过 150 ms 没有有效命令、跟踪丢失、识别到错误
  手别、优化器异常或用户主动保持时，安全仲裁器冻结最后一个安全姿态并停止继续
  下发动作。
- 恢复时确认 `WSL READY`、`TRACKING` 和手别一致，再按 ARM/继续；仍不恢复时关闭
  占用摄像头的软件并重启命令。
- 所有相机说明持续标明 `hardware_output=false`，不暗示已接入 CAN/ROS2 真机输出。

## 发布边界

本次只修改文档和发布记录，不改变 Python 控制代码、MuJoCo 参数、30 Hz 仲裁、
150 ms 看门狗或非相机输入限速。发布前运行统一仓库全量测试、README 命令/链接检查、
左右手模型验证和相机依赖验证。验证通过后以非强制快进方式推送到统一仓库 `main`；
原低延迟分支继续保留。
