# L20 相机与数据手套统一发布设计

## 背景与根因

当前 `gloves/main` 并未删除相机实现。逐文件比较确认，MediaPipe、OpenCV、
WSL/dex-retargeting、相机可视化和低延迟参数仍在代码与测试中。用户认为相机功能
被覆盖的直接原因，是根 `README.md` 在手套版本发布时被改成了手套单线快速入门，
相机的安装、启动和验证只残留在二级文档中，导致仓库首页无法发现相机入口。

## 目标

将相机手势遥操和 SpringVR/Miiglove 数据手套遥操作为同一 L20 仿真平台的两个
并列输入源发布，同时把用户提供的完整 `Spring_SDK` 放进仓库，使克隆后的使用者
不需要另外寻找 Miiglove、USB 驱动或 Unity 示例包。

## 采用方案

仓库保持一套 `l20_official` 运行时，通过现有 `gui --input` 参数选择输入：

- `--input camera`：Windows OpenCV 采集视频，MediaPipe 输出 21 个手部关键点，
  WSL 中的 dex-retargeting/Pinocchio 转成 L20 关节命令；
- `--input springvr`：仓库内 Miiglove 读取 SpringVR USB 接收器，Python 监听 SDK
  UDP 帧，校验 1093 字节帧、48 个四元数、计数器、手别与完整性，然后进行
  L20 重定位映射；
- 两条路径最终都进入同一仲裁器、看门狗、急停和 MuJoCo L20 仿真后端；
- 真机输出仍保持禁用，界面必须明确显示 `SIMULATION ONLY`。

不采用分仓或 Git 子模块。分仓会继续造成入口割裂；子模块会让初次克隆缺文件，
不符合“一次克隆即可复现”。也不把 SDK 只放 GitHub Release，因为用户明确要求
SDK 文件位于仓库代码树中。

## 仓库结构

- `src/l20_official/`：统一运行时、两种输入适配器和界面；
- `Spring_SDK/`：原样保存用户提供的 66 个厂商文件，包括 Miiglove 客户端、
  USB 驱动、通信 DLL、UnityPackage、历史日志及 SDK 说明；
- `docs/camera-dex-retargeting-usage.md`：相机链路技术细节；
- `docs/springvr-direct-retarget-usage.md`：数据手套映射与反馈技术细节；
- `README.md`：首页并列呈现两种模式的安装、启动、验证和排障流程，并在结尾保留
  可复制的本机常用命令。

## SDK 定位与兼容

默认 SDK 路径改为仓库根目录的 `Spring_SDK`。仍支持
`--springvr-sdk-root <path>` 显式覆盖，以兼容现有外置 SDK 安装。启动器优先使用
显式参数；未提供时检测仓库内 SDK；两者都不存在时返回可操作的中文错误，不尝试
伪造 USB 数据。

厂商包约 79.5 MiB，最大单文件约 27.6 MiB，低于 GitHub 单文件 100 MiB 限制，
使用普通 Git 保存，不引入 Git LFS。敏感模式扫描未发现密钥。厂商包没有随附完整
的 SpringVR 再分发许可证，README 将如实标注其厂商来源和许可状态，使用者应按
自身授权使用；项目 Apache-2.0 许可证不自动覆盖该目录中的第三方二进制。

## README 信息架构

首页顺序固定为：

1. 安全声明与功能矩阵；
2. 一次性环境安装；
3. 数据手套模式（Miiglove/USB/UDP）；
4. 相机模式（OpenCV/MediaPipe/WSL）；
5. 两种模式的数据流与界面反馈差异；
6. 自动验证和无硬件复现；
7. 故障排查；
8. 第三方许可；
9. 最后一节“本机常用命令”。

两种模式必须分别给出复制即用的命令，不能只链接到二级文档。

## 测试与发布

- 新增测试验证未指定 SDK 路径时会发现仓库内 `Spring_SDK`；
- 保持现有相机和 SpringVR 单元/界面测试全绿；
- 运行 `validate --hand both`、`camera-validate --hand both` 和
  `springvr-check` 的非破坏性检查；
- 对 SDK 文件数、总大小和 Git 跟踪状态进行发布前校验；
- 发布前先把当前 `gloves/main` 推送为远端备份分支
  `archive/gloves-only-20260716`，再把整合提交更新到 `main`；
- 推送后通过 GitHub API 比对提交哈希，并确认线上 README 同时出现相机和手套入口。

真实相机画面和真实手套动作仍属于硬件验收项。自动测试只证明软件数据链、回放和
依赖检查，不把没有亲眼观察的硬件动作虚报为已验证。
