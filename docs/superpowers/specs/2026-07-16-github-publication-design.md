# GitHub 独立发布设计

日期：2026-07-16

## 目标

把当前已经过低延迟、拇指映射和独立安全窗验证的分支发布为独立公开仓库：

- GitHub 所有者：`YEZQin`
- 仓库名：`26.7.11_L20_controll_gloves`
- 公开地址：`https://github.com/YEZQin/26.7.11_L20_controll_gloves`
- 默认分支：`main`

原远端 `origin=https://github.com/YEZQin/26.7.11_L20_controll.git` 保持不变；新仓库使用额外远端 `gloves`，避免破坏原项目关联。

## 发布方式选择

采用“保留完整历史的独立仓库”：把当前 `codex/springvr-fast-thumb-safety-panel` 的已验证提交直接推送为新仓库 `main`。这比无历史压缩快照更容易审计和继续开发，也比在原仓库创建手套分支更便于第三方克隆后立即得到正确版本。

目标仓库尚不存在，因此无需创建针对空仓库的 Pull Request。使用 GitHub CLI 创建公开仓库并推送 `HEAD:main`；本地功能分支名称不改变。

## 发布内容与边界

发布 Git 已跟踪的源码、测试、L20 官方模型资产、样例数据、安装脚本和文档。以下内容继续由 `.gitignore` 排除：虚拟环境、pip/pytest 缓存、构建目录、日志、上游临时检出、WSL 相机环境和大型运行产物。

厂商 `Spring_SDK` 不复制进仓库。README 明确要求用户自行合法取得 SDK，并通过 `--springvr-sdk-root` 指向本地目录。Miiglove 继续独占 USB，L20 只消费 SDK UDP；程序始终保持 `SIMULATION ONLY / HARDWARE OUTPUT DISABLED`。

## README 结构

README 使用中文为主，并提供复制即可执行的 PowerShell 代码块：

1. 项目定位、安全边界和最终功能；
2. 数据链路和低延迟指标；
3. Windows/Python/SDK/硬件前置要求；
4. 从 `git clone` 到安装、双手验证的最短路径；
5. SpringVR/Miiglove 一键检查、快速张开同步、可选拇指对掌确认和显式 ARM；
6. 主数据窗口与独立安全窗口的状态、按钮和故障恢复；
7. 无手套样例回放和开发测试；
8. USB、驱动、UDP、端口占用和数据陈旧排障；
9. 仓库结构、官方资产来源和许可证边界；
10. 结尾单独放置“本机常用命令”，固定使用用户当前路径 `D:\yezq\26.7.11_L20_controll` 和 SDK 路径 `D:\yezq\Spring_SDK`，便于直接复制粘贴。

## 验证与发布门

发布前必须满足：

- 工作区只包含本次 README/发布文档改动；
- 无 Git 跟踪文件超过 GitHub 单文件限制；
- `python -m pytest -q` 全量通过；
- `python -m l20_official validate --hand both` 左右手通过且 `hardware_output=false`；
- README 中所有 CLI 参数来自当前 `--help`，路径和动作名称与程序一致；
- `git diff --check` 无错误；
- GitHub CLI 已认证为 `YEZQin`，目标仓库创建成功，`main` 推送成功；
- 发布后读取 GitHub 仓库元数据，确认公开可访问、默认分支为 `main`、远端提交等于本地 `HEAD`。

## 失败处理

- 若目标仓库在发布前已出现，停止创建并先核对其所有者、默认分支和内容，不覆盖未知提交；
- 若认证或仓库创建失败，不修改 `origin`，保留本地提交并报告精确错误；
- 若推送失败，不强推；先确认远端是否为空及本地/远端提交关系；
- 若验证失败，修复后重新完整验证，禁止发布已知失败版本。
