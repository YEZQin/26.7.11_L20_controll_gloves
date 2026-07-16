# GitHub 独立发布 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 将当前手套增强版整理成易复现项目，并发布为公开仓库 `YEZQin/26.7.11_L20_controll_gloves` 的 `main` 分支。

**Architecture:** 保留当前完整 Git 历史和原 `origin`，增加 `gloves` 远端并把当前已验证 `HEAD` 推送为新仓库 `main`。README 作为唯一快速入口，链接详细手册，同时在结尾提供用户本机路径下可直接复制的 PowerShell 命令。

**Tech Stack:** Git、GitHub CLI、Markdown、PowerShell、Python 3.10–3.12、pytest、MuJoCo、PyQt5、Miiglove SDK UDP。

## Global Constraints

- 目标仓库固定为公开的 `YEZQin/26.7.11_L20_controll_gloves`，默认分支固定为 `main`。
- 原远端 `origin` 不修改；新远端名称固定为 `gloves`。
- 不提交 `D:\yezq\Spring_SDK`、虚拟环境、缓存、日志、构建目录或运行产物。
- README 必须保留 `SIMULATION ONLY / HARDWARE OUTPUT DISABLED`，不得暗示实体 L20 输出已启用。
- Miiglove 独占 USB，L20 只消费 SDK UDP 7652。
- 最后一个 README 章节必须是使用 `D:\yezq\26.7.11_L20_controll` 和 `D:\yezq\Spring_SDK` 的本机复制粘贴命令。

---

### Task 1: 重写快速复现 README

**Files:**
- Modify: `README.md`
- Reference: `docs/springvr-direct-retarget-usage.md`
- Reference: `docs/verification.md`
- Reference: `scripts/setup_windows.ps1`

**Interfaces:**
- Consumes: 当前 CLI `l20_official gui|validate|springvr-check|springvr-listen` 和 `scripts/setup_windows.ps1`。
- Produces: 第三方从克隆、安装到手套遥操的单页入口，以及用户本机复制粘贴命令。

- [ ] **Step 1: 写 README 内容契约检查并确认旧 README 不满足**

Run:

```powershell
$text = Get-Content -Raw -Encoding UTF8 README.md
$required = @('26.7.11_L20_controll_gloves','快速张开同步','拇指对掌确认','独立安全控制窗','本机常用命令','D:\yezq\Spring_SDK')
$missing = $required | Where-Object { $text -notmatch [regex]::Escape($_) }
if ($missing.Count -eq 0) { throw '旧 README 意外满足新发布契约' }
$missing
```

Expected: 输出至少一个缺失项并退出 0，证明需要重写。

- [ ] **Step 2: 用完整发布入口替换 README**

README 必须依次包含：项目定位与安全警告、已实现功能、数据链路、环境要求、克隆与安装、双手验证、SpringVR 启动、Miiglove 一键检查、快速张开同步、可选拇指确认、独立安全窗按钮、反馈字段、无硬件演示、排障、测试、目录结构、上游来源、许可证、本机常用命令。所有命令使用当前 CLI 中存在的参数；详细说明链接到 `docs/springvr-direct-retarget-usage.md` 和 `docs/verification.md`。

- [ ] **Step 3: 运行 README 内容契约检查**

Run:

```powershell
$text = Get-Content -Raw -Encoding UTF8 README.md
$required = @('26.7.11_L20_controll_gloves','SIMULATION ONLY','HARDWARE OUTPUT DISABLED','Python 3.10','springvr-check','springvr-listen','快速张开同步','拇指对掌确认','独立安全控制窗','443 passed','本机常用命令','D:\yezq\26.7.11_L20_controll','D:\yezq\Spring_SDK')
$missing = $required | Where-Object { $text -notmatch [regex]::Escape($_) }
if ($missing.Count) { throw "README missing: $($missing -join ', ')" }
if (-not $text.TrimEnd().EndsWith('```')) { throw 'README must end with the local command block' }
```

Expected: 无输出，退出码 0。

- [ ] **Step 4: 提交 README**

```powershell
git add README.md
git commit -m "docs: add gloves quickstart readme"
```

### Task 2: 发布前完整验证

**Files:**
- Verify: `README.md`
- Verify: `.gitignore`
- Verify: all tracked project files

**Interfaces:**
- Consumes: Task 1 的 README 和当前代码。
- Produces: 可发布的干净提交、测试证据和 GitHub 大文件检查结果。

- [ ] **Step 1: 检查跟踪文件大小和禁止路径**

Run:

```powershell
$tracked = git ls-files -z
$paths = ($tracked -split "`0") | Where-Object { $_ }
$large = foreach ($path in $paths) { $item = Get-Item -LiteralPath $path; if ($item.Length -ge 90MB) { $path } }
if ($large) { throw "GitHub oversized files: $($large -join ', ')" }
$forbidden = $paths | Where-Object { $_ -match '(^|/)(\.venv|\.pip-cache|\.pytest_cache|build|dist|data/logs)/' -or $_ -match '^Spring_SDK/' }
if ($forbidden) { throw "Forbidden tracked paths: $($forbidden -join ', ')" }
```

Expected: 无输出，退出码 0。

- [ ] **Step 2: 运行全量测试与双手验证**

Run:

```powershell
$env:QT_QPA_PLATFORM='offscreen'
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m l20_official validate --hand both
git diff --check
```

Expected: 443 项全部通过；左右手均 `ok=true`、`hardware_output=false`；空白检查无输出。

- [ ] **Step 3: 确认发布提交范围**

Run:

```powershell
git status -sb
git log -5 --oneline
git diff origin/main...HEAD --stat
```

Expected: 工作区干净，当前分支为 `codex/springvr-fast-thumb-safety-panel`，README 和手套增强提交都在 `HEAD` 历史中。

### Task 3: 创建公开仓库并推送 main

**Files:**
- External write: GitHub repository `YEZQin/26.7.11_L20_controll_gloves`
- Local git config: add remote `gloves`

**Interfaces:**
- Consumes: Task 2 的干净、已验证 `HEAD`。
- Produces: 公开 GitHub 仓库、默认 `main` 和与本地一致的远端提交。

- [ ] **Step 1: 再次确认认证和目标仓库不存在**

Run:

```powershell
gh auth status
gh repo view YEZQin/26.7.11_L20_controll_gloves --json nameWithOwner,url
```

Expected: 认证账号为 `YEZQin`；第二条返回未找到。若仓库已经存在，停止并检查其内容，不覆盖。

- [ ] **Step 2: 创建公开空仓库并增加独立远端**

Run:

```powershell
gh repo create YEZQin/26.7.11_L20_controll_gloves --public --description 'LinkerHand L20 MuJoCo teleoperation with SpringVR/Miiglove data gloves'
git remote add gloves https://github.com/YEZQin/26.7.11_L20_controll_gloves.git
```

Expected: GitHub 返回仓库 URL；`git remote get-url origin` 仍指向原仓库，`git remote get-url gloves` 指向新仓库。

- [ ] **Step 3: 将当前验证提交推送为默认 main**

Run:

```powershell
git push -u gloves HEAD:main
gh repo edit YEZQin/26.7.11_L20_controll_gloves --default-branch main
```

Expected: 新建 `main` 并设置跟踪；GitHub 默认分支为 `main`。不强推、不改本地分支名称。

- [ ] **Step 4: 发布后核对公开状态和提交一致性**

Run:

```powershell
$repo = gh repo view YEZQin/26.7.11_L20_controll_gloves --json nameWithOwner,url,visibility,defaultBranchRef | ConvertFrom-Json
$local = git rev-parse HEAD
$remote = git ls-remote gloves refs/heads/main | ForEach-Object { ($_ -split "`t")[0] }
if ($repo.visibility -ne 'PUBLIC' -or $repo.defaultBranchRef.name -ne 'main' -or $local -ne $remote) { throw 'Published repository verification failed' }
$repo
```

Expected: `nameWithOwner=YEZQin/26.7.11_L20_controll_gloves`、`visibility=PUBLIC`、默认分支 `main`，本地与远端 SHA 完全相同。
