# Unified Camera and Glove SDK Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Publish one reproducible L20 simulation repository with discoverable camera and SpringVR glove input modes and the complete bundled Spring SDK.

**Architecture:** Keep the existing `l20_official gui --input` multiplexer and both tested input pipelines. Change only SDK discovery so the checked-in `Spring_SDK` is the no-argument default, then restructure the root README so camera and glove are equal first-class workflows. Preserve the current glove-only publication as a remote archive branch before updating GitHub `main`.

**Tech Stack:** Python 3.10–3.12, pytest, PyQt5, MuJoCo, OpenCV/MediaPipe, WSL2/dex-retargeting, SpringVR/Miiglove UDP, PowerShell, Git/GitHub CLI.

## Global Constraints

- Hardware output remains disabled and every primary workflow must say `SIMULATION ONLY / HARDWARE OUTPUT DISABLED`.
- `camera` and `springvr` remain separate input adapters behind the same `gui --input` interface.
- All 66 files from `D:\yezq\Spring_SDK` are copied without renaming into repository directory `Spring_SDK/`.
- Explicit `--springvr-sdk-root` and `SPRINGVR_SDK_ROOT` continue to override the bundled default.
- No file may exceed GitHub's 100 MiB per-file limit.
- The last README section is `本机常用命令` and contains copy-paste commands for both camera and glove modes.

---

### Task 1: Make the bundled SDK the tested default

**Files:**
- Modify: `tests/official/test_springvr_launcher.py`
- Modify: `src/l20_official/springvr_launcher.py`

**Interfaces:**
- Consumes: repository root resolved from `Path(__file__).resolve().parents[2]`.
- Produces: `DEFAULT_SDK_ROOT: Path` and unchanged `resolve_sdk_root(explicit_root, environ)` precedence.

- [ ] **Step 1: Write the failing default-path test**

Import `DEFAULT_SDK_ROOT` and replace the old machine-specific assertion with:

```python
PROJECT_ROOT = Path(__file__).resolve().parents[2]


def test_explicit_sdk_root_beats_environment_and_bundled_default(tmp_path: Path) -> None:
    explicit = tmp_path / "explicit"
    environment = {"SPRINGVR_SDK_ROOT": str(tmp_path / "environment")}

    assert resolve_sdk_root(explicit, environ=environment) == explicit.resolve()
    assert resolve_sdk_root(None, environ=environment) == (tmp_path / "environment").resolve()
    assert DEFAULT_SDK_ROOT == PROJECT_ROOT / "Spring_SDK"
    assert resolve_sdk_root(None, environ={}) == DEFAULT_SDK_ROOT.resolve()
```

- [ ] **Step 2: Run the focused test and verify RED**

Run:

```powershell
.\.venv\Scripts\python.exe -m pytest tests\official\test_springvr_launcher.py::test_explicit_sdk_root_beats_environment_and_bundled_default -q
```

Expected: FAIL because the default is still `D:\yezq\Spring_SDK`.

- [ ] **Step 3: Implement the repository-relative default**

Move `_PROJECT_ROOT` before the default and define:

```python
_PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_SDK_ROOT = _PROJECT_ROOT / "Spring_SDK"
```

Keep precedence in `resolve_sdk_root` as explicit argument, then environment variable, then bundled default.

- [ ] **Step 4: Run focused and launcher tests**

Run:

```powershell
.\.venv\Scripts\python.exe -m pytest tests\official\test_springvr_launcher.py -q
```

Expected: all launcher tests PASS.

- [ ] **Step 5: Commit**

```powershell
git add src/l20_official/springvr_launcher.py tests/official/test_springvr_launcher.py
git commit -m "fix: use bundled SpringVR SDK by default"
```

### Task 2: Vendor the complete Spring SDK

**Files:**
- Create: `Spring_SDK/README.md`
- Create: `Spring_SDK/SpringVR_SDK_20221116_Unity2021.3.13.unitypackage`
- Create: `Spring_SDK/Miiglove.2022.11.10/**` (all source-directory descendants)

**Interfaces:**
- Consumes: source directory `D:\yezq\Spring_SDK`.
- Produces: repository-local SDK root accepted by `verify_sdk(DEFAULT_SDK_ROOT)` and Miiglove executable at `DEFAULT_SDK_ROOT / MIIGLOVE_RELATIVE_PATH`.

- [ ] **Step 1: Record the source inventory**

Run a read-only PowerShell inventory and require `Files=66`, total bytes `83357363`, and maximum file size below `100MB`.

- [ ] **Step 2: Copy the SDK directory mechanically**

Copy every file and directory from `D:\yezq\Spring_SDK` into repository `Spring_SDK/`, preserving relative names and binary contents.

- [ ] **Step 3: Verify byte-for-byte identity**

For each relative path, compute SHA-256 in source and destination and require no missing, extra, or changed file. Run `verify_sdk(DEFAULT_SDK_ROOT)` against `config/springvr_sdk_manifest.json`.

- [ ] **Step 4: Confirm Git can publish the inventory**

Run:

```powershell
git status --short -- Spring_SDK
git check-ignore -v Spring_SDK/README.md
```

Expected: all SDK files are unignored additions and no individual file is at least 100 MiB.

- [ ] **Step 5: Commit**

```powershell
git add -- Spring_SDK
git commit -m "build: bundle SpringVR Miiglove SDK"
```

### Task 3: Replace the glove-only README with a two-input quickstart

**Files:**
- Modify: `README.md`

**Interfaces:**
- Consumes: CLI inputs `camera` and `springvr`, bundled `Spring_SDK`, camera setup script, and existing detailed usage documents.
- Produces: a root-level quickstart that can be followed without discovering secondary documentation first.

- [ ] **Step 1: Define the README acceptance contract**

The document must contain these exact discoverability markers:

```text
--input springvr
--input camera
Spring_SDK\Miiglove.2022.11.10\Miiglove\Miiglove.2022.11.10.exe
scripts\setup_camera_wsl.ps1
camera-validate --hand both
springvr-check
SIMULATION ONLY / HARDWARE OUTPUT DISABLED
## 本机常用命令
```

The last heading must be `## 本机常用命令`.

- [ ] **Step 2: Write the unified README**

Use this top-level order:

```markdown
# 26.7.11_L20_controll_gloves
## 两种实时输入模式
## 统一数据流与安全边界
## 环境要求
## 克隆与基础安装
## 方式一：数据手套遥操
## 方式二：相机手势遥操
## 界面反馈与安全控制
## 无硬件自动复现
## 常见问题
## 开发验证
## 项目结构与第三方许可
## 本机常用命令
```

The glove section uses the repository-local SDK by default and explains Miiglove USB ownership, UDP port 7652, 48 quaternions, quick-open synchronization, thumb opposition confirmation, integrity feedback, and one-click Miiglove/UDP checking.

The camera section installs the `camera` extra through `scripts\setup_camera_wsl.ps1`, validates both hands, and starts:

```powershell
.\.venv\Scripts\python.exe -m l20_official gui --hand right --input camera --camera 0 --viewer --dashboard --real-time --frames 0
```

- [ ] **Step 3: Check links, fences, commands, and final section**

Programmatically assert every relative Markdown link resolves, code fences are balanced, all contract markers exist, and the final H2 heading is `本机常用命令`.

- [ ] **Step 4: Commit**

```powershell
git add README.md
git commit -m "docs: document camera and glove workflows"
```

### Task 4: Verify both input pipelines and the publication tree

**Files:**
- Modify: `docs/verification.md`

**Interfaces:**
- Consumes: committed code, SDK, README, sample camera landmarks, and glove replay frames.
- Produces: fresh reproducible verification evidence without claiming unobserved hardware behavior.

- [ ] **Step 1: Run focused camera and glove suites**

```powershell
$env:QT_QPA_PLATFORM='offscreen'
.\.venv\Scripts\python.exe -m pytest tests\official\test_camera_cli.py tests\official\test_camera_teleop.py tests\official\test_springvr_launcher.py tests\official\test_springvr_runtime.py -q
```

Expected: all selected tests PASS.

- [ ] **Step 2: Run the complete suite and model validation**

```powershell
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m l20_official validate --hand both
```

Expected: all tests PASS; both hands report `ok=true` and `hardware_output=false`.

- [ ] **Step 3: Run non-mutating integration diagnostics**

```powershell
.\.venv\Scripts\python.exe -m l20_official camera-validate --hand both
.\.venv\Scripts\python.exe -m l20_official springvr-check --sdk-root .\Spring_SDK --host 0.0.0.0 --port 7652
```

Record software dependency/model results separately from physical camera, USB, glove, Miiglove and live UDP status.

- [ ] **Step 4: Append dated evidence and commit**

Append exact command results to `docs/verification.md`, run `git diff --check`, then:

```powershell
git add docs/verification.md
git commit -m "docs: record unified input verification"
```

### Task 5: Preserve and update GitHub safely

**Files:** None.

**Interfaces:**
- Consumes: local branch `codex/unify-camera-glove-sdk`, remote `gloves/main` at `19a3c42f2ffdad42aef954b98c9197855adf0057`.
- Produces: immutable remote archive branch and updated public `main`.

- [ ] **Step 1: Create the remote recovery branch**

```powershell
git push gloves 19a3c42f2ffdad42aef954b98c9197855adf0057:refs/heads/archive/gloves-only-20260716
```

Verify the archive branch resolves to the exact old SHA before updating `main`.

- [ ] **Step 2: Push the integration branch for reviewability**

```powershell
git push -u gloves codex/unify-camera-glove-sdk
```

- [ ] **Step 3: Update the new repository default branch**

After all verification passes, push the tested HEAD to `gloves/main` using a normal fast-forward push:

```powershell
git push gloves HEAD:main
```

- [ ] **Step 4: Verify GitHub contents**

Use `git ls-remote` and GitHub API to require local HEAD, remote `main`, and API `main` to have the same SHA. Confirm the online tree contains `Spring_SDK`, and the online README contains both `--input camera` and `--input springvr`.
