# SpringVR 低延迟、拇指展开与独立安全窗 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在保留 Miiglove 读取 USB、L20 只消费 SDK UDP 的前提下，将 SpringVR 仿真遥操软件响应压到 150 ms 目标内，修正拇指展开/对掌映射，并提供常驻独立安全控制窗口。

**Architecture:** 控制链使用 SpringVR 专用的 6000 raw/s 斜率、墙钟增量和平滑的截止时间调度，SpringVR 默认 MuJoCo 后端使用 `kp=20`、`damping=0.5`。直接重定位以官方“张开”q16 为基线，支持一次张开同步与一次可选拇指对掌终点确认；Qt 主进程增加共享事件队列的 `SafetyControlWindow`，ARM 准入由单一纯函数计算。

**Tech Stack:** Python 3.11、NumPy、MuJoCo 3.10、PyQt5、pytest、Miiglove SDK UDP。

## Global Constraints

- 只驱动 MuJoCo 仿真，持续显示 `SIMULATION ONLY / HARDWARE OUTPUT DISABLED`。
- Miiglove 继续独占 USB；L20 不初始化手套、不打开 USB，只消费 SDK UDP `0.0.0.0:7652`。
- SpringVR 看门狗保持 150 ms，校准/同步期间必须 DISARM，急停复位后不得自动 ARM。
- 非 SpringVR 输入保持现有平滑率和动力学行为。
- 张开参考和拇指对掌轴只保存在本次进程会话，不生成用户校准文件。

---

### Task 1: SpringVR 专用低延迟控制链

**Files:**
- Create: `src/l20_official/timing.py`
- Modify: `src/l20_official/runtime.py`
- Modify: `src/l20_sim/mujoco_backend.py`
- Test: `tests/official/test_timing.py`
- Test: `tests/official/test_runtime.py`
- Test: `tests/test_mujoco_backend.py`

**Interfaces:**
- Produces: `bounded_elapsed(previous: float, current: float, *, minimum: float, maximum: float = 0.020) -> float`。
- Produces: `DeadlinePacer(period: float, *, clock: Callable[[], float], sleep: Callable[[float], None])`，提供 `reset()` 和 `wait()`。
- Produces: `MujocoBackend(hand, *, gui=False, position_kp=10.0, joint_damping=0.8)`。
- Produces: `SPRINGVR_COMMAND_SMOOTHING_RATE = 6000.0`。

- [ ] **Step 1: 写失败测试，固定墙钟增量与截止时间行为**

```python
def test_bounded_elapsed_uses_minimum_and_twenty_ms_cap():
    assert bounded_elapsed(1.0, 1.0, minimum=0.002) == 0.002
    assert bounded_elapsed(1.0, 1.2, minimum=0.002) == 0.020

def test_deadline_pacer_only_sleeps_remaining_budget():
    clock = iter((1.000, 1.001, 1.003, 1.020)).__next__
    sleeps = []
    pacer = DeadlinePacer(0.002, clock=clock, sleep=sleeps.append)
    pacer.reset()
    pacer.wait()
    pacer.wait()
    assert sleeps == pytest.approx([0.001])
```

- [ ] **Step 2: 运行失败测试**

Run: `python -m pytest tests/official/test_timing.py -q`

Expected: FAIL，`l20_official.timing` 尚不存在。

- [ ] **Step 3: 实现有界增量和截止时间调度**

```python
def bounded_elapsed(previous, current, *, minimum, maximum=0.020):
    return min(maximum, max(minimum, current - previous))

class DeadlinePacer:
    def reset(self): self._deadline = self._clock() + self.period
    def wait(self):
        now = self._clock()
        remaining = self._deadline - now
        if remaining > 0.0: self._sleep(remaining)
        now = self._clock()
        self._deadline = (
            now + self.period if now - self._deadline >= self.period * 5.0
            else self._deadline + self.period
        )
```

- [ ] **Step 4: 写失败测试，固定 SpringVR 平滑率及专用后端参数**

```python
def test_springvr_uses_fast_smoothing_and_backend_dynamics():
    runtime = OfficialRuntime(RuntimeConfig(hand="right", input="springvr"))
    assert runtime.smoother.max_delta_per_second == 6000.0
    assert runtime.backend.position_kp == 20.0
    assert runtime.backend.joint_damping == 0.5

def test_custom_dynamics_reach_model_arrays():
    backend = MujocoBackend("right", position_kp=20.0, joint_damping=0.5)
    backend.load()
    assert backend.model.dof_damping == pytest.approx(0.5)
    assert backend.model.actuator_gainprm[:, 0] == pytest.approx(20.0)
    assert backend.model.actuator_biasprm[:, 1] == pytest.approx(-20.0)
```

- [ ] **Step 5: 运行失败测试**

Run: `python -m pytest tests/official/test_runtime.py tests/test_mujoco_backend.py -q`

Expected: FAIL，SpringVR 仍为 600，后端构造函数不接受动力学参数。

- [ ] **Step 6: 实现专用平滑率、动力学和墙钟循环**

```python
SPRINGVR_COMMAND_SMOOTHING_RATE = 6000.0
backend = backend or MujocoBackend(
    config.hand, gui=config.viewer,
    position_kp=20.0 if config.input == "springvr" else 10.0,
    joint_damping=0.5 if config.input == "springvr" else 0.8,
)
smoothing_rate = {
    "camera": CAMERA_COMMAND_SMOOTHING_RATE,
    "springvr": SPRINGVR_COMMAND_SMOOTHING_RATE,
}.get(config.input, DEFAULT_COMMAND_SMOOTHING_RATE)
```

运行循环在每轮使用 `bounded_elapsed()` 作为 `CommandSmoother.apply(..., dt=...)` 的增量，并用 `DeadlinePacer.wait()` 替换固定 `time.sleep(time_step)`；`real_time=False` 不休眠。

- [ ] **Step 7: 验证低延迟任务并提交**

Run: `python -m pytest tests/official/test_timing.py tests/official/test_runtime.py tests/test_mujoco_backend.py -q`

Expected: PASS；255 全行程平滑测试在 44 ms 内到达，SpringVR 后端阶跃 T90 小于 80 ms、过冲小于 5%。

```powershell
git add src/l20_official/timing.py src/l20_official/runtime.py src/l20_sim/mujoco_backend.py tests/official/test_timing.py tests/official/test_runtime.py tests/test_mujoco_backend.py
git commit -m "perf: reduce SpringVR teleoperation latency"
```

### Task 2: 官方张开基线和拇指对掌轴

**Files:**
- Modify: `src/l20_official/springvr_direct_retargeting.py`
- Test: `tests/official/test_springvr_direct_retargeting.py`

**Interfaces:**
- Produces: `official_open_q16: Mapping[str, float]`，由官方 raw20 张开预设映射得到。
- Produces: `apply_thumb_opposition(frames: Sequence[SpringVrFrame]) -> None`。
- Produces: `thumb_alignment_source: str`，值为 `hand_default` 或 `session_thumb_opposition`。

- [ ] **Step 1: 写失败测试，张开同步必须输出官方张开姿态**

```python
@pytest.mark.parametrize("hand", ["left", "right"])
def test_open_zero_maps_to_official_open_baseline(hand):
    retargeter = SpringVrDirectRetargeter(hand)
    frames = open_frames_for_hand(hand)
    retargeter.apply_open_zero(frames)
    q16 = OfficialL20Mapper.for_hand(hand).to_q16(retargeter.map(frames[-1]).command)
    expected = OfficialL20Mapper.for_hand(hand).to_q16(
        OfficialCommand20.from_values((255,255,255,255,255,255,10,100,180,240,245,255,255,255,255,255,255,255,255,255))
    )
    assert q16 == pytest.approx(expected)
    assert q16["thumb_joint0"] == pytest.approx(-0.297, abs=0.002)
```

- [ ] **Step 2: 运行失败测试**

Run: `python -m pytest tests/official/test_springvr_direct_retargeting.py -q`

Expected: FAIL，当前相对零位输出 `thumb_joint0=0`。

- [ ] **Step 3: 实现官方基线叠加和分轴弯曲**

```python
OFFICIAL_OPEN_RAW20 = (255,255,255,255,255,255,10,100,180,240,245,255,255,255,255,255,255,255,255,255)
self._open_q16 = self.mapper.to_q16(OfficialCommand20.from_values(OFFICIAL_OPEN_RAW20))
q16["thumb_joint0"] = self._open_q16["thumb_joint0"] + abduction
q16["thumb_joint1"] = self._open_q16["thumb_joint1"] + opposition
q16["thumb_joint2"] = self._open_q16["thumb_joint2"] + max(0.0, abs(vectors[0][0]) - FLEX_DEADZONE)
```

四个长指同样把相对动作叠加到 `self._open_q16`；所有输出继续由 `OfficialL20Mapper.to_command20()` 限幅。

- [ ] **Step 4: 写失败测试，对掌确认学习方向且失败时原子保留旧轴**

```python
def test_thumb_opposition_capture_learns_signed_axis():
    retargeter = SpringVrDirectRetargeter("left")
    retargeter.apply_open_zero(open_frames)
    retargeter.apply_thumb_opposition(held_frames(angle=0.7, axis=(0, 1, 0)))
    assert retargeter.thumb_alignment_source == "session_thumb_opposition"
    assert mapped_q16(retargeter, held_frames()[-1])["thumb_joint1"] > 1.0

def test_short_thumb_span_preserves_default_axis():
    previous = retargeter.thumb_opposition_axis
    with pytest.raises(ValueError, match="0.15 rad"):
        retargeter.apply_thumb_opposition(held_frames(angle=0.05))
    assert retargeter.thumb_opposition_axis == previous
```

- [ ] **Step 5: 实现稳定终点采样与投影**

复用张开同步的 30 帧、设备、坐标系、时间间隔和稳定度校验。用拇指近节相对张开参考旋转向量的中值 `v` 计算 `axis=v/|v|` 和 `span=|v|`；只有全部校验成功才原子替换会话轴。`thumb_joint1` 使用 `max(0, dot(v, axis))/span`，`thumb_joint0` 使用去掉对掌投影后的正交分量。

- [ ] **Step 6: 验证并提交拇指映射**

Run: `python -m pytest tests/official/test_springvr_direct_retargeting.py -q`

Expected: PASS，左右手张开同步均到官方张开基线，对掌轴的成功和失败路径均通过。

```powershell
git add src/l20_official/springvr_direct_retargeting.py tests/official/test_springvr_direct_retargeting.py
git commit -m "fix: retarget SpringVR thumb from open pose"
```

### Task 3: 运行时拇指确认动作与反馈

**Files:**
- Modify: `src/l20_official/springvr_frames.py`
- Modify: `src/l20_official/runtime.py`
- Test: `tests/official/test_springvr_runtime.py`

**Interfaces:**
- Produces: `SpringVrAction.CAPTURE_THUMB_OPPOSITION`。
- Extends: `SpringVrFeedback.thumb_alignment_status: str`、`thumb_alignment_message: str`。

- [ ] **Step 1: 写失败测试，动作必须 DISARM 并只在张开同步后采 30 个稳定终点帧**

```python
def test_thumb_confirmation_disarms_and_applies_after_open_zero():
    runtime = direct_runtime()
    runtime.springvr_direct_retargeter.apply_open_zero(open_frames)
    runtime.arbiter.arm(now=0.0)
    runtime._handle_springvr_action(SpringVrAction.CAPTURE_THUMB_OPPOSITION, now=0.01)
    assert not runtime.arbiter.armed
    runtime._capture_springvr_direct_frames(opposition_frames)
    assert runtime.springvr_direct_retargeter.thumb_alignment_source == "session_thumb_opposition"
```

再覆盖无张开参考、陈旧流、设备/坐标系变化和跨度不足，断言消息清晰且旧轴不变。

- [ ] **Step 2: 运行失败测试**

Run: `python -m pytest tests/official/test_springvr_runtime.py -q`

Expected: FAIL，动作枚举和反馈字段尚不存在。

- [ ] **Step 3: 实现动作状态机**

增加 `_springvr_thumb_samples`、`_springvr_thumb_capturing`、`_springvr_thumb_next_sample_at` 和消息字段。动作开始时 DISARM；每 1/30 s 采一个最新有效帧，达到 30 帧调用 `apply_thumb_opposition()`；连接重检、流陈旧、设备/坐标系变化时取消采样。反馈始终发布当前轴来源和最后结果。

- [ ] **Step 4: 验证并提交运行时动作**

Run: `python -m pytest tests/official/test_springvr_runtime.py -q`

Expected: PASS。

```powershell
git add src/l20_official/springvr_frames.py src/l20_official/runtime.py tests/official/test_springvr_runtime.py
git commit -m "feat: add session thumb opposition confirmation"
```

### Task 4: 常驻独立安全控制窗口

**Files:**
- Modify: `src/l20_official/dashboard.py`
- Test: `tests/official/test_dashboard_qt.py`

**Interfaces:**
- Produces: `springvr_arm_ready(input_mode: str, feedback: SpringVrFeedback | None) -> bool`。
- Produces: `SafetyControlWindow(queues: DashboardQueues, state: DashboardState)`，方法 `update_control_state(snapshot)`、`update_springvr(feedback)`。

- [ ] **Step 1: 写失败 Qt 测试，六个按钮发送精确事件且窗口默认置顶**

```python
def test_safety_window_publishes_all_events_and_is_topmost():
    panel = SafetyControlWindow(channel, DashboardState.initial("left", input_mode="springvr"))
    expected = ((panel.arm_button, SafetyEvent.ARM), (panel.hold_button, SafetyEvent.HOLD),
                (panel.resume_button, SafetyEvent.RESUME), (panel.disarm_button, SafetyEvent.DISARM),
                (panel.estop_button, SafetyEvent.ESTOP), (panel.reset_estop_button, SafetyEvent.RESET_ESTOP))
    for button, event in expected:
        button.click(); assert channel.events.get_nowait() is event
    assert panel.windowFlags() & QtCore.Qt.WindowStaysOnTopHint
```

- [ ] **Step 2: 写失败 Qt 测试，共享 ARM 准入、状态与跟踪误差**

```python
def test_main_and_safety_window_share_arm_gate_and_feedback():
    window.update_springvr(not_ready_feedback)
    assert not window.arm_button.isEnabled()
    assert not window.safety_window.arm_button.isEnabled()
    window.update_springvr(ready_feedback)
    assert window.arm_button.isEnabled() == window.safety_window.arm_button.isEnabled()
    assert "0.2500" in window.safety_window.tracking_error.text()
```

- [ ] **Step 3: 运行失败测试**

Run: `python -m pytest tests/official/test_dashboard_qt.py -q`

Expected: FAIL，`SafetyControlWindow` 尚不存在。

- [ ] **Step 4: 实现独立窗口和共享准入函数**

独立窗口含 ARM、HOLD、继续、DISARM、急停、复位急停，显示输入、手别、设备、FPS、帧龄、完整性、零位/拇指轴、看门狗以及 q16 最大绝对误差。`ControlStationWindow` 构造时创建并显示该窗口，主界面增加“显示安全控制窗”；独立窗关闭事件只 `hide()`，主窗关闭时设置真正关闭标志后再关闭。

- [ ] **Step 5: 验证隐藏/重开/主窗退出并提交**

Run: `python -m pytest tests/official/test_dashboard_qt.py -q`

Expected: PASS，独立窗关闭后可重开，主窗关闭后两个窗口均退出。

```powershell
git add src/l20_official/dashboard.py tests/official/test_dashboard_qt.py
git commit -m "feat: add independent teleoperation safety panel"
```

### Task 5: 整体回归、实机 UDP 自检和操作手册

**Files:**
- Modify: `docs/springvr-direct-retarget-usage.md`
- Modify: `docs/official-l20-teleop-usage.md`
- Modify: `docs/verification.md`

**Interfaces:**
- Consumes: Task 1–4 的 CLI、UI 与反馈字段。
- Produces: 一套从 Miiglove 一键检查、快速张开同步、可选拇指确认、ARM、独立安全窗、急停到故障恢复的中文操作步骤。

- [ ] **Step 1: 更新手册**

明确推荐顺序：戴好手套并启动接收器 → 启动 L20 SpringVR GUI → “启动并检查 Miiglove” → 观察 UDP/FPS/帧龄/48 四元数 → 保持完全张开并点“快速张开同步（约1秒）” → 可选将拇指移至小指根部、保持最终姿势并点“拇指对掌确认（约1秒）” → 在独立安全窗 ARM。写明 `HOLD`、`继续`、`DISARM`、急停/复位区别和 150 ms 看门狗恢复方式。

- [ ] **Step 2: 运行专项目标测试**

Run: `python -m pytest tests/official/test_timing.py tests/official/test_runtime.py tests/official/test_springvr_direct_retargeting.py tests/official/test_springvr_runtime.py tests/official/test_dashboard_qt.py tests/test_mujoco_backend.py -q`

Expected: PASS。

- [ ] **Step 3: 运行全量验证**

Run: `python -m pytest -q`

Expected: 全部 PASS。

Run: `python -m l20_official validate --hand both`

Expected: 左右手 URDF/MJCF、映射和仿真验证通过。

Run: `git diff --check`

Expected: 无输出，退出码 0。

- [ ] **Step 4: 在当前 Miiglove 状态做只读 UDP 自检**

Run: `python -m l20_official springvr-listen --host 0.0.0.0 --port 7652 --count 100`

Expected: 收到 100 个有效帧，48 个四元数、设备 ID、坐标系、FPS、丢帧和完整性字段有效；L20 不占用 USB。

- [ ] **Step 5: 启动最终 GUI 检查视觉与控制路径**

Run: `python -m l20_official gui --hand left --input springvr --springvr-sdk-root D:\yezq\Spring_SDK --springvr-retarget direct --viewer`

Expected: 主数据窗口和独立安全窗口同时显示；未 ARM 前模型不受手套驱动；张开同步后拇指目标为官方展开端；ARM 后最新有效 UDP 帧驱动仿真，急停始终可用。若现场没有佩戴者动作证据，只记录“软件链路已验证”，不声称拇指实动作方向验收完成。

- [ ] **Step 6: 记录验证结果并提交文档**

```powershell
git add docs/springvr-direct-retarget-usage.md docs/official-l20-teleop-usage.md docs/verification.md
git commit -m "docs: update fast SpringVR teleoperation guide"
```

