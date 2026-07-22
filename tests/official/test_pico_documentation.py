from __future__ import annotations

import hashlib
from pathlib import Path

import pytest

from l20_official.pico_protocol import PICO_PACKET_SIZE, decode_pico_packet, encode_pico_packet
from l20_official.pico_retargeting import PicoHandRetargeter

from .pico_packets import anatomical_hand


ROOT = Path(__file__).resolve().parents[2]
GOLDEN_PACKET = ROOT / "data" / "pico_hand_sample.bin"
GUIDE = ROOT / "docs" / "pico4-ultra-hand-teleop-usage.md"
README = ROOT / "README.md"
VERIFICATION = ROOT / "docs" / "verification.md"
GOLDEN_SHA256 = "5a5d2c6c64a9dfb9763b1ebd475445174dfdf3efced066312399c480685cf40f"


def _golden_frame():
    return anatomical_hand(
        "right",
        sequence=42,
        source_time_us=1_725_000,
        received_at=12.5,
        curls={"thumb": 0.45, "index": 0.80, "middle": 0.35, "ring": 0.60, "little": 0.20},
        spread={"index": 0.18, "middle": 0.06, "ring": -0.08, "little": -0.20},
        thumb_opposition=0.40,
        thumb_mcp_flexion=0.15,
        thumb_ip_flexion=0.10,
    )


def test_golden_packet_is_a_tested_encoder_output_that_decodes_and_maps() -> None:
    payload = GOLDEN_PACKET.read_bytes()
    expected = encode_pico_packet(_golden_frame())

    assert len(payload) == PICO_PACKET_SIZE == 340
    assert hashlib.sha256(payload).hexdigest() == GOLDEN_SHA256
    assert payload == expected

    decoded = decode_pico_packet(payload, received_at=99.0, source=("127.0.0.1", 15030))
    assert (decoded.sequence, decoded.hand, decoded.tracked, decoded.joint_mask) == (
        42,
        "right",
        True,
        (1 << 26) - 1,
    )
    result = PicoHandRetargeter("right").map(decoded)
    assert result.command.values == pytest.approx(
        (
            93.79310344827577, 118.39285714285715, 200.35714285714286,
            154.82142857142858, 227.67857142857142, 255.0,
            78.65384615384616, 109.8076923076923, 160.38461538461542,
            161.5384615384615, 171.5, 255.0, 255.0, 255.0, 255.0,
            156.16279069767452, 77.9166666666667, 184.16666666666663,
            125.1388888888889, 219.5833333333334,
        )
    )
    assert result.command.values[11:15] == (255.0,) * 4


def test_pico_guide_records_the_required_safe_operation_contract() -> None:
    guide = GUIDE.read_text(encoding="utf-8")

    required = (
        ".\\.venv\\Scripts\\python.exe -m l20_official pico-listen --host 0.0.0.0 --port 15030 --hand right --count 100 --timeout 5",
        ".\\.venv\\Scripts\\python.exe -m l20_official gui --hand right --input pico --pico-host 0.0.0.0 --pico-port 15030 --viewer --dashboard --real-time --frames 0",
        "PICO OS 5.13.0+",
        "Hands Only",
        "60 Hz",
        "同一局域网",
        "Windows 防火墙",
        "--no-pico-auto-arm",
        "150 ms",
        "HOLD",
        "hardware_output=false",
        "SIMULATION ONLY / HARDWARE OUTPUT DISABLED",
        GOLDEN_SHA256,
        "APK",
        "实机",
    )
    for text in required:
        assert text in guide

    assert "22 个必需关节" in guide
    assert "6/11/16/21" in guide
    assert "26 关节掩码完整" not in guide
    assert "L20 PICO/Build Android Development" in guide
    assert guide.count("pico_unity_bridge\\Builds\\L20PicoBridge-development.apk") >= 2
    assert "pico_unity_bridge\\Builds\\L20PicoBridge.apk" not in guide


def test_readme_and_verification_make_pico_a_peer_exclusive_mode() -> None:
    readme = README.read_text(encoding="utf-8")
    verification = VERIFICATION.read_text(encoding="utf-8")

    assert "--input pico" in readme
    assert "PICO 4 Ultra" in readme
    assert "docs/pico4-ultra-hand-teleop-usage.md" in readme
    assert "互斥" in readme
    assert "PICO 4 Ultra" in verification
    assert "pico_hand_sample.bin" in verification
    assert GOLDEN_SHA256 in verification
    assert "2026-07-22" in verification
    assert "PICO 能够比较完美地控制 L20 仿真模型" in verification


def test_readme_has_copy_paste_quickstart_for_all_three_live_inputs() -> None:
    readme = README.read_text(encoding="utf-8")

    required = (
        "git clone https://github.com/YEZQin/26.7.11_L20_controll_gloves.git",
        "--input springvr --springvr-retarget direct --viewer --dashboard --real-time --frames 0",
        "--input camera --camera 0 --viewer --dashboard --real-time --frames 0",
        "adb shell monkey -p com.yezqin.l20picobridge 1",
        "--input pico --pico-host 0.0.0.0 --pico-port 15030 --viewer --dashboard --real-time --frames 0",
        "头显端保持桥接应用打开并在前台运行",
    )
    for text in required:
        assert text in readme

    assert "一次只运行一个 `--input` 实时控制命令" in readme
    assert "三种输入均已位于 `main`" in readme
    assert "git clone --branch codex/pico4-ultra-hand-tracking" not in readme


def test_pico_guide_records_completed_operator_acceptance() -> None:
    guide = GUIDE.read_text(encoding="utf-8")

    assert "2026-07-22 操作者实机验收" in guide
    assert "PICO 能够比较完美地控制 L20 仿真模型" in guide
    assert "不代表实体 L20 硬件输出已经启用或通过验收" in guide
