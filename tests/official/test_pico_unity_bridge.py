import json
from pathlib import Path
import re


ROOT = Path(__file__).resolve().parents[2]
PROJECT = ROOT / "pico_unity_bridge"
PICO_SHA = "3aa3e62bff41df618529eeb60ff02c29a515dafe"


def read_project_file(relative_path: str) -> str:
    return (PROJECT / relative_path).read_text(encoding="utf-8")


def assert_contains(source: str, pattern: str) -> None:
    assert re.search(pattern, source, flags=re.MULTILINE | re.DOTALL), pattern


def test_manifest_pins_official_pico_openxr_and_unity_xr_packages() -> None:
    manifest = json.loads(read_project_file("Packages/manifest.json"))
    dependencies = manifest["dependencies"]

    assert dependencies["com.unity.xr.openxr.picoxr"] == (
        "https://github.com/Pico-Developer/PICO-Unity-OpenXR-SDK.git#" + PICO_SHA
    )
    assert dependencies["com.unity.xr.hands"] == "1.4.0"
    assert dependencies["com.unity.xr.management"] == "4.4.0"
    assert not any(path.name.startswith("PICO-Unity-OpenXR-SDK") for path in PROJECT.rglob("*"))


def test_minimal_project_declares_openxr_module_and_explicit_assemblies() -> None:
    manifest = json.loads(read_project_file("Packages/manifest.json"))
    runtime = json.loads(read_project_file("Assets/L20Pico/L20Pico.asmdef"))
    editor = json.loads(read_project_file("Assets/L20Pico/Editor/L20Pico.Editor.asmdef"))
    tests = json.loads(read_project_file("Assets/L20Pico/Tests/L20Pico.Tests.asmdef"))

    official_builtin_modules = {
        "com.unity.modules.ai",
        "com.unity.modules.androidjni",
        "com.unity.modules.animation",
        "com.unity.modules.assetbundle",
        "com.unity.modules.audio",
        "com.unity.modules.cloth",
        "com.unity.modules.director",
        "com.unity.modules.imageconversion",
        "com.unity.modules.imgui",
        "com.unity.modules.jsonserialize",
        "com.unity.modules.particlesystem",
        "com.unity.modules.physics",
        "com.unity.modules.physics2d",
        "com.unity.modules.screencapture",
        "com.unity.modules.subsystems",
        "com.unity.modules.terrain",
        "com.unity.modules.terrainphysics",
        "com.unity.modules.tilemap",
        "com.unity.modules.ui",
        "com.unity.modules.uielements",
        "com.unity.modules.umbra",
        "com.unity.modules.unityanalytics",
        "com.unity.modules.unitywebrequest",
        "com.unity.modules.unitywebrequestassetbundle",
        "com.unity.modules.unitywebrequestaudio",
        "com.unity.modules.unitywebrequesttexture",
        "com.unity.modules.unitywebrequestwww",
        "com.unity.modules.vehicles",
        "com.unity.modules.video",
        "com.unity.modules.vr",
        "com.unity.modules.wind",
        "com.unity.modules.xr",
    }
    assert official_builtin_modules <= manifest["dependencies"].keys()
    assert all(manifest["dependencies"][name] == "1.0.0" for name in official_builtin_modules)
    assert manifest["dependencies"]["com.unity.ugui"] == "1.0.0"
    assert runtime["name"] == "L20Pico"
    assert "Unity.XR.Hands" in runtime["references"]
    assert editor["includePlatforms"] == ["Editor"]
    assert "L20Pico" in editor["references"]
    assert tests["references"] == ["L20Pico"]


def test_project_targets_unity_2022_3() -> None:
    version = read_project_file("ProjectSettings/ProjectVersion.txt")

    assert_contains(version, r"^m_EditorVersion: 2022\.3\.\d+f\d+c?\d*$")


def test_packet_encoder_declares_the_exact_python_compatible_layout() -> None:
    source = read_project_file("Assets/L20Pico/PicoHandPacket.cs")

    assert_contains(source, r"PacketSize\s*=\s*340")
    assert_contains(source, r"JointCount\s*=\s*26")
    assert_contains(source, r"Version\s*=\s*1")
    assert "(byte)'L', (byte)'2', (byte)'0', (byte)'P', (byte)'I', (byte)'C', (byte)'O', 0" in source
    assert_contains(source, r"MemoryStream\s*\(\s*PacketSize\s*\)")
    assert_contains(source, r"new\s+BinaryWriter\s*\(")
    assert "XRHandJointID.Wrist" in source
    assert "XRHandJointID.LittleTip" in source
    assert_contains(source, r"for\s*\([^)]*jointIndex[^)]*JointCount[^)]*\)")
    assert_contains(source, r"TryGetPose\s*\(")
    assert_contains(source, r"jointMask\s*\|=\s*1u\s*<<\s*jointIndex")
    assert_contains(source, r"Vector3\.zero")
    assert_contains(source, r"writer\.Write\s*\(\s*jointMask\s*\)")


def test_udp_bridge_is_nonblocking_discovers_and_streams_both_dynamic_hands() -> None:
    source = read_project_file("Assets/L20Pico/PicoHandUdpBridge.cs")

    assert '"L20_DISCOVER_V1"' in source
    assert '"L20_READY_V1"' in source
    assert_contains(source, r"EnableBroadcast\s*=\s*true")
    assert_contains(source, r"Blocking\s*=\s*false")
    assert "XRHandSubsystem.UpdateType.Dynamic" in source
    assert_contains(source, r"updatedHands\s*\+=")
    assert_contains(source, r"updatedHands\s*-=")
    assert_contains(source, r"leftHand")
    assert_contains(source, r"rightHand")
    assert_contains(source, r"uint\s+_leftSequence")
    assert_contains(source, r"uint\s+_rightSequence")
    assert "Thread.Sleep" not in source
    assert ".ReceiveAsync(" not in source


def test_udp_bridge_transmits_tracking_loss_frames() -> None:
    source = read_project_file("Assets/L20Pico/PicoHandUdpBridge.cs")

    assert_contains(source, r"SendHand\(subsystem\.leftHand,\s*0,")
    assert_contains(source, r"SendHand\(subsystem\.rightHand,\s*1,")
    assert "&& subsystem.leftHand.isTracked" not in source
    assert "&& subsystem.rightHand.isTracked" not in source
    assert_contains(
        source,
        r"leftJointsUpdated\s*=\s*\(updateSuccessFlags\s*&\s*XRHandSubsystem\.UpdateSuccessFlags\.LeftHandJoints\)\s*!=\s*0",
    )
    assert_contains(
        source,
        r"rightJointsUpdated\s*=\s*\(updateSuccessFlags\s*&\s*XRHandSubsystem\.UpdateSuccessFlags\.RightHandJoints\)\s*!=\s*0",
    )
    assert_contains(source, r"SendHand\([^;]*leftJointsUpdated\s*\)")
    assert_contains(source, r"SendHand\([^;]*rightJointsUpdated\s*\)")
    assert_contains(source, r"jointsUpdated\s*&&\s*hand\.isTracked")
    assert_contains(source, r"PicoHandPacket\.Encode\([^;]*false[^;]*0[^;]*EmptyJointPositions")


def test_udp_bridge_caps_receive_work_per_frame() -> None:
    source = read_project_file("Assets/L20Pico/PicoHandUdpBridge.cs")

    assert_contains(source, r"MaxReadyDatagramsPerFrame\s*=\s*\d+")
    assert_contains(
        source,
        r"for\s*\([^;]*;[^;]*<\s*MaxReadyDatagramsPerFrame;[^)]*\).*?_udp\.Available\s*<=\s*0",
    )


def test_bridge_closes_socket_and_unsubscribes_on_pause_disable_and_quit() -> None:
    source = read_project_file("Assets/L20Pico/PicoHandUdpBridge.cs")

    assert_contains(source, r"OnApplicationPause\s*\(\s*bool\s+pauseStatus\s*\).*?StopBridge\s*\(")
    assert_contains(source, r"OnDisable\s*\(\s*\).*?StopBridge\s*\(")
    assert_contains(source, r"OnApplicationQuit\s*\(\s*\).*?StopBridge\s*\(")
    assert_contains(source, r"StopBridge\s*\(\s*\).*?Unsubscribe.*?(_udp|udp).*?\.Close\s*\(")
    assert_contains(source, r"(_udp|udp).*?\.Dispose\s*\(")


def test_bootstrap_and_editor_configuration_cover_headset_runtime_and_build() -> None:
    bootstrap = read_project_file("Assets/L20Pico/PicoBridgeBootstrap.cs")
    configurator = read_project_file("Assets/L20Pico/Editor/PicoProjectConfigurator.cs")
    manifest = json.loads(read_project_file("Packages/manifest.json"))
    runtime_assembly = json.loads(read_project_file("Assets/L20Pico/L20Pico.asmdef"))

    assert "RuntimeInitializeOnLoadMethod" in bootstrap
    assert "RuntimeInitializeLoadType.BeforeSceneLoad" in bootstrap
    assert "PicoHandUdpBridge" in bootstrap
    assert "Camera.main" in bootstrap
    assert "TextMesh" in bootstrap
    assert "UnityEngine.SpatialTracking" in bootstrap
    assert_contains(bootstrap, r"AddComponent<TrackedPoseDriver>")
    assert_contains(bootstrap, r"SetPoseSource\(\s*TrackedPoseDriver\.DeviceType\.GenericXRDevice")
    assert "UnityEngine.SpatialTracking" in runtime_assembly["references"]
    assert manifest["dependencies"]["com.unity.xr.legacyinputhelpers"] == "2.1.12"

    assert 'MenuItem("L20 PICO/Configure Android Project")' in configurator
    assert "using Unity.XR.OpenXR.Features.PICOSupport;" in configurator
    assert "using UnityEngine.XR.OpenXR.Features.PICOSupport;" not in configurator
    assert '"com.yezqin.l20picobridge"' in configurator
    assert "BuildTarget.Android" in configurator
    assert "forceInternetPermission = true" in configurator
    assert "OpenXRLoader" in configurator
    assert_contains(
        configurator,
        r"IsLoaderAssigned\s*\(\s*typeof\(OpenXRLoader\)\.FullName\s*,\s*BuildTargetGroup\.Android\s*\)",
    )
    assert "PICOFeature" in configurator
    assert "HandTracking" in configurator
    assert "HandTrackingSupport.HandsOnly" in configurator
    assert "isHandTracking = true" in configurator
    assert "highFrequencyHand = true" in configurator
    assert "BuildOptions.Development" in configurator
    assert_contains(
        configurator,
        r"string\.IsNullOrEmpty\(activeScene\.path\).*?activeScene\.rootCount\s*==\s*0.*?sceneToSave\s*=\s*activeScene",
    )


def test_editor_configuration_satisfies_openxr_and_pico_build_validation() -> None:
    configurator = read_project_file("Assets/L20Pico/Editor/PicoProjectConfigurator.cs")
    editor_assembly = json.loads(
        read_project_file("Assets/L20Pico/Editor/L20Pico.Editor.asmdef")
    )

    assert "PlayerSettings.colorSpace = ColorSpace.Linear" in configurator
    assert_contains(configurator, r'FindProperty\(\s*"activeInputHandler"\s*\)')
    assert_contains(configurator, r"activeInputHandler\.intValue\s*=\s*1")
    assert "L20InternetPermissionBuildHook" in configurator
    assert "OpenXRFeatureBuildHooks" in configurator
    assert "OnPostGenerateGradleAndroidProjectExt" in configurator
    assert 'Path.Combine(path, "src", "main", "AndroidManifest.xml")' in configurator
    assert 'android.permission.INTERNET' in configurator
    assert "PICO4UltraControllerProfile" in configurator
    assert_contains(configurator, r"EnableFeature<PICO4UltraControllerProfile>")
    assert "PXR_PlatformSetting.Instance" in configurator
    assert_contains(configurator, r'platformSettings\.appID\s*=\s*"\s"')
    assert "Unity.XR.OpenXRPico" in editor_assembly["references"]
    assert "PICO.Platform" in editor_assembly["references"]


def test_unity_edit_mode_tests_pin_packet_header_and_offsets() -> None:
    source = read_project_file("Assets/L20Pico/Tests/PicoHandPacketTests.cs")

    assert_contains(source, r"Assert\.That\([^;]*Length[^;]*340")
    assert '"L20PICO\\0"' in source
    for offset in (8, 9, 10, 12, 16, 24, 28):
        assert str(offset) in source
