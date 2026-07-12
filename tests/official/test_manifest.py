from __future__ import annotations

import pytest

from l20_official.manifest import OfficialManifest


def test_manifest_pins_current_official_commits() -> None:
    manifest = OfficialManifest.load()
    assert manifest.sdk_commit == "5f4f36c660843f7fc26990348d49b402ed9fac48"
    assert manifest.sim_commit == "539f03b2a96bd1456db0b5ff2abeee14326207d2"


@pytest.mark.parametrize("hand", ["left", "right"])
def test_manifest_validates_official_assets_and_reports_thumb_conflict(hand: str) -> None:
    report = OfficialManifest.load().validate(hand)
    assert report.ok
    assert report.revolute_count == 21
    assert report.mimic_count == 5
    assert report.mesh_count == 27
    assert report.mapping_profile == "sdk_urdf"
    assert report.upstream_conflicts == ("thumb slots 5/10 differ in legacy_sim",)


def test_manifest_rejects_unknown_hand() -> None:
    with pytest.raises(ValueError, match="left or right"):
        OfficialManifest.load().validate("center")
