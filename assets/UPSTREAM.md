# Upstream provenance

The L20 URDF and STL assets in this directory were copied without geometric
modification from:

- Repository: https://github.com/linker-bot/linkerhand-sim
- Commit: `539f03b2a96bd1456db0b5ff2abeee14326207d2`
- Source directories: `linker_hand_isaac_gym_urdf/l20/left` and
  `linker_hand_isaac_gym_urdf/l20/right`
- Retrieved: 2026-07-11

The upstream license is preserved at `LICENSES/linkerhand-sim-LICENSE`.

The paired MuJoCo MJCF files were copied without modification from the same
repository and commit:

- Left source: `linker_hand_mujoco_ros2/linker_hand_mujoco_ros2/urdf/L20/linker_hand_l20_left/linker_hand_l20_left.xml`
- Right source: `linker_hand_mujoco_ros2/linker_hand_mujoco_ros2/urdf/L20/linker_hand_l20_right/linker_hand_l20_right.xml`
- Left SHA256: `2b162f6d90ce92beda1773a5b177e0f59af6676d6834cb1cc282de9761707037`
- Right SHA256: `96d783d833d529b512e1dcffac1e3259dcf9f65974f25a5eb3cd2e8199f5f653`

The upstream MJCF refers to STL files by basename. The packaged loader supplies
the already-vendored `meshes/` files through MuJoCo's in-memory asset map so the
official XML remains byte-for-byte unchanged and the meshes are not duplicated.

Official command presets are sourced separately from:

- Repository: https://github.com/linker-bot/linkerhand-ros2-sdk
- Commit: `5f4f36c660843f7fc26990348d49b402ed9fac48`
- Source file: `gui_control/gui_control/config/constants.py`
