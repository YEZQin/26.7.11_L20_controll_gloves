"""Generate the repository's deterministic official-preset sample CSV."""

from l20_sim.paths import data_root
from l20_sim.sources import PresetSource, write_csv
from l20_sim.trajectory import generate_trajectory


def main() -> None:
    presets = PresetSource()
    poses = [(name, presets.get(name)) for name in ("张开", "握拳", "张开")]
    samples = generate_trajectory(
        poses, transition_seconds=2.0, hz=100, source="official-sdk-sample"
    )
    path = data_root() / "sample_open_fist.csv"
    write_csv(path, samples)
    print(f"wrote {len(samples)} samples to {path}")


if __name__ == "__main__":
    main()
