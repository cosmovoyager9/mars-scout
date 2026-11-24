from pathlib import Path

from marsscout.config import load_config

REPO = Path(__file__).resolve().parents[1]


def test_default_config_has_every_section() -> None:
    cfg = load_config(REPO / "configs" / "default.yaml")
    assert {"seed", "terrain", "traversability", "prior", "mission", "helicopter"} <= cfg.keys()


def test_patch_settings_are_merged_in() -> None:
    landing = load_config(REPO / "configs" / "default.yaml")
    rough = load_config(REPO / "configs" / "default.yaml", patch="rough")
    assert landing["patch"] == "landing" and "landing" in landing["terrain"]["dem_file"]
    assert "rough" in rough["terrain"]["dem_file"]
    assert rough["prior"]["correlated_sigma_m"] != landing["prior"]["correlated_sigma_m"]
    assert rough["prior"]["block_m"] == landing["prior"]["block_m"]
