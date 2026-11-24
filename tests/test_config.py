from pathlib import Path

from marsscout.config import load_config, override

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


def test_override_merges_sections_and_replaces_plain_values() -> None:
    cfg = {"seed": 42, "prior": {"source": "ctx", "block_m": 20.0}}
    override(cfg, {"seed": 0, "prior": {"source": "simulated"}})
    assert cfg == {"seed": 0, "prior": {"source": "simulated", "block_m": 20.0}}
