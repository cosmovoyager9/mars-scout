from pathlib import Path

from marsscout.config import load_config

REPO = Path(__file__).resolve().parents[1]


def test_default_config_has_every_section() -> None:
    cfg = load_config(REPO / "configs" / "default.yaml")
    assert {"seed", "terrain", "traversability", "prior", "mission"} <= cfg.keys()
