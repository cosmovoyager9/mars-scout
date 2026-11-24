"""Load experiment settings from YAML files."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml


def load_config(path: str | Path, patch: str | None = None) -> dict[str, Any]:
    """Read the settings and merge in one terrain patch's own values (default: the file's `patch`)."""
    with open(path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    cfg["patch"] = patch or cfg["patch"]
    for section, values in cfg.pop("patches")[cfg["patch"]].items():
        cfg[section].update(values)
    return cfg


def override(cfg: dict[str, Any], changes: dict[str, Any]) -> None:
    """Change settings in place: a section's values are merged, anything else is replaced."""
    for key, value in changes.items():
        if isinstance(value, dict):
            cfg[key].update(value)
        else:
            cfg[key] = value
