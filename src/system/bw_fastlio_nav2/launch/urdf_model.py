"""Resolve a short URDF model name against installed description packages."""
from __future__ import annotations

from pathlib import Path

_DEFAULT_NAMES = {
    "pro": ("pro_2_0_fast.urdf",),
    "std": ("std_v1.urdf", "std_auto.urdf"),
    "std_chassis": ("std_v6_nav.urdf", "std_v6.urdf"),
}


def resolve_urdf_model(model: str, urdf_dirs) -> Path:
    key = str(model).strip().lower()
    if not key:
        raise ValueError("urdf_model must not be empty")
    dirs = [Path(directory) for directory in urdf_dirs]
    for name in _DEFAULT_NAMES.get(key, (f"{key}.urdf",)):
        for directory in dirs:
            candidate = directory / name
            if candidate.is_file():
                return candidate
    available = sorted({
        path.stem for directory in dirs if directory.is_dir()
        for path in directory.glob("*.urdf")})
    raise ValueError(
        f"unknown urdf_model {model!r}; available: "
        f"{', '.join(available) or '(none)'}")
