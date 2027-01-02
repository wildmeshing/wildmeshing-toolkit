"""Locate the native adapters built alongside the toolkit."""

import os
from pathlib import Path


def executable(name: str) -> Path:
    root = Path(__file__).resolve().parents[2]
    build_dir = Path(os.environ.get("WMTK_BUILD_DIR", root / "build")).resolve()
    path = build_dir / "scripts" / "rod_on_curved_surface" / "bin" / name
    if os.name == "nt":
        path = path.with_suffix(".exe")
    if not path.is_file():
        raise FileNotFoundError(
            f"Missing {path}. Configure with -DWMTK_BUILD_CURVED_ROD=ON and run "
            f"cmake --build {build_dir} --target wmtk_curved_rod_helpers"
        )
    return path
