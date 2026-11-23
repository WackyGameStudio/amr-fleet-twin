"""Repository paths shared by the AMR Fleet Twin tools."""

from pathlib import Path

# python/src/amr_fleet_twin/paths.py -> repository root
REPO_ROOT = Path(__file__).resolve().parents[3]
LAYOUTS_DIR = REPO_ROOT / "layouts"
ROBOTS_DIR = REPO_ROOT / "robots"
DOCS_IMAGES_DIR = REPO_ROOT / "docs" / "images"
DATA_DIR = REPO_ROOT / "data"


def repo_relative(path: Path) -> str:
    """POSIX path relative to the repository root when possible (for metadata files)."""
    path = Path(path).resolve()
    try:
        return path.relative_to(REPO_ROOT).as_posix()
    except ValueError:
        return path.as_posix()
