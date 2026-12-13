"""Use load_manifest("config/fixture.json") from the copied platform root."""
from pathlib import Path

from .models import Config

ROOT = Path(__file__).resolve().parents[1]


class ConfigError(ValueError):
    """Invalid, unsupported or incomplete input."""


def load_manifest(manifest, *, root=ROOT) -> Config:
    """Load a root-relative manifest and return an immutable SI snapshot."""
    from ._validation import load
    return load(manifest, Path(root).resolve())
