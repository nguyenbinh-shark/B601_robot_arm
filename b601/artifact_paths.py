"""Locate historical benchmark inputs while preferring current runs."""

from .model import ROOT


def evidence_path(path):
    archived = ROOT / "archive" / path.relative_to(ROOT)
    return archived if not path.is_file() and archived.is_file() else path
