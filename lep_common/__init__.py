"""Общие модули проекта."""

from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
GENERATED_DIR = REPO_ROOT / "generated"
MODELS_DIR = REPO_ROOT / "02_lep_models" / "models"
ARENA_CONFIG = REPO_ROOT / "config" / "arena.yaml"
