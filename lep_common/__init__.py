"""Общая библиотека проекта «ЛЭП-инспекция».

Единый источник правды для:
  * геометрии макета опоры/изолятора/пролёта (tower_spec),
  * генерации SDF-моделей (sdf),
  * параметров поля ArUco-маркеров (config, aruco_grid).

Модуль не зависит от ROS: его можно запускать и на хост-машине (Windows/Linux)
для генерации моделей и мира, и внутри симулятора.
"""

from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
GENERATED_DIR = REPO_ROOT / "generated"
MODELS_DIR = REPO_ROOT / "02_lep_models" / "models"
ARENA_CONFIG = REPO_ROOT / "config" / "arena.yaml"
