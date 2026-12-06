#!/usr/bin/env python3
"""Генерация библиотеки Gazebo-моделей макета ЛЭП.

Создаёт в 02_lep_models/models/:
    lep_tower/               — решётчатая опора 1.5 м (+ синяя табличка на лицевой стороне +X)
    lep_insulator_black/     — изолятор «исправен»
    lep_insulator_brown/     — изолятор «износ»
    lep_insulator_red/       — изолятор «дефект»
    lep_span/                — образец пролёта (4 провода, 3 м). Для реальных пролётов
                               генератор мира строит провода сам по положению опор
                               (см. lep_common.sdf.span_model_xml).

Запуск:  python3 02_lep_models/make_models.py
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from lep_common import MODELS_DIR, sdf  # noqa: E402
from lep_common import tower_spec as TS  # noqa: E402


def write(model: str, xml: str, description: str) -> None:
    d = MODELS_DIR / model
    d.mkdir(parents=True, exist_ok=True)
    (d / "model.sdf").write_text(xml, encoding="utf-8")
    (d / "model.config").write_text(sdf.model_config(model, description), encoding="utf-8")
    print(f"  {model:22s} -> {d / 'model.sdf'}")


def main() -> None:
    print("Генерация моделей ЛЭП:")
    tower = sdf.build_tower_link()
    write("lep_tower", sdf.tower_model_xml("lep_tower"),
          "Решётчатая опора ЛЭП: 4 наклонные стойки, связи, раскосы, 2 яруса траверс, синяя табличка на +X")
    print(f"    визуальных элементов в опоре: {tower.count}")
    for color in TS.COLOR_NAMES:
        write(f"lep_insulator_{color}", sdf.insulator_model_xml(color),
              f"Подвесной изолятор 0.15x0.10 м, цвет {color} (состояние: {TS.STATE_BY_COLOR[color]})")
    write("lep_span", sdf.span_model_xml("lep_span", sdf.default_span_wires(3.0)),
          "Образец пролёта: 4 провода длиной 3 м между позициями изоляторов 1-4")


if __name__ == "__main__":
    main()
