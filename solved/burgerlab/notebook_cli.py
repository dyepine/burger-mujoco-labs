"""Загрузка сохранённых решений из ноутбука для консольного запуска."""

import json
from functools import lru_cache
from pathlib import Path


@lru_cache(maxsize=8)
def _notebook_namespace(path, _modified):
    """Читать только определения, нужные для вызова сохранённого кода."""
    namespace = {}
    notebook = json.loads(path.read_text(encoding="utf-8"))
    for cell in notebook["cells"]:
        tags = cell["metadata"].get("tags", [])
        if cell["cell_type"] == "code" and {"exercise", "experiment-loop"}.intersection(tags):
            source = "".join(cell["source"])
            exec(compile(source, str(path), "exec"), namespace)
    return namespace


def notebook_function(module_file, name):
    module_path = Path(module_file).resolve()
    path = module_path.parents[1] / module_path.with_suffix(".ipynb").name
    # После сохранения ячейки следующий вызов загружает её новую версию.
    function = _notebook_namespace(path, path.stat().st_mtime_ns).get(name)
    if not callable(function):
        raise ValueError(f"{path.name}: сохраните ячейку с функцией {name}()")
    return function


def notebook_exercises(module_file, **overrides):
    """Вернуть запрошенные функции с учётом явно переданных реализаций."""
    return tuple(
        notebook_function(module_file, name) if function is None else function
        for name, function in overrides.items()
    )
