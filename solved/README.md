# Версия с готовыми решениями

[К обзору практикума](../README.md) · [Студенческие задания](../student/README.md)

Здесь заполнены задания всех четырёх работ. Откройте нужный ноутбук,
чтобы увидеть расчёт по шагам и повторить опыт со своими параметрами.
Для быстрой проверки всех работ есть общий запуск из терминала.

## Работа в Jupyter

Откройте терминал в папке `solved`. Рекомендуется Python 3.12 x64,
поддерживаются версии 3.10–3.12. Если `.venv` уже создана,
начните со второй команды.

**Windows PowerShell**

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade "pip>=25.1"
.\.venv\Scripts\python.exe -m pip install --group notebooks
.\.venv\Scripts\python.exe -m ipykernel install --user --name burger-mujoco-labs-solved --display-name burger-solved
.\.venv\Scripts\python.exe -m jupyterlab
```

**Linux и macOS**

```sh
python3 -m venv .venv
.venv/bin/python -m pip install --upgrade 'pip>=25.1'
.venv/bin/python -m pip install --group notebooks
.venv/bin/python -m ipykernel install --user --name burger-mujoco-labs-solved --display-name burger-solved
.venv/bin/python -m jupyterlab
```

В JupyterLab выберите ядро **burger-solved**. В каждой работе можно
выполнить все ячейки сверху вниз с чистого ядра.

| Работа | Ноутбук | Методичка |
| --- | --- | --- |
| 1. Кинематика и одометрия | [ЛР1](lab01.ipynb) | [PDF](docs/lab01-odometry.pdf) |
| 2. Движение к точке | [ЛР2](lab02.ipynb) | [PDF](docs/lab02-goal-control.pdf) |
| 3. Поиск пути A* | [ЛР3](lab03.ipynb) | [PDF](docs/lab03-astar.pdf) |
| 4. Проезд по траектории | [ЛР4](lab04.ipynb) | [PDF](docs/lab04-trajectory.pdf) |

## Запуск из терминала

Для общего прогона из папки `solved` выполните
`.venv/bin/python -m burgerlab.run_all` на Linux и macOS или `.\run.bat`
в Windows. В терминале появятся метрики всех четырёх работ.

В [общей справке](../docs/SIMULATOR.md#запуск-из-терминала) описаны запуск
отдельной работы, установка для консоли и просмотр с `--view`.

### Ручной квадрат в лабе 1

В `lab01.ipynb` выберите `drive_mode = "square"` и выполните ячейки запуска
и графиков. На macOS и при работе из терминала используйте
[команды для ручного квадрата](../docs/SIMULATOR.md#ручной-квадрат-в-лабе-1).

## Источники и материалы

[Референсы](REFERENCES.md) содержат программы университетских практикумов
и ссылки на материалы отдельных работ. Исходники методичек лежат рядом с PDF
в [`docs/`](docs/). Для пересборки выбранного файла запустите XeLaTeX дважды
из этой папки.
