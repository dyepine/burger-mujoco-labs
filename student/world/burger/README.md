# TurtleBot3 Burger

Модель, базовая сцена, полигональные сетки и лицензия взяты без изменений из
[ROBOTIS-GIT/robotis_mujoco_menagerie](https://github.com/ROBOTIS-GIT/robotis_mujoco_menagerie/tree/d8344c0dbe7a00208d0301111523dde65efc174a/robotis_tb3),
коммит `d8344c0dbe7a00208d0301111523dde65efc174a`. Текст лицензии Apache-2.0 приведён в файле [LICENSE](LICENSE).
Склад добавляется к базовой сцене в `burgerlab/sim.py` из карты `world/warehouse.txt`.

При загрузке учебный стенд повышает коэффициент скоростного привода до 1,0,
задаёт эллиптический конус трения и коэффициент скольжения шин 5,0. При исходных
настройках робот слабо реагировал на команды малой скорости, а в учебных
заездах наблюдалось заметное проскальзывание колёс. Столкновения корпуса
рассчитываются по прямоугольному параллелепипеду из [URDF ROBOTIS](https://github.com/ROBOTIS-GIT/turtlebot3/blob/main/turtlebot3_description/urdf/turtlebot3_burger.urdf).
Эти параметры подобраны для учебного стенда. Характеристики реального
TurtleBot3 требуют отдельной идентификации.
