# TurtleBot3 Burger

Модель, базовая сцена, меши и лицензия скопированы без правок из
[ROBOTIS-GIT/robotis_mujoco_menagerie](https://github.com/ROBOTIS-GIT/robotis_mujoco_menagerie/tree/d8344c0dbe7a00208d0301111523dde65efc174a/robotis_tb3),
коммит `d8344c0dbe7a00208d0301111523dde65efc174a`. Лицензия Apache-2.0 лежит рядом.
Склад добавляется к базовой сцене в `burgerlab/sim.py` из карты `world/warehouse.txt`.

При загрузке учебный стенд повышает коэффициент скоростного привода до 1,0,
задаёт эллиптический конус трения и коэффициент скольжения шин 5,0. Штатная
сцена плохо двигалась на малых командах и существенно проскальзывала
в условиях учебного прогона. Для корпуса используется коллизионная коробка
из [URDF ROBOTIS](https://github.com/ROBOTIS-GIT/turtlebot3/blob/main/turtlebot3_description/urdf/turtlebot3_burger.urdf).
Эти параметры подобраны для учебного стенда. Характеристики реального
TurtleBot3 требуют отдельной идентификации.
