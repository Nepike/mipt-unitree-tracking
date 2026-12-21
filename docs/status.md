# Состояние работы

Обновлено 2026-12-18.

- **Сейчас.** Первый живой тест ROS 2 с поворотами ногами в обе стороны прошёл успешно. Интерфейс и
  запуск — в [README](../README.md), устройство, план тестов и список проверок на роботе — в
  [ros2-node.md](ros2-node.md). Автономный трекер v1 (`tracker/red_tracker.py`) не меняется, его описание —
  в [v1-tracker.md](v1-tracker.md).
- **Готово.**
  - Ядро логики без ROS и SDK (`ros2/loco_tracker/loco_tracker/core/`); с `Params.v1()` совпадает с v1.
  - Долгая работа, «только ноги» по умолчанию, `use_waist`, `BLOCKED` и уступка талии по чужому `arm_sdk`,
    `RUNAWAY`, пороги свежести под CV 5 Гц с задержкой 0.25 с, `search_enabled`, `turn_ready` в статусе.
    19 сценариев ядра в `sim/simulate.py` проходят на 12 шумах.
  - Процесс робота и процесс ходьбы: `tests/test_robot_worker.py` (7 проверок, поддельный SDK).
  - Пакеты `loco_tracker_msgs` и `loco_tracker` (нода, `red_target`, `check_target`, launch с `namespace`,
    YAML): собраны colcon в Humble, `tests/test_ros_node.py` (7 проверок ноды целиком).
- **Следующий шаг.** Проверить обработку обрывов камеры, добавить тесты детекторов и таймера.
  На G1 остаются проверка длительной работы, талии, поиска и интеграции с ArmControl и MainLogic.
