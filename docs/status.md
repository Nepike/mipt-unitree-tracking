# Состояние работы

Обновлено 2026-12-17.

- **Сейчас.** ROS 2-нода LocoTracker написана и проверена без робота (этапы 0–4 и документация). Интерфейс и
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
- **Следующий шаг.** Этап 5, на роботе: пройти список
  [Проверить на роботе](ros2-node.md#проверить-на-роботе-до-живых-тестов), затем shadow → только ноги →
  с талией → вместе с ArmControl и MainLogic. Результаты — в test-log.md, потом обновить README,
  how-it-works и robot-notes.
