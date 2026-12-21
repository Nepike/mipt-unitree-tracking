# LocoTracker: поворот Unitree G1 к цели (ROS 2)

LocoTracker — ROS 2-нода, которая поворачивает робота к точке из топика `cv/rector_pos`. По умолчанию
поворачивается только ногами, на месте; по запросу подключает и талию. Включается и выключается сервисом,
после запуска выключена. Публикует статус («смотрит ли робот на цель») и ошибки.

**LocoTracker — единственная нода, которая отправляет роботу команды ходьбы** (`LocoClient`).

**Содержание:** [Быстрый старт](#быстрый-старт) · [Интерфейс](#интерфейс) ·
[Правила для всех нод](#правила-для-всех-нод) · [Для CV](#для-cv) · [Для MainLogic](#для-mainlogic) ·
[Режимы](#режимы) · [Безопасность](#безопасность) · [Параметры](#параметры) ·
[Проверка без робота](#проверка-без-робота) · [Устройство](#устройство) · [Структура](#структура-репозитория)

## Быстрый старт

### Что нужно

- Unitree G1 (29 DoF), PC2 с Ubuntu 22.04 и ROS 2 Humble.
- [`unitree_sdk2_python`](https://github.com/unitreerobotics/unitree_sdk2_python) в том же `python3`, что и
  `rclpy` (на нашем G1 это `/usr/bin/python3`). Если SDK стоит в другом Python, укажите его параметром
  `python`.
- Робот в режиме ходьбы с пульта (FSM `801`). В другом режиме нода откажется включаться.

### Сборка

Пакеты лежат в папке [ros2/](ros2): `loco_tracker` (нода) и `loco_tracker_msgs` (сообщение `LocoStatus`).
Соберите их в своём workspace:

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
ln -s ~/mipt-unitree-tracking/ros2 loco_tracker          # или скопировать папку ros2/
cd ~/ros2_ws && colcon build --packages-up-to loco_tracker
source install/setup.bash
```

Ноде, которая читает статус (например, MainLogic), нужен собранный `loco_tracker_msgs`.

### Запуск

```bash
# 1. Сначала без движения: всё считает и публикует статус, но роботу ничего не отправляет
ros2 launch loco_tracker loco_tracker.launch.py shadow:=true

# 2. По-настоящему: только ноги, цель из cv/rector_pos
ros2 launch loco_tracker loco_tracker.launch.py

# В пространстве имён, как у остальных нод на стенде
ros2 launch loco_tracker loco_tracker.launch.py namespace:=/keks_test
```

Включить, посмотреть, выключить (из другого терминала):

```bash
ros2 service call /loco/enable std_srvs/srv/SetBool "{data: true}"
ros2 topic echo /loco/status
ros2 topic echo /loco/error
ros2 service call /loco/enable std_srvs/srv/SetBool "{data: false}"
```

Остановить ноду — Ctrl+C. Робот при этом останавливается сам: ноги стоп, талия в центр, `arm_sdk`
отпускается. **Любая кнопка пульта** — аварийная остановка слежения.

Аргументы launch:

| Аргумент | По умолчанию | Смысл |
|---|---|---|
| `namespace` | пусто | пространство имён ноды; относительные имена топиков разрешаются в нём |
| `target_topic` | `cv/rector_pos` | откуда брать точку цели |
| `shadow` | из YAML (`false`) | `true` — ничего не отправлять роботу |
| `use_waist` | из YAML (`false`) | `true` — талия разрешена сразу после запуска |
| `network_interface` | из YAML (`eth0`) | сеть робота для `unitree_sdk2py` |
| `python` | из YAML (пусто) | интерпретатор с `unitree_sdk2py` для процесса робота |
| `params_file` | `config/loco_tracker.yaml` | файл параметров |
| `red_target` | `false` | `true` — запустить и тестовый детектор цвета |
| `green` | `false` | при `red_target:=true` выбирает зелёную канистру вместо красной толстовки |
| `fourcc` | `YUYV` | формат камеры, например `MJPG` |
| `device` | `auto` | камера для `red_target`: `auto`, `/dev/videoN` или видеофайл |

### Проверка с цветовой целью

Для теста без внешней CV-ноды выберите один из вариантов. Оба запускают трекер в `shadow`.

```bash
# Красная толстовка
ros2 launch loco_tracker loco_tracker.launch.py shadow:=true red_target:=true namespace:=/lab_test

# Зелёная канистра
ros2 launch loco_tracker loco_tracker.launch.py shadow:=true red_target:=true green:=true fourcc:=MJPG namespace:=/lab_test
```

При прямом запуске через `ros2 run` укажите переназначение топика явно.
Пример для 15-секундной проверки после включения сервиса в режиме без движения

```bash
ros2 run loco_tracker loco_tracker --ros-args -r __ns:=/lab_test \
  -r loco/target:=cv/rector_pos -p shadow:=true -p duration:=15.0 \
  -p search_enabled:=false -p use_waist:=false -p body_limit_deg:=15.0 \
  -p vyaw_max:=0.25 -p vyaw_min:=0.20 -p leg_cmd_duration:=0.3 -p leg_refresh_s:=0.12
```

Проверьте, что в статусе при видимой цели появляется `target_visible: true`.
Таймер `duration` отсчитывает секунды с начала слежения и выключает его даже
при отсутствии цели. Значение по умолчанию `-1` отключает таймер.

## Интерфейс

Все имена относительные. Без пространства имён это `/cv/rector_pos`, `/loco/enable` и так далее.

| Имя | Тип | Направление |
|---|---|---|
| `cv/rector_pos` | `geometry_msgs/msg/PointStamped` | CV → LocoTracker: где цель |
| `loco/enable` | `std_srvs/srv/SetBool` | `true` — начать слежение, `false` — остановить |
| `loco/use_waist` | `std_srvs/srv/SetBool` | разрешить или запретить талию (`rt/arm_sdk`); по умолчанию запрещена |
| `loco/set_home` | `std_srvs/srv/Trigger` | текущий курс корпуса — «дом», от него считается предел поворота ±170° |
| `loco/status` | `loco_tracker_msgs/msg/LocoStatus` | LocoTracker → все: состояние, 10 Гц и при каждом изменении |
| `loco/error` | `std_msgs/msg/String` | LocoTracker → все: `КОД: пояснение`, один код не чаще раза в 5 с |

### Вход: `cv/rector_pos`

Формат тот же, что у детектора ладони (`cv/hand_pos` в
[g1_palm_detector](https://github.com/brodayagabro/g1_palm_detector/tree/ros_node)).

| Поле | Требование |
|---|---|
| `header.frame_id` | `base_link` (= `pelvis` в URDF G1, его тоже принимаем). Другие фреймы отклоняются: `TARGET_FRAME` |
| `header.stamp` | **время съёмки кадра**, а не публикации, по часам PC2. Нулевая метка или метка из будущего — `TARGET_STAMP` |
| `point` | метры: x вперёд, y влево, z вверх |
| Когда публиковать | только когда цель видна; при потере старую точку не повторять |
| QoS | любой: LocoTracker подписан как best effort и принимает и reliable, и best effort |

LocoTracker берёт только направление на цель в горизонтальной плоскости, `atan2(y, x)`, и добавляет к нему
курс таза **на момент `stamp`** (из истории IMU). Поэтому поворот робота между съёмкой и обработкой кадра не
сбивает слежение. Высота не используется, дальность только выводится в статус. Точки старше 0.6 с на момент
прихода отбрасываются (`TARGET_STALE`).

### Сервисы

- **`loco/enable true`** проверяет режим 801, свежий `rt/lowstate` и процесс ходьбы. Если талия разрешена,
  ещё и что в `rt/arm_sdk` никто не пишет. При отказе `success: false`, а `message` начинается с кода
  (`FSM_NOT_801: ...`). При успехе ответ приходит сразу, и слежение начинается.
- **`loco/enable false`** отвечает, **когда ноги уже стоят и `rt/arm_sdk` отпущен**. Без талии сразу, с
  талией до ~2 с. После ответа можно смело управлять роботом иначе. Если остановка не уложилась в 5 с —
  `success: false`, `TIMEOUT: ...`.
- **`loco/use_waist false`** во время слежения возвращает талию в центр и отпускает `arm_sdk`, слежение
  продолжается ногами. Ответ — после того как `arm_sdk` отпущен.
- **`loco/use_waist true`** во время слежения подключает талию, когда человек остановится у центра. Если в
  `rt/arm_sdk` пишет кто-то ещё — `success: false`, `ARM_SDK_BUSY`.
- **`loco/set_home`** работает всегда.
- Перед каждым ответом сервиса нода публикует свежий `loco/status`. Топик и ответ идут по DDS разными путями,
  поэтому порядок прихода у подписчика не гарантирован.

Коды отказов: `FSM_NOT_801`, `NO_LOWSTATE`, `LOCO_WORKER`, `ARM_SDK_BUSY`, `STOPPING` (ещё идёт остановка,
повторите через секунду), `NOTHING_TO_MOVE` (талия запрещена и ноги выключены параметром), `ROBOT_PROCESS`,
`TIMEOUT`. Отказ с кодом публикуется и в `loco/error`.

### Статус: `loco/status`

[`LocoStatus`](ros2/loco_tracker_msgs/msg/LocoStatus.msg), 10 раз в секунду и сразу при изменении.

| Поле | Тип | Смысл |
|---|---|---|
| `state`, `state_name` | `uint8`, `string` | состояние, см. таблицу ниже |
| `enabled` | `bool` | слежение включено (в том числе пока идёт остановка) |
| `turn_ready` | `bool` | робот может поворачиваться к цели прямо сейчас: `TRACKING`, `SEARCHING` или `LOST` |
| `target_visible` | `bool` | цель видна: последняя точка снята меньше 0.8 с назад |
| `facing` | `bool` | **робот смотрит на цель**: она видна и отклонение не больше 10° (`facing_tol_deg`) |
| `bearing` | `float32`, рад | цель относительно направления груди (таз + талия), + влево; `NaN`, если цели ещё не было |
| `distance` | `float32`, м | расстояние до цели по горизонтали; `NaN`, если неизвестно |
| `use_waist` | `bool` | талия разрешена |
| `arm_sdk_owned` | `bool` | LocoTracker сейчас пишет в `rt/arm_sdk` |
| `waist_yaw` | `float32`, рад | угол талии |
| `body_yaw` | `float32`, рад | поворот таза от «дома», без перескока через ±180° |
| `sign_verified` | `bool` | знак точек CV подтверждён поворотом (см. [Безопасность](#безопасность)) |
| `error` | `string` | код последней ошибки, пусто, если ошибок не было |
| `phase` | `string` | внутренний режим для отладки: `WAIST`, `RETURN`, `FADE`, `LEGS`, `SEARCH`, … |

| Состояние | Что происходит |
|---|---|
| `IDLE` (0) | слежение выключено |
| `STARTING` (1) | включение: плавный захват талии (только с талией, 1.5 с) |
| `TRACKING` (2) | робот следит за целью: она видна или только что пропала и ведётся по прогнозу |
| `SEARCHING` (3) | цель ушла из кадра, робот разворачивается в её сторону |
| `LOST` (4) | цель не найдена, робот стоит и ждёт |
| `BLOCKED` (5) | другая нода держит вес `arm_sdk` больше нуля: ходьба невозможна, робот ждёт |
| `STOPPING` (6) | выключение: ноги стоп, талия в центр, `arm_sdk` отпускается |
| `FAULT` (7) | аварийная остановка; продолжить — новый `loco/enable true` |

### Ошибки: `loco/error`

`std_msgs/msg/String`, текст `КОД: пояснение`. Один и тот же код — не чаще раза в 5 с.

| Код | Последствие | Когда |
|---|---|---|
| `FSM_NOT_801` | `FAULT` | робот не в режиме ходьбы 801 (при включении или во время работы) |
| `NO_LOWSTATE` | `FAULT` | нет свежего `rt/lowstate` дольше 0.1 с |
| `TILT` | `FAULT` | корпус наклонился больше чем на 8° |
| `REMOTE_BUTTON` | `FAULT` | нажата кнопка пульта |
| `WAIST_ERROR` | `FAULT` | талия не успевает за командой или руки ушли больше чем на 20° |
| `RUNAWAY` | `FAULT` | похоже на неверный знак точек: робот отворачивается от цели |
| `LOCO_WORKER` | `FAULT` | процесс ходьбы упал или не отвечает |
| `INTERNAL` | `FAULT` | исключение в логике (ошибка в коде), та же безопасная остановка |
| `NODE_LOST` | слежение выключено | процесс робота не получал пульса от ROS-ноды дольше 1 с (нода зависла) |
| `ROBOT_PROCESS` | слежение выключено | процесс робота упал или не запустился; нода перезапускает его через 3 с |
| `LEGS_BLOCKED` | `BLOCKED`, ждёт | чужой вес `arm_sdk` больше нуля |
| `ARM_SDK_BUSY` | дальше ногами | талию взять нельзя или пришлось отдать: в `rt/arm_sdk` пишет другая нода |
| `TARGET_STALE` | точка пропущена | точка старше 0.6 с (часы, перегрузка CV) |
| `TARGET_FRAME` | точка пропущена | `frame_id` не `base_link` / `pelvis` |
| `TARGET_STAMP` | точка пропущена | нулевой `header.stamp` или метка больше чем на 0.5 с в будущем |
| `TARGET_POINT` | точка пропущена | точка не задаёт направления (NaN или ближе 5 см к оси робота) |
| `BODY_LIMIT` | дальше не поворачивает | корпус повернулся на 170° от «дома» |
| `HOLD_OFF` | работает дальше | удержание места по одометрии отключено: ошибка положения росла |

## Правила для всех нод

1. **Команды ходьбы (`LocoClient`) отправляет только LocoTracker**, пока слежение включено. Чтобы управлять
   ногами иначе, сначала вызовите `loco/enable false` и дождитесь ответа.
2. **У `rt/arm_sdk` в каждый момент один владелец.** LocoTracker пишет туда, только если талия разрешена
   (`loco/use_waist true`). Перед анимацией рук вызовите `loco/use_waist false` (или `loco/enable false`) и
   дождитесь ответа: после него `arm_sdk` свободен.
3. **Пока кто-то держит вес `arm_sdk` больше нуля, контроллер Unitree молча игнорирует команды ходьбы**
   ([docs/robot-notes.md](docs/robot-notes.md#верхняя-часть-тела-через-rtarm_sdk)). Во время анимации робот
   повернуться не может: LocoTracker покажет `BLOCKED` и продолжит, когда вес вернётся к нулю. **Между
   анимациями держите вес 0 или вообще не публикуйте**, иначе ноги не будут работать никогда.
4. Если другая нода начнёт писать в `rt/arm_sdk`, пока талия у LocoTracker, он за 0.5 с вернёт талию и отдаст
   `arm_sdk`, а слежение продолжит ногами. Но правило 2 надёжнее: не рассчитывайте на это.
5. Свои сообщения в `rt/arm_sdk` LocoTracker помечает числом `0x4C54524B` в `reserve[0]` (`LowCmd`), чтобы
   отличать их от чужих. Другим нодам это поле трогать не нужно; главное — не ставить туда это же число.

## Для CV

1. **Формат** — как в таблице [Вход](#вход-cvrector_pos): `PointStamped`, `base_link`, метка времени съёмки.
2. **Точка в `base_link` с учётом угла талии на момент съёмки кадра** (интерполяция по истории `rt/lowstate`),
   а не последнего прочитанного угла. Кадры при движущейся талии не выбрасывайте: в режиме с талией она
   движется всё время. В режиме «только ноги» талия стоит в нуле.
3. **Частота не ниже 5 Гц, задержка от съёмки до публикации до 0.3 с.** На это настроена логика; если
   медленнее, робот будет запаздывать.
4. **Нет глубины — точка на луче к цели на дальности 2 м.** Слежению нужно только направление.
5. **В топике одна цель.** Кого вести (ректора или кого-то ещё), решают CV и MainLogic. При смене цели
   курс скачет; скачок больше 20° сбрасывает оценку скорости цели, это нормально.
6. **Проверьте знак после любых изменений** — ошибка в знаке оси y разворачивает робота от человека:

   ```bash
   ros2 run loco_tracker check_target --ros-args -r target:=/cv/rector_pos
   ```

   Человек слева от робота — `bearing` положительный (`left`), справа — отрицательный. Если запущен и
   LocoTracker, утилита печатает ещё курс цели в мире (`world`): человек стоит, робот поворачивается — `world`
   должен оставаться на месте. Там же видны возраст точек и частота.

Пока CV-нода не готова, вместо неё есть `red_target`: вебкамера и детектор красного или зелёного цвета, публикует в
`cv/rector_pos` в нужном формате.

```bash
ros2 run loco_tracker red_target --ros-args -p device:=auto -p hfov_deg:=75.0
ros2 run loco_tracker red_target --ros-args -p device:=clip.avi      # записанное видео в реальном времени
```

## Для MainLogic

- **Начать слежение** — `loco/enable true`; **закончить** — `loco/enable false`. Ответ на выключение
  приходит, когда робот уже стоит.
- **Как связать с голосовой нодой** ([g1_voice_dialog](https://github.com/SupSun13/g1-g1_keks_live/tree/Ros2-VoiceDialog-Node)):

  | VoiceDialog | LocoTracker |
  |---|---|
  | `start_tracking` | `loco/enable true`; `turn_ready` в результате — `success` ответа |
  | `stop_tracking`, `dialog_ended` | `loco/enable false` |
  | `TrackingStatus.visible` | `LocoStatus.target_visible` |
  | `TrackingStatus.turn_ready` | `LocoStatus.turn_ready` |
  | `TrackingStatus.status` / `reason` | `LocoStatus.state_name` / последний `loco/error` |

- **Анимации рук:** см. [правила 2–3](#правила-для-всех-нод). Во время анимации LocoTracker в `BLOCKED`, это
  не ошибка.
- **Не блокируйте колбэки ожиданием ответа.** `loco/enable false` с талией отвечает до ~2 с. Пример
  асинхронного вызова:

  ```python
  from rclpy.node import Node
  from std_srvs.srv import SetBool
  from loco_tracker_msgs.msg import LocoStatus

  class MainLogic(Node):
      def __init__(self):
          super().__init__("main_logic")
          self.loco_enable = self.create_client(SetBool, "loco/enable")
          self.create_subscription(LocoStatus, "loco/status", self.on_loco, 10)

      def start_tracking(self):
          fut = self.loco_enable.call_async(SetBool.Request(data=True))
          fut.add_done_callback(lambda f: self.get_logger().info(
              "loco: %s %s" % (f.result().success, f.result().message)))

      def on_loco(self, s):
          self.facing = s.facing                   # смотрит ли робот на цель
          self.turn_ready = s.turn_ready
  ```

## Режимы

| Режим | Как включить | Что делает |
|---|---|---|
| **Только ноги** (по умолчанию) | — | поворот на месте ногами; в `rt/arm_sdk` не уходит ни одного сообщения. Мелкие движения человека (до ~9°) робот не отрабатывает, чтобы не топтаться; поэтому допуск `facing` 10° |
| **Талия и ноги** | `loco/use_waist true` или `use_waist:=true` | мелкие движения ведёт талия (±45°, точность 1–2°), большие — ноги; перед шагами талия возвращается в центр. Логика v1, см. [docs/how-it-works.md](docs/how-it-works.md) |
| **Только талия** | параметр `legs_enabled: false` | для отладки и мест, где шагать нельзя |
| **Shadow** | `shadow:=true` | всё считает и публикует, роботу ничего не отправляет |

Если цель ушла из кадра, робот разворачивается туда, куда она ушла (до 150° дальше прогноза, до 8 с), потом
стоит в `LOST`. Без поиска: параметр `search_enabled: false`.

## Безопасность

- **Аварийная остановка (`FAULT`):** кнопка пульта, наклон корпуса больше 8°, нет `rt/lowstate` дольше 0.1 с,
  робот вышел из режима 801, ошибка талии или рук больше 20°, упал процесс ходьбы, неверный знак точек CV.
  Ноги останавливаются сразу, талия отпускается за 0.5 с.
- **Если нода упала, зависла или её остановили**, робот останавливается сам: процесс, который управляет
  роботом, видит закрытый канал или пропажу пульса больше 1 с.
- **Каждая команда ходьбы действует 0.6 с.** Если команды перестанут приходить, робот встанет.
- **Пределы:** талия ±45°, поворот ногами до 0.6 рад/с, корпус до ±170° от «дома».
- **Проверка знака.** Ошибка в знаке оси y у CV превращает слежение в положительную обратную связь: робот
  отворачивается от человека. LocoTracker ловит это сам: когда человек стоит в стороне, а робот поворачивается
  к нему, курс цели в мире должен оставаться на месте. Если он уезжает вслед за поворотом, это `RUNAWAY`. В
  симуляции робот с зеркальной осью останавливается, повернувшись на 16°. Пока знак не подтверждён, поиск
  ограничен 45°. Подробности — в [docs/ros2-node.md](docs/ros2-node.md#проверка-знака).

## Параметры

Файл [config/loco_tracker.yaml](ros2/loco_tracker/config/loco_tracker.yaml). Параметры читаются один раз при
старте (`ros2 param set` для них не работает): поменяйте и перезапустите. Задать можно любое поле
[core/params.py](ros2/loco_tracker/loco_tracker/core/params.py). Основные:

| Параметр | По умолчанию | Смысл |
|---|---|---|
| `use_waist` | `false` | талия разрешена при старте; во время работы — сервис `loco/use_waist` |
| `legs_enabled` | `true` | `false` — только талия |
| `shadow` | `false` | ничего не отправлять роботу |
| `network_interface` | `eth0` | сеть робота для `unitree_sdk2py` |
| `python` | пусто | интерпретатор с `unitree_sdk2py` для процесса робота; пусто — тот же, что у ноды |
| `facing_tol_deg` | 10 | допуск для `facing`, градусы |
| `max_target_age` | 0.6 | точки старше этого (с) на момент прихода отбрасываются |
| `lost_s` | 0.8 | столько секунд после съёмки последней точки цель считается видимой |
| `search_enabled` | `true` | искать ушедшую из кадра цель поворотом |
| `search_sweep_deg`, `search_giveup_s` | 150, 8 | насколько дальше прогноза и сколько секунд искать |
| `search_unverified_deg` | 45 | пока знак не подтверждён, искать не дальше этого (−1 — без предела) |
| `sign_check` | `true` | защита `RUNAWAY` |
| `body_limit_deg` | 170 | предел поворота корпуса от «дома» |
| `position_hold` | `true` | держать место по одометрии во время поворота |
| `target_frames` | `base_link pelvis` | допустимые `frame_id` точек |
| `max_future_s` | 0.5 | на сколько секунд метка точки может опережать часы PC2 |
| `heartbeat_s` | 1.0 | нет пульса от ноды столько секунд — процесс робота выключает слежение |
| `error_throttle_s` | 5 | один и тот же код в `loco/error` не чаще |

Настройки талии и ног (`limit_deg`, `vmax_deg`, `kp`, `turn_on_deg`, `k_body`, `vyaw_max` и др.) совпадают с
флагами v1: [docs/how-it-works.md](docs/how-it-works.md#основные-параметры).

## Проверка без робота

```bash
python3 sim/simulate.py              # 19 сценариев логики на виртуальном G1, ~2 с; в конце ALL PASSED
python3 tests/test_core.py           # части логики и совпадение с v1
python3 tests/test_robot_worker.py   # процесс робота с поддельным unitree_sdk2py, ~30 с
python3 tests/test_ros_node.py       # нода целиком: сервисы, топики, ошибки; нужен source install/setup.bash
```

Первым трём хватает чистого Python 3.8+, ROS и робот не нужны. Поддельный `unitree_sdk2py`
([tests/fake_sdk](tests/fake_sdk)) изображает стоящего робота в режиме 801 и записывает все команды в
`$FAKE_SDK_DIR/log`. Его же можно подставить, чтобы погонять ноду вручную вместе со своей нодой:

```bash
export FAKE_SDK_DIR=/tmp/fake_sdk PYTHONPATH=$PWD/tests/fake_sdk:$PYTHONPATH
ros2 launch loco_tracker loco_tracker.launch.py         # дальше loco/enable, loco/status как на роботе
tail -f /tmp/fake_sdk/log                               # что ушло бы роботу: VEL ... и ARM ...
```

## Устройство

```
ROS-нода loco_tracker (rclpy)            сервисы, cv/rector_pos, loco/status, loco/error, параметры
    │  stdin/stdout, JSON-строки, пульс 10 Гц
процесс робота (unitree_sdk2py)          rt/lowstate, rt/lf/odommodestate, rt/arm_sdk; логика 50 Гц
    │  stdin/stdout
процесс ходьбы (LocoClient)              SetVelocity, проверка режима 801 раз в секунду
```

`LocoClient` вынесен в свой процесс, потому что рядом с обработчиком `rt/lowstate` на 500 Гц его запросы
отваливаются по таймауту. Логика слежения не зависит ни от ROS, ни от SDK: время передаётся ей
аргументом, поэтому её проверяют симуляция и тесты. Подробно — в [docs/ros2-node.md](docs/ros2-node.md).

## Структура репозитория

```
ros2/loco_tracker/                   ROS-пакет LocoTracker
  loco_tracker/node.py               ROS-нода
  loco_tracker/robot_worker.py       процесс робота
  loco_tracker/sdk_io.py             его обмен с unitree_sdk2py
  loco_tracker/loco_worker.py        процесс ходьбы
  loco_tracker/core/                 логика слежения без ROS и SDK
  loco_tracker/red_target.py         тестовая цель: красная толстовка или зелёная канистра → cv/rector_pos
  loco_tracker/check_target.py       проверка точек CV: знак, возраст, частота
  launch/, config/
ros2/loco_tracker_msgs/              сообщение LocoStatus
sim/                                 симуляция: виртуальный G1, камера и человек
tests/                               тесты и поддельный unitree_sdk2py
tracker/red_tracker.py               автономный трекер v1 (без ROS), см. docs/v1-tracker.md
scripts/, tools/                     запуск v1 по ssh и диагностика робота
docs/ros2-node.md                    устройство LocoTracker, проверка знака, план тестов на роботе
docs/v1-tracker.md                   автономный трекер v1: запуск, флаги, результаты
docs/how-it-works.md                 как устроена логика поворота (общая для v1 и ноды)
docs/robot-notes.md                  особенности нашего G1: сеть, API, камеры, причуды контроллера
docs/test-log.md                     история тестов на роботе
```
