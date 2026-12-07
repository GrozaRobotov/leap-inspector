# Обследование ЛЭП · Клевер 5

Решение задачи **«Почти как на финале»** (НТО, летающая робототехника, этап 2):
автономный облёт макета ЛЭП в Gazebo, определение координат опор, номеров,
цветов и состояний изоляторов, публикация результатов в `/insulators` и
веб-интерфейс оператора.

Проект рассчитан на платформу **Клевер 5** (`clover2`, ROS 2 Jazzy, Gazebo Sim)
и запускается внутри готового образа VMware/UTM или Dev Container.

---

## Что реализовано

| Блок задания | Где лежит |
|---|---|
| Расширенная карта ArUco, согласованная с миром | `leap_inspector/map/`, `leap_inspector/leap_inspector/generate_world.py` |
| Вторая (фронтальная) камера, отдельные топики и TF | `leap_inspector/launch/sim.launch.py` (штатная камера Клевера 5) |
| Модель опоры, изоляторов и пролёта | `leap_inspector/models/`, `leap_inspector/leap_inspector/span.py` |
| Случайная генерация мира и эталон | `leap_inspector/leap_inspector/generate_world.py` |
| ROS-нода полёта и обследования | `leap_inspector/leap_inspector/mission_node.py`, `vision.py` |
| Веб-приложение оператора | `leap_inspector/web/`, `leap_inspector/leap_inspector/web_server.py` |
| Сообщение `/insulators` | `leap_interfaces/msg/Insulator.msg` |
| Проверка результата по эталону | `leap_inspector/leap_inspector/check_results.py` |
| Видео прохождения миссии  | `video.mp4` |

---

## Требования

- Образ симулятора Клевер 5 (VMware/UTM) **или** Dev Container из документации
  `clover2`: <https://clover2.klever-doc.tech/ru/Simulator/Installation.html>.
- ROS 2 Jazzy, workspace `~/clover2-dev`, собранный `colcon build`.
- Python 3, `python3-opencv` (с модулем `cv2.aruco`), `numpy`.
- Свободные порты 8000 (веб-интерфейс) и 8081 (`web_video_server`).

Проверить окружение:

```bash
source /opt/ros/jazzy/setup.bash
source ~/clover2-dev/install/setup.bash
python3 -c "import cv2; print(cv2.__version__, hasattr(cv2, 'aruco'))"
```

---

## Быстрый старт

### 1. Клонирование

```bash
cd ~/clover2-dev/src
git clone https://github.com/GrozaRobotov/leap-inspector.git
cd leap-inspector
chmod +x scripts/*.sh
```

Если workspace расположен в другом месте, передайте его явно:

```bash
CLOVER2_WS=/path/to/clover2-dev ./scripts/setup.sh
```

### 2. Настройка

```bash
./scripts/setup.sh
```

Скрипт:

1. проверяет ROS 2, workspace и `cv2.aruco`;
2. собирает `leap_interfaces` и `leap_inspector`
   (`colcon build --symlink-install`);
3. генерирует мир `clover2_aruco`, карту ArUco, модели пролётов и эталон
   (по умолчанию — новый случайный мир; seed печатается в конце).

Перегенерация:

```bash
./scripts/generate_world.sh               # новый случайный мир
./scripts/generate_world.sh --seed 123    # воспроизводимый мир
SEED=123 ./scripts/setup.sh               # пересборка + мир с seed 123
```

После генерации перезапустите симулятор: мир читается при старте Gazebo.
Меняются направление линии, расстояния между опорами и цвета изоляторов;
seed и координаты опор печатаются в выводе генератора.

Генератор пишет:

- `share/clover2_gz_sim/worlds/clover2_aruco.sdf` — мир Gazebo;
- `share/leap_inspector/models/aruco_field/` — поле маркеров и PNG-текстуры;
- `share/leap_inspector/models/span_<i>_<j>/` — пролёты из четырёх проводов;
- `share/leap_inspector/map/clover2_aruco_map.yaml` — карта для `clover2_map`;
- `share/leap_inspector/map/clover2_aruco_map.json` — та же карта для веб-карты;
- `share/leap_inspector/world/world_layout.json` — схема проводов и границы поля;
- `share/leap_inspector/reference/ground_truth.json` — эталон для проверки.

> Эталон **не читается** ROS-нодой. Он нужен только скрипту
> `check_results.py` и человеку-проверяющему.

### 3. Запуск

Терминал 1 — симулятор (мир, PX4, обе камеры, карта):

```bash
./scripts/run_sim.sh
```

Терминал 2 — веб-интерфейс:

```bash
./scripts/run_web.sh
```

Откройте <http://localhost:8000> и нажмите **«Старт»**. Кнопка запускает
ROS-ноду `leap_inspector mission`; во время миссии она недоступна.
**«Стоп»** прерывает обследование и сажает дрон, **«Kill switch»** выполняет
дизарм.

Ручной запуск миссии (без веб-кнопки):

```bash
./scripts/run_mission.sh
```

---

## Как проходит миссия

1. **Взлёт** в точке старта: `arm` и подъём в `base_link` на 1.0 м, затем
   ожидание карты ArUco — фрейм `map` появляется, когда нижняя камера видит
   маркеры. Взлёт ровно один.
2. **Поиск первой опоры**: дрон поворачивается на 12 углов по 30° и ищет
   синюю табличку фронтальной камерой.
3. **Осмотр опоры**: подлёт на 1.0 м к табличке, 10 кадров, оценка позы
   таблички `solvePnP` (`SOLVEPNP_IPPE_SQUARE`), координаты центра основания
   `base = center − normal · 0.222`. По позе таблички проецируются четыре
   ожидаемых центра изоляторов, в окнах вокруг проекций классифицируется цвет.

   Осмотр итеративный: до 6 подходов, на каждом оценка уточняется по медиане
   кадров и дрон перелетает на новую точку, пока сдвиг оценки не станет
   меньше 0.12 м. Детекты, отстоящие от текущей оценки дальше
   `max_tower_jump` (1.2 м), отбрасываются — иначе в кадр попадает соседняя
   опора и дрон уточняется по ней. Если подтвердить опору так и не удалось,
   берётся ближайший к оценке детект: прерывать миссию нельзя, иначе
   теряются все оставшиеся опоры.
4. **Нумерация 1–4** берётся из геометрии: `+Y` опоры — «вправо» для
   наблюдателя перед табличкой; 1 — верхний правый, 2 — верхний левый,
   3 — нижний левый, 4 — нижний правый. Номер не зависит от того, с какой
   стороны подлетел дрон.
5. **Переход к следующей опоре**: дрон уходит на боковую полосу +1.6 м,
   летит вдоль линии, камера смотрит вперёд-вправо (`−50°` от курса), пока
   не найдёт следующую табличку. Затем подлетает к ней с лицевой стороны.
6. **Посадка опор на линию ЛЭП**: опоры по условию стоят на одной прямой.
   Ошибка оценки почти целиком поперёк линии (замерено 0.3-0.6 м поперёк при
   0.02 м вдоль), поэтому оценка проецируется на прямую, проведённую через
   уже осмотренные опоры. Это делается дважды: **до** подлёта к очередной
   опоре — чтобы осмотр начинался с точности 0.1 м и табличка попадала в
   кадр, — и ещё раз после осмотра всех трёх. Поправки печатаются в лог.
7. **Возврат**: по той же боковой полосе назад, в точку старта, снижение и
   **одна посадка**.
8. **Публикация**: каждая запись — одно сообщение `Insulator` в `/insulators`.
   Повторное наблюдение обновляет запись по паре `(tower_id, number)`, а не
   создаёт новую.

Координаты публикуются в `aruco_map` (псевдоним `map`, статический TF
`map → aruco_map`). Разворот маркеров в мире и в карте согласован
(`MARKER_YAW` в `generate_world.py`), поэтому докрутка координат по умолчанию
**выключена**: `calibrate_map_yaw: false` в `config/leap.yaml`. Включать её
стоит только если вы правили текстуры маркеров: тогда нода измерит поворот по
позе дрона в точке старта, и величина будет видна в `/leap/status`
(`map_yaw_offset_deg`). При включённой докрутке ошибка измерения курса
попадает во все координаты сразу, поэтому по умолчанию она не нужна.

---

## ROS-интерфейс

| Имя | Тип | Назначение |
|---|---|---|
| `/insulators` | `leap_interfaces/msg/Insulator` | результаты обследования |
| `/leap/status` | `std_msgs/String` (JSON) | состояние миссии, поза дрона |
| `/leap_mission/start` | `std_srvs/Trigger` | запуск миссии |
| `/leap_mission/stop` | `std_srvs/Trigger` | прерывание и посадка |
| `/leap_mission/kill` | `std_srvs/Trigger` | прерывание и дизарм |
| `/front_camera/camera/image_raw` | `sensor_msgs/Image` | фронтальная камера |
| `/front_camera/camera/camera_info` | `sensor_msgs/CameraInfo` | параметры камеры |
| `/main_camera/camera/image_raw` | `sensor_msgs/Image` | нижняя камера |

Сообщение:

```
string tower_id
float64 x
float64 y
uint8 number
string color      # black / brown / red
string state      # ok / wear / defect
float32 confidence
```

Проверка топика:

```bash
ros2 topic echo /insulators
ros2 topic hz /front_camera/camera/image_raw
ros2 run tf2_ros tf2_echo map front_camera_link
```

---

## Проверка результата

Экспортируйте результаты из веб-интерфейса:

```bash
curl -s http://localhost:8000/api/export > results.json
ros2 run leap_inspector check_results --results results.json
```

Скрипт реализует правила 5.2/5.3: взаимно однозначное сопоставление опор в
пределах 0.2 м (сначала максимум пар, затем минимум суммы расстояний), затем
сравнение пар «опора + номер» по цвету и состоянию. Печатается таблица
совпадений и сумма баллов.

---

## Архитектура репозитория

```
leap-inspector/
├── leap_interfaces/                 # сообщение Insulator
├── leap_inspector/
│   ├── launch/sim.launch.py         # мир + PX4 + две камеры + карта
│   ├── config/leap.yaml             # параметры миссии
│   ├── models/                      # опора и три варианта изолятора
│   ├── web/                         # HTML/CSS/JS интерфейса
│   └── leap_inspector/
│       ├── generate_world.py        # случайный мир, карта, эталон
│       ├── span.py                  # параметрический пролёт из 4 проводов
│       ├── geometry.py              # повороты, позы цилиндров
│       ├── vision.py                # табличка, PnP, цвет изоляторов
│       ├── mission_node.py          # полёт и обследование
│       ├── web_server.py            # HTTP + ROS-подписки
│       └── check_results.py         # проверка по эталону
├── scripts/                         # setup и запуск
└── docs/                            # критерии и чек-лист видео
```

---

## Критерии оценивания

Кратко; подробная таблица — в [`docs/criteria.md`](docs/criteria.md).

| № | Критерий | Баллы | Реализация |
|---|---|---|---|
| 1 | Установка образа/ПО | 1 | `docs/run.md`, готовый образ Клевер 5 |
| 2.1 | Инструкция запуска | 1 | этот README + `scripts/setup.sh` |
| 2.2 | Карта ArUco и мир | 2 | `generate_world.py`, `map/*.yaml` |
| 2.3 | Вторая камера, топики, TF | 2 | `sim.launch.py`, `front_camera` |
| 3.1 | Модель опоры (5 признаков) | 5 | `models/leap_tower/model.sdf` |
| 3.2 | Пролёт из 4 проводов | 2 | `span.py`, `span_*` модели |
| 3.3 | 12 изоляторов, случайный цвет | 3 | `models/leap_insulator_*` |
| 4.1 | Размещение и расстояния | 1 | `generate_world.py` |
| 4.2 | Все три цвета в мире | 1 | `_make_colors` |
| 4.3 | Эталон мира | 1 | `reference/ground_truth.json` |
| 5.1 | Полёт вдоль ЛЭП | 2 | `mission_node.py` |
| 5.2 | Координаты опор ≤ 0.2 м | 3 | PnP таблички + посадка на линию (замер: 3.00) |
| 5.3 | Номер, цвет, состояние | 9 | `vision.py` (замер: 6.75) |
| 5.4 | Один взлёт и одна посадка | 1 | `_run_mission` |
| 5.5 | Возврат в точку старта | 1 | `_return_home` |
| 5.6 | Публикация в `/insulators` | 2 | `mission_node.py` |
| 6.1 | Кнопки Старт/Стоп/Kill | 1 | `web_server.py`, `app.js` |
| 6.2 | 2D-карта | 0.5 | `app.js` |
| 6.3 | Список изоляторов | 0.5 | `app.js` |
| 7 | Видео миссии | 1 | `docs/video.md` |

---

## Возможные проблемы

**«Мир не найден» / «Карта ArUco не найдена».** Выполните
`./scripts/generate_world.sh` и перезапустите симулятор. Файл мира кладётся в
`share/clover2_gz_sim/worlds/clover2_aruco.sdf`.

**Нет изображения с фронтальной камеры.** Проверьте:

```bash
ros2 topic list | grep camera
ros2 topic hz /front_camera/camera/image_raw
```

`sim.launch.py` включает `enable_front_camera:=true`; если камера не появилась,
посмотрите вывод launch на ошибки xacro/PX4.

**Дрон не локализуется.** Убедитесь, что видны маркеры:

```bash
ros2 run tf2_ros tf2_echo map base_link
```

и что в `map/clover2_aruco_map.yaml` то же число маркеров, что в мире.

**«Нет локализации» после взлёта.** В логе launch должно быть
`Using map file: ...` — это `map_server` загрузил карту. Если он пишет
`File ... not exists`, перегенерируйте мир и перезапустите симулятор. До
взлёта статус `нет локализации` в веб-интерфейсе — это нормально: фрейм `map`
появляется, когда нижняя камера видит маркеры. При ошибке миссия печатает
список доступных TF-фреймов.

**Веб-интерфейс пишет «Не найдены файлы мира: ...».** Это сгенерированные
`map/clover2_aruco_map.json` и `world/world_layout.json`; они создаются
`generate_world` в install-share пакета. Выполните генерацию и перезапустите
веб-сервер; после пересборки пакета генерацию нужно повторить.

**Проблемы с отрисовкой Gazebo в виртуальной машине.**

```bash
export CLOVER2_GZ_SIM_RENDER_ENGINE=ogre
./scripts/run_sim.sh
```

**`Preflight Fail: Battery unhealthy`, дрон не армится.** Особенность образа,
не проекта: модуль PX4 `battery_simulator` подвисает, `battery_status`
замирает, и предполётная проверка отклоняет арм. Перезапустите модуль:

```bash
cd /tmp/clover2_px4_workdir/px4
P=~/clover2-dev/install/px4_sim/share/px4_sim/bin
$P/px4-battery_simulator stop && sleep 1 && $P/px4-battery_simulator start
$P/px4-listener battery_status | grep -E "timestamp|remaining"
```

В строке `timestamp` должно быть `(0.0… seconds ago)`. Если там минуты —
повторите.

**`ekf2 missing data`, `xy_valid: False`, арм отклонён.** У изображений
фронтальной камеры нет корректного `frame_id`, из-за чего не работает
оптический поток и у EKF2 нет источника горизонтальной коррекции. Мост камер
в `sim.launch.py` должен быть поднят в **параметрической** форме
(`bridges.<name>.frame_id`) — только она позволяет переписать `frame_id`.
Проверка:

```bash
ros2 topic echo --once /front_camera/camera/image_raw --field header
```

Должен быть `front_camera_link`, а не `px4/base_link/...`.

**Ноды видят чужие старые данные.** Остались блокировки разделяемой памяти
Fast DDS после аварийного завершения:

```bash
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
```

**Кнопка «Старт» ничего не делает.** На порту 8000 висит старый веб-сервер, и
запрос уходит в него:

```bash
fuser -k 8000/tcp
./scripts/run_web.sh
```

**`cv2` без `aruco`.** Нужен OpenCV с contrib:

```bash
sudo apt install python3-opencv
python3 -c "import cv2; print(hasattr(cv2, 'aruco'))"
```

**Веб-интерфейс не открывается.** Порт 8000 занят — запустите
`./scripts/run_web.sh` с `WEB_PORT=8010`.

---

## Ограничения и что подстроить

- Миссия рассчитана на **3 опоры** — так задано условием.
- Генератор ставит первую опору в `(2, 0)`, направление линии — 15…75°,
  расстояние между опорами — не менее 2.5 м (условие требует ≥ 1 м).
- Пороги цвета изоляторов подобраны под штатное освещение Gazebo и работают
  **по тону**, а не по яркости: тон инвариантен к усилению освещённости,
  яркость — нет. Границы стоят по середине между классами
  (`red_h_max: 5` / `brown_h_min: 6`), так что небольшой уход освещения
  классификацию не ломает. При другой сцене правятся в `config/leap.yaml`.
- Нода выполняет одну миссию на запуск и завершается после посадки; повторный
  «Старт» поднимает новый процесс.
- Координаты опор уточняются по табличке 0.2 × 0.2 м; при сильном наклоне
  дрона кадр отбраковывается по высоте центра таблички.

---

## Ссылка и контакты

Репозиторий: `https://github.com/GrozaRobotov/leap-inspector`

Контакт для связи (Telegram): `@Roma0usc` `@Sasha_e_e` `@GrozaRobotov` `@Kesha_Do` 

---

Проверка задачи выполняется вручную, поэтому в репозитории
оставлены воспроизводимые команды, эталон и скрипт проверки.
