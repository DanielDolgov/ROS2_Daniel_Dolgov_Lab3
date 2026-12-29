# ПР03 · Нода `patrol`: подписка, таймер и разрыв имени топика

Практическая работа №3 курса «Робототехника (ROS 2)».  
**Цель:** написать ноду с подпиской и таймером и проверить её обычными инструментами  
графа (`ros2 node`, `ros2 topic`), а не логами ноды.
| Стадия | Что требуется | Подтверждающий артефакт |
| --- | --- | --- |
| 1 · Собрать | подписка хранит последнюю позу; таймер 0,1 с публикует `Twist` | `tests.txt`, `run-fixed.txt` |
| 2 · Сломать | публикация идёт в относительный `cmd_vel`, не соединённый с `/turtle1/cmd_vel` | `run-broken.txt`, `demo.md` |
| 3 · Доказать | remap исправляет связь; поза поступает, частота команд измерена | `demo.md`, `report.json` |

## Окружение

| Параметр | Значение |
| --- | --- |
| ОС / среда | WSL2, Ubuntu 24.04 (Noble) |
| Дистрибутив ROS | ROS 2 Jazzy (`/opt/ros/jazzy`) |
| `ROS_DOMAIN_ID` | `16` (одинаков во всех терминах стенда) |
| Python / pytest | 3.12.3 / 7.4.4 |
| Тип позы | `turtlesim/msg/Pose` (узнать: `ros2 topic type /turtle1/pose`; в Lyrical — `turtlesim_msgs/msg/Pose`) |
| Ветка / коммиты | `laba3`; реализация `549183e`, отчёт `d2c2e62` |

Команда окружения для **каждого** терминала стенда:

```bash
cd ~/COURSE_3.1/Robotics
source /opt/ros/jazzy/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=16
```

## Что собрано

Пакет `turtle_bringup` из ПР02 сохранён без изменений; рядом создан собственный пакет `patrol`.

```text
src/patrol/
├── package.xml            # rclpy + geometry_msgs + turtlesim; build_type ament_python
├── setup.py               # entry_points: patrol = patrol.patrol:main  (генератор, не правился)
├── setup.cfg              # куда ставить исполняемые скрипты
├── resource/patrol        # маркер индекса пакетов
├── patrol/
│   ├── __init__.py
│   └── patrol.py          # нода: подписка /turtle1/pose + таймер 0.1 с + издатель Twist
└── test/
    ├── conftest.py        # sys.path для запуска pytest из каталога пакета
    ├── test_patrol.py     # 3 теста чистой функции choose_command
    └── test_{copyright,flake8,pep257}.py
evidence/pr03/
├── demo.md                # разбор стадий, ролей init/spin/callback, замеров
├── tests.txt              # лог pytest
├── report.json            # отчёт: commands, tests, defect, claims, time
├── run-broken.txt         # запуск с дефектом (не обязателен по заданию)
└── run-fixed.txt          # запуск после remap (не обязателен по заданию)
```

### Логика ноды (`patrol/patrol.py`)

Выбор команды вынесен в чистую функцию — поэтому он тестируется без ROS:

```python
def choose_command(pose):
    """Выбрать команду по последней позе: нет позы - нулевая команда."""
    cmd = Twist()
    if pose is None:
        return cmd
    cmd.linear.x = 0.5
    cmd.angular.z = 0.3
    return cmd
```

В конструкторе — три обязательных сущности, подписка сохранена полем объекта (иначе её соберёт GC):

```python
self.latest_pose = None
self.pose_sub = self.create_subscription(Pose, '/turtle1/pose', self.on_pose, 10)
self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)     # относительное имя - см. дефект
self.timer = self.create_timer(0.1, self.tick)
```

`on_pose` только сохраняет сообщение, `tick` публикует `choose_command(self.latest_pose)`.  
До первой позы уходит нулевая команда, после — `linear.x = 0.5`, `angular.z = 0.3`.  
Динамические параметры и автопланирование здесь не нужны (это ПР04).

## Сборка и тесты

```bash
ros2 pkg create --build-type ament_python --node-name patrol patrol \
  --dependencies rclpy geometry_msgs            # + <depend>turtlesim</depend> в package.xml

colcon build --symlink-install --packages-select patrol turtle_bringup
source install/setup.bash
ros2 pkg prefix patrol     # .../install/patrol

cd src/patrol && python3 -m pytest test -v && cd ../..
```

Гонять pytest нужно **из каталога пакета**: из корня `ament_flake8` сканирует `build/` и падает  
на сгенерированном colcon `sitecustomize.py`. Результат:

```text
test_copyright SKIPPED (No copyright header ...)
test_flake8 PASSED
test_patrol::test_no_pose_yields_zero_command PASSED
test_patrol::test_pose_yields_patrol_command PASSED
test_patrol::test_choose_command_is_pure PASSED
test_pep257 PASSED
================== 5 passed, 1 skipped ==================
```

`test_copyright` пропускается шаблоном пакета; фактическая проверка — `ament_copyright src/patrol`  
(→ `No problems found, checked 7 files`), стиль — `ament_flake8 src` (→ `No problems found`).

## Стенд: три терминала

| Окно | Команда |
| --- | --- |
| A | `ros2 launch turtle_bringup sim.launch.py` |
| B | `ros2 run patrol patrol` (стадия 2) → `ros2 run patrol patrol --ros-args -r cmd_vel:=/turtle1/cmd_vel` (стадия 3) |
| C | диагностика графа: `ros2 node list --no-daemon --spin-time 2`, `ros2 node info /patrol --no-daemon --spin-time 5`, `ros2 topic info <топик> --verbose`, `timeout 10 ros2 topic hz <топик>`, `ros2 topic echo /turtle1/pose --once` |

## Стадия 1 · Собрать

`ros2 node list --no-daemon --spin-time 2` → `/patrol`, `/turtlesim`.  
В `ros2 node info /patrol` видно `Subscribers: /turtle1/pose: turtlesim/msg/Pose` и  
`Publishers: …/cmd_vel`.

## Стадия 2 · Сломать (относительное имя)

Команда публикуется, черепаха стоит. Факт:

```text
ros2 topic info /cmd_vel --verbose
  Publisher count: 1        # patrol
  Subscription count: 0     # turtlesim слушает /turtle1/cmd_vel
timeout 10 ros2 topic hz /cmd_vel
  WARNING: topic [/cmd_vel] does not appear to be published yet
  average rate: 9.996 / 10.001 / 9.998 / 9.999 / 9.998   (min 0.099 с, max 0.101 с)
ros2 topic echo /turtle1/pose --once
  x: 5.544444561004639  y: 5.544444561004639  theta: 0.0
  linear_velocity: 0.0  angular_velocity: 0.0     # точка спавна в поле 11×11
```

**Причина.** `create_publisher(Twist, 'cmd_vel', 10)` — относительное имя, оно наследует  
пространство имён ноды (`/patrol` → `/`), поэтому разрешилось в `/cmd_vel`. Связь конечных точек  
строится по **полному имени топика и типу одновременно**: `/cmd_vel` и `/turtle1/cmd_vel` — разные  
топики одного типа `geometry_msgs/msg/Twist` с одинаковым QoS (`RELIABLE`, `VOLATILE`) и одинаковым  
хэшем типа, поэтому правильные тип и частота никуда не доставляются. Верный признак — не «нет  
сообщений», а `Subscription count: 0`.

## Стадия 3 · Доказать (remap)

Тот же бинарник, изменено только имя: `-r cmd_vel:=/turtle1/cmd_vel`.

```text
ros2 topic info /turtle1/cmd_vel --verbose
  Publisher count: 1        # patrol, GID изменился против случая «до»
  Subscription count: 1     # turtlesim
timeout 10 ros2 topic hz /turtle1/cmd_vel
  average rate: 9.999 … 10.001 Гц, std dev 0.0003 с   # таймер 0.1 с подтверждён
ros2 topic echo /turtle1/pose --once
  x: 6.65466833114624  y: 5.971636772155762  theta: 0.7298352122306824
  linear_velocity: 0.5      angular_velocity: 0.30000001192092896
```

Геометрическая сверка траектории: `R = v/ω = 0.5/0.3 ≈ 1.667` м, центр `(5.5444; 7.2111)`,  
расстояние от центра до точки остановки `≈ 1.665` м, расчётный курс `0.4285` рад против  
наблюдённого `0.4275` рад (расхождение `0.001` рад), период оборота `2π/0.3 ≈ 21` с.
Остановка: после `Ctrl+C` в окне B — `linear_velocity: 0.0`, `angular_velocity: 0.0` при  
сохранённых координатах (`x: 6.2351, y: 5.6961, theta: 0.4275`). Команды торможения нода не  
посылала: симулятор гасит скорость сам, когда команды перестают приходить, а исчезновение процесса  
— не команда остановки.
Роли в программе (из `demo.md`): `rclpy.init()` создаёт контекст, конструктор `Patrol()` объявляет  
подписки/издатели/таймер, `rclpy.spin(node)` — единственный исполняемый поток колбэков, `on_pose`  
только пишет `self.latest_pose`, `tick` вызывается таймером, `Ctrl+C` перехватывается и завершает  
spin, `finally` делает `destroy_node()` + `try_shutdown()`.
Замечание `A message was lost!!! total count change: 2` в выводе `echo` — переполнение очереди  
подписчика при 10 Гц, штатное поведение, а не ошибка.

## Отчёт и сдача

`evidence/pr03/report.json`: `schema_version`, `practice_id`, `commit`,  
`course_kit{version, archive_sha256}`, `commands[]`, `tests[]`,  
`defect{reproducer, root_cause, proof_after}`,  
`claims{public_tests_passed, defect_reproduced, defect_fixed}`, `time{...}`, `ai_used: true`.  
Пара `course_kit` — из `curl -fsS https://ros.lms.ci.nsu.ru/api/course-kit` (не из чужого шаблона).

```bash
python3 .course-kit/v1/tools/check_practice.py PR03 --submission .

git add src/patrol evidence/pr03 AI_USAGE.md .github/workflows/ci.yml
git commit -m "PR03: patrol node with pose subscription and 0.1 s command timer"
git rev-parse HEAD          # 549183e…  -> вписать в report.json поле "commit"
git add evidence/pr03/report.json
git commit -m "PR03: report + evidence"    # d2c2e62… -> SHA в форму сдачи
git push -u origin laba3
```

В `report.commit` пишется SHA **уже созданного** коммита реализации; после вставки — никаких  
`--amend`/`rebase`. `AI_USAGE.md` — запись по каждой лабе с заголовком `## PR03`, прежние  
сохраняются. CI: один `.github/workflows/ci.yml` на репозиторий, переписывается под текущую лабу,  
образ `ros:jazzy`.

## Вопросы на защите — ответы по этим артефактам

1.  **Почему таймер 10 Гц, а черепаха стоит?** Издатель живёт в другом топике: `Subscription count: 0`.
    
2.  **Почему** `hz /cmd_vel` **печатает WARNING и всё же даёт 10 Гц?** Частота считается по публикациям издателя, подписчик для неё не нужен.
    
3.  **Как узнать тип позы своей дистрибуции?** `ros2 topic type /turtle1/pose`.
    
4.  **Зачем подписку сохранять в поле?** Локальная переменная в `__init__` будет удалена сборщиком мусора, и колбэк перестанет вызываться.
    
5.  **Что было бы без нулевой команды до первой позы?** Нода послала бы `0.5/0.3` до получения позы — поведение «наугад»; тест `test_no_pose_yields_zero_command` фиксирует контракт.
    

## Известные грабли этой работы

| Симптом | Причина | Решение |
| --- | --- | --- |
| `pytest` из корня валится на линтерах | `ament_flake8` сканирует `build/` | `cd src/patrol && python3 -m pytest test -v` |
| `ModuleNotFoundError: flake8` | активирован `.venv` без ROS-линтеров | `deactivate`, проверять `python3 -c "import flake8, pytest"` |
| `No module named 'turtlesim'` в тестах/CI | не объявлена зависимость | `<depend>turtlesim</depend>` в `package.xml`, `ros-jazzy-turtlesim` в CI |
| В коммит попали `__pycache__/*.pyc` | нет правил в `.gitignore` | добавить `__pycache__/`, `*.pyc`, `.pytest_cache/` |
| `test_copyright` ругается на новые тестовые файлы | скопированный `conftest.py` без Apache-шапки | скопировать шапку из `test_flake8.py` |
| Ветка-сирота `lab3` через `--orphan` | не та схема ветвления | ветка от наполненного `main`: `git switch -c laba3` |