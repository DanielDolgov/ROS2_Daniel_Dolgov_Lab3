# ПР05 · Launch, QoS и повтор записи: namespace `/robot_a`, `best_effort`-сенсор и MCAP

Практическая работа №5 курса «Робототехника (ROS 2)».  
**Цель:** одной launch-командой поднять систему, записать поток в MCAP и доказать, что  
несовместимые профили QoS обнаружены и исправлены **на живом потоке и на повторе записи**.
| Стадия | Что требуется | Подтверждающий артефакт |
| --- | --- | --- |
| 1 · Собрать | launch-файл с аргументами, namespace, переназначениями, логами и записью MCAP | `launch.log`, `launch-fixed.log`, `tests.txt` |
| 2 · Сломать | `reliable`-подписчик против `best effort`-сенсора: топик виден, сообщений нет | `qos-before.txt` |
| 3 · Доказать | совместимость восстановлена, тот же профиль проверен на живом потоке и записи | `qos-after.txt`, `bag-metadata.yaml` |

Автопроверка `check_practice.py PR05` смотрит `src/**/package.xml`, `src/**/*launch.py`,  
`src/**/pose_relay.py`, `evidence/pr05/{qos-before.txt, qos-after.txt, bag-metadata.yaml}` и  
заявления `public_tests_passed`, `defect_reproduced`, `defect_fixed`, `replay_verified`  
(здесь появляется четвёртое заявление).

## Окружение

| Параметр | Значение |
| --- | --- |
| ОС / среда | WSL2, Ubuntu 24.04 (Noble), ROS 2 Jazzy (`/opt/ros/jazzy`) |
| `ROS_DOMAIN_ID` | `16` |
| Python / pytest | 3.12.3 / 7.4.4 |
| Тип позы | `turtlesim/msg/Pose` |
| Rosbag2 | MCAP: `ros2 bag record --help | grep -ci mcap` → `5` |
| Пакеты в стенде | `patrol` (ПР04), `turtle_bringup` (ПР02), новый `course_bringup` |
| Ветка / коммиты | `laba5` от `85b3d5b` (merge `laba4`); реализация `e153e75`, отчёт следующим коммитом, `report.commit = e153e75` |

Команда окружения для каждого терминала:

```bash
cd ~/COURSE_3.1/Robotics && deactivate 2>/dev/null; true
source /opt/ros/jazzy/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=16
```

## Контракт имен и профилей

| Топик | Тип | Профиль | Кто публикует |
| --- | --- | --- | --- |
| `/turtle1/pose` | `turtlesim/msg/Pose` | по умолчанию turtlesim | `/turtlesim` (глобально) |
| `/robot_a/sensor_pose` | `turtlesim/msg/Pose` | **BEST_EFFORT / KEEP_LAST / depth 10 / VOLATILE** | `/robot_a/pose_relay` |
| `/robot_a/cmd_vel` → `/turtle1/cmd_vel` | `geometry_msgs/msg/Twist` | — | `/robot_a/patrol` (remap) |

Ключевое правило: **издатель** `best_effort` **не может обслужить подписчика** `reliable` — топик  
виден в `ros2 topic list`, соединение существует, сообщений нет.

## Что собрано

```text
src/course_bringup/                   # новый пакет, ament_python
├── package.xml                       # rclpy, launch, launch_ros, patrol, turtlesim
├── setup.py                          # data_files: launch/; ДВА entry point
├── launch/patrol.launch.py           # аргументы, namespace, remap, IfCondition + ExecuteProcess
├── course_bringup/pose_relay.py      # PoseRelay + PoseMonitor в одном модуле
└── test/
    ├── test_pose_relay.py            # 4 теста чистых функций
    └── {conftest,test_copyright,test_flake8,test_pep257}.py   # из patrol/
config/qos-overrides.yaml             # в КОРНЕ репо: нужен для bag play
evidence/pr05/
├── qos-before.txt  qos-after.txt  bag-metadata.yaml   # обязательные чекеру
├── report.json
└── tests.txt  launch.log  launch-fixed.log
evidence/pr05/bag/                    # bag_0.mcap + metadata.yaml — в .gitignore
```

### `course_bringup/pose_relay.py`

Имена топиков намеренно разные по абсолютности: вход абсолютный (глобальный turtlesim), выход  
относительный (получает namespace).

```python
POSE_TOPIC = '/turtle1/pose'          # абсолютный: читаем глобальный turtlesim
SENSOR_TOPIC = 'sensor_pose'          # относительный: /robot_a/sensor_pose под namespace
PUBLISH_HZ_DEFAULT = 10.0
STATS_PERIOD = 2.0

RELIABILITY_BY_NAME = {'best_effort': BEST_EFFORT, 'best-effort': BEST_EFFORT,
                       'reliable': RELIABLE}


def reliability_policy_for(name):
    """Имя профиля -> политика; неизвестное имя -> ValueError."""
    key = str(name).strip().lower()
    if key not in RELIABILITY_BY_NAME:
        raise ValueError('неизвестный профиль надёжности %r, допустимо: %s'
                         % (name, sorted(RELIABILITY_BY_NAME)))
    return RELIABILITY_BY_NAME[key]


def make_qos(name, depth=10):
    """Профиль подписчика/издателя: reliability из имени, VOLATILE, KEEP_LAST."""
    return QoSProfile(reliability=reliability_policy_for(name),
                      history=QoSHistoryPolicy.KEEP_LAST,
                      depth=int(depth),
                      durability=QoSDurabilityPolicy.VOLATILE)
```

`PoseRelay` — издатель `sensor_pose` с `make_qos('best_effort')`, подписка на `/turtle1/pose`  
с `make_qos('reliable')`, таймер `1/publish_hz`; лог старта  
`pose_relay: /turtle1/pose -> sensor_pose, 10.0 Гц, offered=best_effort`.
`PoseMonitor` — параметр `reliability` (по умолчанию `reliable`) и `depth` (по умолчанию `10`),  
подписка на `sensor_pose` с профилем из параметра, репорт раз в 2 с:  
`pose_monitor: получено %d сообщений`. Отчётчик счётчика, а не `event_callbacks`: у `rclpy` 6.x  
аргумент `event_callbacks` принимает объект `QoSEventHandlerCallbacks`, а не `dict`.
Два entry point в одном модуле: `main()` → `PoseRelay`, `monitor_main()` → `PoseMonitor`  
(общая `_run(node_class)` с `rclpy.init` / `spin` / `KeyboardInterrupt` /  
`destroy_node + try_shutdown`).

### `launch/patrol.launch.py`

| Аргумент | По умолчанию | Назначение |
| --- | --- | --- |
| `namespace` | `robot_a` | пространство имён изолированной системы |
| `record` | `false` | `true` — запустить `ros2 bag record` (через `IfCondition`) |
| `bag_dir` | `evidence/pr05/bag` | каталог записи MCAP |
| `subscriber_reliability` | `reliable` | профиль подписчика: `reliable|best_effort` |

```python
sensor_topic = PythonExpression(["'/' + '", namespace, "' + '/sensor_pose'"])

Node(package='turtlesim', executable='turtlesim_node', name='turtlesim')      # глобально
Node(package='patrol', executable='patrol', name='patrol', namespace=namespace,
     remappings=[('cmd_vel', '/turtle1/cmd_vel')])
Node(package='course_bringup', executable='pose_relay', name='pose_relay', namespace=namespace)
Node(package='course_bringup', executable='pose_monitor', name='pose_monitor',
     namespace=namespace,
     parameters=[{'reliability': LaunchConfiguration('subscriber_reliability')}])

ExecuteProcess(cmd=['ros2', 'bag', 'record', '-s', 'mcap', '-o',
                    LaunchConfiguration('bag_dir'), '--topics', sensor_topic],
               output='screen',
               condition=IfCondition(LaunchConfiguration('record')))
```

Два правила задания, реализованные здесь: условие читается **только** через `IfCondition`  
(обычный `if` над `LaunchConfiguration` не работает — это подстановка), и абсолютное имя топика  
для recorder собирается `PythonExpression`, потому что `ros2 bag record` живёт вне namespace.

### `setup.py`, `package.xml`, `config/qos-overrides.yaml`

```python
data_files=[..., ('share/' + package_name + '/launch', glob('launch/*.launch.py'))]
entry_points={'console_scripts': [
    'pose_relay = course_bringup.pose_relay:main',
    'pose_monitor = course_bringup.pose_relay:monitor_main']}
```

`ros2 pkg create` вызывался с `--dependencies rclpy launch launch_ros patrol turtlesim`;  
`<depend>patrol</depend>` полезен порядку сборки colcon. Правка в `package.xml` — только  
`<description>`: `Bringup: launch для patrol, namespace, QoS-эксперимент и запись MCAP`.
`config/qos-overrides.yaml` — ровно из методички, лежит в **корне** репозитория, потому что на  
него ссылается `ros2 bag play`:

```yaml
/robot_a/sensor_pose:
  reliability: best_effort
  history: keep_last
  depth: 10
```

## Сборка и тесты

```bash
cd src && ros2 pkg create --build-type ament_python --license Apache-2.0 course_bringup \
  --dependencies rclpy launch launch_ros patrol turtlesim
mkdir -p course_bringup/launch
cp patrol/test/{conftest,test_copyright,test_flake8,test_pep257}.py course_bringup/test/

cd ~/COURSE_3.1/Robotics
colcon build --symlink-install --packages-select patrol turtle_bringup course_bringup
source install/setup.bash
ros2 pkg executables course_bringup          # pose_monitor, pose_relay
ros2 launch course_bringup patrol.launch.py --show-args
cd src/course_bringup && python3 -m pytest test -v 2>&1 | tee ../../evidence/pr05/tests.txt && cd ../..
```

Фактические прогоны:
| Прогон | Результат |
| --- | --- |
| сразу после кода | `1 failed, 5 passed, 1 skipped` — пал `test_flake8`: 3 × `W292 no newline at end of file` в `pose_relay.py:143`, `patrol.launch.py:76`, `test_pose_relay.py:46` |
| после побайтового добавления `\n` | `6 passed, 1 skipped, 12 warnings in 1.04s` (SKIPPED — `test_copyright`) |
| сборка | `Summary: 3 packages finished [10.9s]` (`turtle_bringup 5.61`, `patrol 5.68`, `course_bringup 4.74`) |

Тесты (`test_pose_relay.py`): `test_sensor_topic_is_relative`,  
`test_reliability_names_are_normalized` (`'best_effort'`, `'BEST-EFFORT'`, `' reliable '`),  
`test_make_qos_keeps_depth_and_durability` (depth 10, `VOLATILE`),  
`test_unknown_profile_rejected` (`'reliable-ish'`, `''` → `ValueError`).

## Стенд: два терминала

**A** — стенд (первый запуск — дефектный профиль, `record:=false`):

```bash
ros2 launch course_bringup patrol.launch.py \
  namespace:=robot_a subscriber_reliability:=reliable record:=false 2>&1 | tee evidence/pr05/launch.log
```

**B** — диагностика. Перед прогоном расчистка и перезапуск daemon:

```bash
pkill -f turtlesim_node; pkill -f pose_relay; pkill -f pose_monitor; pkill -f 'ros2 bag'
ros2 daemon stop && ros2 daemon start
ros2 node list --no-daemon --spin-time 6        # в WSL discovery медленный: spin-time 2 даёт только /turtlesim
```

Лог первого запуска (стадия 1 + начало стадии 2), характерный — **обе стороны сами сообщают о**  
**несовместимости**:

```text
[turtlesim_node-1] Spawning turtle [turtle1] at x=[5.544445], y=[5.544445], theta=[0.000000]
[patrol-2] [robot_a.patrol]: patrol: 0.50 м/с, 0.30 рад/с, 10.0 Гц
[pose_relay-3] [robot_a.pose_relay]: pose_relay: /turtle1/pose -> sensor_pose, 10.0 Гц, offered=best_effort
[pose_relay-3] [WARN] New subscription discovered on topic 'sensor_pose', requesting incompatible QoS.
                   No messages will be sent to it. Last incompatible policy: RELIABILITY
[pose_monitor-4] pose_monitor: requested reliability=reliable depth=10
[pose_monitor-4] [WARN] New publisher discovered on topic 'sensor_pose', offering incompatible QoS.
                   No messages will be received from it. Last incompatible policy: RELIABILITY
[pose_monitor-4] pose_monitor: получено 0 сообщений      # ×3, каждые 2 с
```

Черепашка при этом едет по кругу: `patrol` через remap до `turtlesim` достучался — сломан  
только сенсорный канал.

## Стадия 2 · Сломать — `qos-before.txt`

```text
$ ros2 topic list | grep robot_a
/robot_a/sensor_pose
$ ros2 node list --no-daemon --spin-time 6
/robot_a/patrol
/robot_a/pose_monitor
/robot_a/pose_relay
/turtlesim
$ ros2 topic info /robot_a/sensor_pose --verbose
Type: turtlesim/msg/Pose
Publisher count: 1     → Node name: pose_relay,  Node namespace: /robot_a, QoS: Reliability BEST_EFFORT
Subscription count: 1  → Node name: pose_monitor, Node namespace: /robot_a, QoS: Reliability RELIABLE
  (durability у обоих VOLATILE, topic type hash RIHS01_739beba26bcb… одинаковый)
$ timeout 3s ros2 topic echo /robot_a/sensor_pose --qos-reliability reliable --once
[WARN] New publisher discovered on topic '/robot_a/sensor_pose', offering incompatible QoS.
       No messages will be received from it. Last incompatible policy: RELIABILITY
exit code: 124
```

Здесь всё «в порядке» по отдельности: топик существует, издатель один, подписчик один, тип и  
хэш типа совпали, `durability` одинаковый. Разрывает доставку единственная политика —  
`reliability`. Именно поэтому `exit code: 124`, а не «топик не найден».

## Стадия 3 · Доказать — живой поток, запись, повтор

Запуск с совместимым профилем и записью (`record:=true` включает `ExecuteProcess`):

```bash
ros2 launch course_bringup patrol.launch.py \
  namespace:=robot_a subscriber_reliability:=best_effort \
  record:=true bag_dir:=evidence/pr05/bag 2>&1 | tee evidence/pr05/launch-fixed.log
```

Признаки исправления в том же логе: `pose_monitor: requested reliability=best_effort depth=10`,  
ни одного `incompatible QoS`, счётчик растёт `получено 20 → 40 → 60 → 80 сообщений`, и  
`[ros2-5]` = recorder: `Starting recording to 'evidence/pr05/bag'`, `Subscribed to topic '/robot_a/sensor_pose'`, `Recording...`.
Живой `echo` (в `qos-after.txt`):

```text
$ timeout 3s ros2 topic echo /robot_a/sensor_pose --qos-reliability best_effort --once
x: 7.06473970413208  y: 6.537084579467773  theta: 1.1520588397979736
linear_velocity: 0.5  angular_velocity: 0.30000001192092896
---
exit code: 0
```

Запись (`ls evidence/pr05/bag/` → `bag_0.mcap metadata.yaml`) и её метаданные:

```text
Files:             bag_0.mcap
Bag size:          127.7 KiB
Storage id:        mcap
ROS Distro:        jazzy
Duration:          177.400450135s
Messages:          1775
Topic information: Topic: /robot_a/sensor_pose | Type: turtlesim/msg/Pose | Count: 1775 | Serialization Format: cdr
Service:           0
```

Один поток, `1775 / 177.4 с ≈ 10 Гц` — ровно `PUBLISH_HZ_DEFAULT`. `metadata.yaml` копируется в  
`evidence/pr05/bag-metadata.yaml`, вывод `ros2 bag info` дописывается в `qos-after.txt`.
**Replay (заявление** `replay_verified`**).** Launch остановлен, чтобы не смешивать живой поток с  
проигрыванием; играем одну и ту же запись с override:

```bash
ros2 bag play evidence/pr05/bag --qos-profile-overrides-path config/qos-overrides.yaml --loop
# в другом терминале, на ОДНИХ и тех же данных:
timeout 3s ros2 topic echo /robot_a/sensor_pose --qos-reliability best_effort --once   # exit code: 0
timeout 3s ros2 topic echo /robot_a/sensor_pose --qos-reliability reliable  --once     # exit code: 124
```

В логе плеера: `Overriding QoS profile for topic /robot_a/sensor_pose` и предупреждение про  
подписчика с несовместимым QoS. Ценность этого шага: сбой повторяется **на неизменных данных** —  
разница только в профиле подписчика, а не в том, что «сенсор успел поменяться».
Время — реальное (`use_sim_time` и `bag play --clock` сознательно не использовались).

## Отчёт и сдача

`evidence/pr05/report.json`: `schema_version`, `practice_id: "PR05"`,  
`commit = e153e75…` (коммит реализации: `src/course_bringup/**`, `config/qos-overrides.yaml`,  
артефакты `evidence/pr05/*` кроме `report.json`, `AI_USAGE.md`, `.github/workflows/ci.yml`,  
`.gitignore`), `course_kit{version, archive_sha256}`, `commands[]`, `tests[]`,  
`defect{reproducer, root_cause, proof_after}`,  
`claims{public_tests_passed, defect_reproduced, defect_fixed, replay_verified}`, `time{...}`,  
`ai_used: true`.

```bash
python3 -m json.tool evidence/pr05/report.json > /dev/null && echo "json ок"
python3 .course-kit/v1/tools/check_practice.py PR05 --submission .

git add src config evidence/pr05 AI_USAGE.md .github/workflows/ci.yml .gitignore
git restore --staged evidence/pr05/report.json
git commit -m "PR05: course_bringup - launch с namespace, QoS-эксперимент, запись MCAP"
git rev-parse HEAD              # e153e75… -> в report.json поле "commit"
git add evidence/pr05/report.json
git commit -m "PR05: report + evidence"
git push -u origin laba5
```

CI — зелёный прогон на ветке: тот же `.github/workflows/ci.yml`, образ `ros:jazzy`,  
apt-пакеты MCAP-стека, сборка трёх пакетов, pytest из каталогов пакетов, загрузка комплекта с  
`sha256sum -c`, `check_practice.py PR05`. После вставки SHA — никаких `--amend`/`rebase`.

## Вопросы на защите — ответы по этим артефактам

1.  **Почему топик виден, а сообщений нет?** Соединение строится по имени и типу, а доставка — по  
    совместимости политик. `BEST_EFFORT` не может обслуживать `RELIABLE`-подписчика: ретрансляция  
    потерянных пакетов не гарантируется, а подписчик её требует.
    
2.  **Чем это видно, кроме таймаута?** `ros2 topic info --verbose` показывает оба конца с разными  
    `Reliability`, и обе стороны печатают `incompatible QoS ... Last incompatible policy: RELIABILITY`.
    
3.  **Зачем** `--qos-reliability` **у** `echo`**?** Без него `ros2 topic echo` подбирает QoS под издателя и  
    разницу вы не увидели бы.
    
4.  **Как** `record:=false` **выключает recorder?** Через `IfCondition(LaunchConfiguration('record'))`:  
    значение аргумента известно не в Python-моменте, а при разборе launch, поэтому обычный `if`  
    неприменим.
    
5.  **Зачем** `PythonExpression` **для имени топика?** Recorder — внешний процесс вне namespace, ему  
    нужно полное имя `/robot_a/sensor_pose`.
    
6.  **Что доказывает replay?** Что дефект и исправление привязаны к профилю, а не к моменту  
    измерения: одна и та же запись, `best_effort` → поза и `exit=0`, `reliable` → пусто и `exit=124`.
    
7.  **Что хранит MCAP, а что нет?** Сообщения и временную шкалу; версии кода и аргументы запуска —  
    нет, поэтому они зафиксированы в `report.json` и launch-аргументах.
    

## Известные грабли этой работы

| Симптом | Причина | Решение |
| --- | --- | --- |
| `AttributeError: 'dict' object has no attribute 'create_event_handlers'` | у `create_subscription` в rclpy 6.x `event_callbacks` — объект `QoSEventHandlerCallbacks`, не `dict`; `except TypeError` не спасает | события QoS не использовать: несовместимость печатают сами издатель и подписчик |
| `ros2 node list --no-daemon --spin-time 2` показывает только `/turtlesim` при живых нодах | медленный discovery в WSL | `--spin-time 6` |
| `test_flake8`: 3 × `W292 no newline at end of file` | редактор не дописал `\n` | побайтово `p.write_bytes(b + b'\n')`, чтобы не задеть BOM |
| `check_practice`: `Unexpected UTF-8 BOM` | VS Code сохранил `report.json` с BOM | `p.write_text(p.read_text(encoding='utf-8-sig'), encoding='utf-8')`; Files: Encoding → `utf8` |
| `check_practice`: «незакоммиченные пути в src» | файл `src` изменён после коммита из `report.commit`; отчётным коммитом не лечится | `git restore --source=<report.commit> -- <файл>` либо новый коммит реализации и перестановка `commit` |
| CI падает на `sha256sum -c` | пара `COURSE_KIT_URL`/`COURSE_KIT_SHA256` взята из чужого `ci.yml` | брать из `curl -fsS https://ros.lms.ci.nsu.ru/api/course-kit` |
| `Package 'course_bringup' not found` | пакет создан, но не собран и `install/` не источникован | `colcon build --packages-select ...` + `source install/setup.bash` |
| Recorder не пишет / пишет не туда | передан относительный `sensor_pose` | имя собирается `PythonExpression` (`/robot_a/sensor_pose`), `bag_dir` — аргумент launch |
| `[rosbag2_recorder] stdin is not a terminal device. Keyboard handling disabled.` | recorder внутри launch, без TTY | норма: пауза пробелом недоступна, запись идёт |
| Битый каталог записи после экспериментов | старый `evidence/pr05/bag` | `rm -rf evidence/pr05/bag` и добавить `evidence/pr05/bag/` в `.gitignore` |
| `History (Depth): UNKNOWN` в `topic info --verbose` | особенность вывода `ros2 topic info` в Jazzy | depth подтверждать в коде/тестах (`make_qos`), а не в этом выводе |

## Ограничения прогона (зафиксировать, если спросят)

*   `colcon test --packages-select course_bringup patrol` не запускался — использован `pytest` из  
    каталога пакета (как в ПР04).
    
*   Необязательный launch-тест `test_launch.py` (launch_testing) в чате не выполнялся и в сдачу не  
    вошёл; в CI turtlesim не поднимается (нет DISPLAY).
    
*   Replay снят одним запуском `bag play --loop` с override, а не двумя перезапусками плеера;  
    «до/после» различаются только профилем `echo`, данные одни.
    
*   Каталог `evidence/pr05/bag/` в git не попадает — в отчёте остаются `bag-metadata.yaml` и  
    вывод `ros2 bag info`.