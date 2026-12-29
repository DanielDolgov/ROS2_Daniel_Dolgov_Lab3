# ПР06 · Модель робота, tf2 и QoS преобразований: Xacro, `robot_state_publisher`, `/tf_static`

Практическая работа №6 курса «Робототехника (ROS 2)» (последняя в курсе).  
**Цель:** собрать параметризованную модель Ackermann-робота в URDF/Xacro, связать корпус, камеру,  
лидар и IMU в одном дереве tf2, показать на настоящем `/tf_static`, чем `transient local`  
отличается от `volatile`, и доказать корректность геометрии структурными проверками.
| Стадия | Что требуется | Подтверждающий артефакт |
| --- | --- | --- |
| 1 · Собрать | `robot_state_publisher` + развёрнутый Xacro, модель открывается в RViz, дерево связно; `/tf_static` — `reliable` + `transient local` | `model-check.txt`, `tf-tree-base.txt`, `tf-qos.txt`, `frames-fixed.pdf` |
| 2 · Сломать | в **отдельном коммите** `lidar_link` висит на `camera_link` вместо `base_link` при прежнем offset | `lidar-parent-defect.txt`, `defect-tests.txt`, `frames-defect.pdf` |
| 3 · Доказать | связь исправлена, `frames.md` фиксирует владельцев, `check_urdf` и тесты зелёные | `lidar-parent-fixed.txt`, `tests.txt`, `frames.md` |

Автопроверка `check_practice.py PR06` смотрит `src/**/*.urdf.xacro`,  
`evidence/pr06/{frames.md, model-check.txt, tf-qos.txt}` и заявления `public_tests_passed`,  
`defect_reproduced`, `defect_fixed`.

## Окружение

| Параметр | Значение |
| --- | --- |
| ОС / среда | WSL2, Ubuntu 24.04 (Noble), ROS 2 Jazzy (`/opt/ros/jazzy`) |
| `ROS_DOMAIN_ID` | `16` |
| Python / pytest | 3.12.3 / 7.4.4 |
| Инструменты | `xacro`, `check_urdf` (пакет `ros-jazzy-urdfdom`), `tf2_tools`, `tf2_ros`, `robot_state_publisher`, `graphviz` |
| Пакеты в стенде | новый `course_description`; рядом `patrol`, `turtle_bringup`, `course_bringup` |
| Ветка | `laba6` от `d1a80da` (merge `laba5`) |
| Коммиты | `b9e38d2` стадия 1 · `e1d28a9` ДЕФЕКТ · следующий — стадия 3 с артефактами · затем `ci.yml` · затем отчётный (его SHA идёт в форму сдачи) |

Команда окружения для каждого терминала:

```bash
cd ~/COURSE_3.1/Robotics && deactivate 2>/dev/null; true
source /opt/ros/jazzy/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=16
```

## Источник размеров и соглашение

`models/course_ackermann/model.sdf` из course kit — **только источник размеров**; плагины Gazebo в  
URDF не переносятся. Единицы СИ (м, кг, с), оси REP-103: `x` — вперёд, `y` — влево, `z` — вверх.  
`base_link` — центр колёсной базы на уровне земли, поэтому `z` центра колеса равен радиусу колеса.

## Дерево: 12 звеньев, 11 сочленений, корень `base_link`

```text
base_link
├── camera_link ──────────└── camera_optical_frame      (fixed)
├── lidar_link                                          (fixed)
├── imu_link                                            (fixed)
├── front_left_steering_link ──── front_left_wheel_link   (revolute z / continuous y)
├── front_right_steering_link ─── front_right_wheel_link  (revolute z / continuous y)
├── rear_left_wheel_link                                (continuous y)
└── rear_right_wheel_link                               (continuous y)
```

Четыре `fixed`-звена публикует `robot_state_publisher` → `/tf_static` сразу при старте.  
`continuous`/`revolute` попадут в `/tf` только при наличии `joint_states` — в обязательной части  
их никто не публикует, поэтому в `frames-fixed.pdf` колёс нет (по заданию это не требуется).

## Параметризация (`urdf/vehicle.urdf.xacro`)

Единственное место с числами — блок «Шасси»; вся геометрия выводится из `${...}`, магических чисел  
в теле макросов нет (это проверяется тестом).
| Свойство | Значение |  | Свойство | Значение |
| --- | --- | --- | --- | --- |
| `wheelbase` | 0.80 |  | `chassis_bottom_z` | `0.8·wheel_radius` = 0.096 |
| `track_width` | 0.62 |  | `chassis_z` | 0.196 |
| `wheel_radius` | 0.12 |  | `chassis_mass` | 4.000 |
| `wheel_width` | 0.06 |  | `lidar_x` / `lidar_z` | 0.28 / 0.3185 |
| `chassis_height` | 0.20 |  | `camera_x` / `camera_z` | 0.4450 / 0.2360 |
| `chassis_length` | `wheelbase + 0.06` = 0.86 |  | `imu_x` / `imu_z` | −0.1500 / 0.1960 |
| `chassis_width` | `track_width + 2·wheel_width` = 0.74 |  |  |  |

Макросы: `box_inertial`, `cylinder_inertial` (формулы однородного параллелепипеда и цилиндра →  
неравенство треугольника для главных моментов выполняется), `wheel`, `steering`,  
`fixed_box_sensor`, `fixed_cylinder_sensor`. `visual` и `collision` заданы раздельно,  
`camera_optical_frame` — чистый фрейм REP-103 (`rpy = −π/2 0 −π/2`, без геометрии и массы).

### Ожидаемые преобразования (`expected-offsets.txt`)

`python3 -m course_description.offsets <звенья>` разворачивает **тот же** Xacro и пересчитывает  
цепочку сочленений — поэтому числа в `frames.md`, `tf2_echo` и отчёте не могут разойтись:

```text
camera_link            fixed      camera_link_joint          x=0.4450 y=0.0000 z=0.2360
camera_optical_frame   fixed      camera_optical_joint       x=0.4450 y=0.0000 z=0.2360
lidar_link             fixed      lidar_link_joint           x=0.2800 y=0.0000 z=0.3185
imu_link               fixed      imu_link_joint             x=-0.1500 y=0.0000 z=0.1960
front_left_wheel_link  continuous front_left_wheel_joint     x=0.4000 y=0.3400 z=0.1200
rear_left_wheel_link   continuous rear_left_wheel_joint      x=-0.4000 y=0.3400 z=0.1200
```

Формулы: `x = ±wheelbase/2`; `|y| = track_width/2 + wheel_width/2 = 0.34`; `z` центра колеса  
`= wheel_radius`; `lidar_z = 0.8·wheel_radius + chassis_height + lidar_length/2`;  
`camera_x = chassis_length/2 + camera_length/2`; `imu_z = chassis_z`.  
Флаг `--defect lidar_link:camera_link` печатает арифметику стадии 2 **до** запуска ROS:  
`было x=0.2800 z=0.3185 → стало x=0.7250 z=0.5545`.

## Запуск

`launch/description.launch.py` — `robot_description` подаётся развёрнутым при старте:

```python
robot_description = ParameterValue(
    Command([FindExecutable(name='xacro'), ' ', xacro_file]), value_type=str)
Node(package='robot_state_publisher', executable='robot_state_publisher',
     name='robot_state_publisher', output='screen',
     parameters=[{'robot_description': robot_description}])
Node(package='rviz2', executable='rviz2', ...,
     condition=IfCondition(LaunchConfiguration('use_rviz')))     # use_rviz по умолчанию false
```

```bash
colcon build --symlink-install --packages-select course_description && source install/setup.bash
ros2 launch course_description description.launch.py use_rviz:=true 2>&1 | tee evidence/pr06/launch.log
```

В RViz — по порядку диагностики из задания: читать `Global Status` и статусы Displays, offset  
руками не менять, `Fixed Frame = base_link`. Ошибка при Fixed Frame `map`/`odom` ожидаема: их  
никто не публикует — это не дефект URDF.
**Перед каждым прогоном** — убедиться, что издатель `/tf_static` один (два дают «прыгающее»  
значение, которое RViz показывает, но не исправляет): Ctrl+C в окне launch, затем  
`pkill -f robot_state_publisher; pkill -f rviz2; ros2 daemon stop && ros2 daemon start`.

## Стадия 1 · Собрать

```text
$ ros2 run tf2_ros tf2_echo base_link lidar_link
At time 0.0
- Translation: [0.280, 0.000, 0.319]
- Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.000, 1.000]
exit=124        # принадлежит timeout: tf2_echo не завершается сам

$ ros2 topic echo /tf_static --once
4 преобразования: camera_link (0.445, 0, 0.236), camera_optical_frame (frame_id: camera_link),
imu_link (-0.15, 0, 0.196), lidar_link (0.28, 0, 0.3185)
```

`view_frames` (в Jazzy файл создаётся с меткой времени → переименован в `frames-fixed.pdf`):

```text
camera_link:          parent: 'base_link'      lidar_link:  parent: 'base_link'
camera_optical_frame: parent: 'camera_link'    imu_link:    parent: 'base_link'
  broadcaster: 'default_authority', most_recent_transform: 0.000000, buffer_length: 0.000
```

### QoS преобразований (`tf-qos.txt`)

```text
## topic info /tf_static
Publisher count: 1     Node name: robot_state_publisher
  Reliability: RELIABLE        Durability: TRANSIENT_LOCAL
## echo transient_local      → преобразования напечатаны, exit=0
## echo volatile             → ничего,                           exit=124
## topic info /tf
  Reliability: RELIABLE        Durability: VOLATILE
```

Вывод: фиксированные звенья задаются описанием модели и во времени не меняются, поэтому издателю  
выгодно хранить последнее сообщение (`depth 1`) и отдавать его подключившимся позже. Меняющиеся  
преобразования на `/tf` стареют: прошлое сообщение бессмысленно, история не отдаётся, а запрос  
преобразования вне буфера (~10 с) даёт `ExtrapolationException`. Профиль нужно задавать явно  
(`--qos-durability`/`--qos-reliability`): без флагов `echo` подбирает QoS под издателя и разницы  
не показать.

## Стадия 2 · Сломать — неверный parent

Правка одна (побайтово, чтобы не задеть BOM), отдельный коммит `e1d28a9` — 1 файл, 1 строка:

```xml
<xacro:fixed_cylinder_sensor name="lidar_link" parent="camera_link"
```

```text
check_urdf /tmp/vehicle.urdf   → exit=0, "root Link: base_link has 6 child(ren)"   # было 7
offsets lidar_link             → x=0.7250 y=0.0000 z=0.5545
pytest test -v                 → 2 failed, 13 passed, 1 skipped
  FAILED test_sensor_parents_match_contract
  FAILED test_sensor_absolute_positions
tf2_echo base_link  lidar_link → Translation: [0.725, 0.000, 0.554]
tf2_echo camera_link lidar_link→ прежний offset 0.280, 0.000, 0.319  (связь жива)
```

**Соль стадии:** `check_urdf` остаётся зелёным — дерево по-прежнему связно и ациклично, единственное  
видимое отличие у корня на одного ребёнка меньше. Ошибка только геометрическая: `0.725 = camera_x 0.4450 + lidar_x 0.28`, `0.5545 = camera_z 0.2360 + lidar_z 0.3185` — offset прибавился  
к позиции нового родителя. Владелец преобразования при этом прежний (`Publisher count: 1`), так что  
ни профили QoS, ни признаки двух издателей об ошибке не сообщают.

## Стадия 3 · Доказать — тот же тест после возврата `base_link`

```text
check_urdf /tmp/vehicle.urdf  → exit=0, "root Link: base_link has 7 child(ren)"
pytest test -v                → 15 passed, 1 skipped        # включая ранее упавшие два
tf2_echo base_link lidar_link → Translation: [0.280, 0.000, 0.319]   # = frames.md
view_frames                   → одно дерево, корень base_link
```

`defect-tests.txt` остаётся в репозитории как доказательство стадии 2; `frames.md` — таблица  
`сочленение | parent → child | ожидаемое xyz | rpy | кто публикует` для четырёх `fixed`-связей,  
шести подвижных, и таблица «норма / дефект / исправлено» с `0.280, 0, 0.319` ↔ `0.725, 0, 0.554`.

## Тесты (`test/test_vehicle_model.py`)

Xacro разворачивается в fixture, дальше — структура и геометрия, пересчитанная независимо:
`test_tree_is_connected_and_acyclic` (один корень, у звена один родитель, все 12 достижимы),  
`test_sensor_parents_match_contract`, `test_sensor_joints_are_fixed`,  
`test_sensor_absolute_positions` (пересчёт цепочки матрицами поворота),  
`test_camera_points_forward`, `test_camera_optical_frame_rotation`,  
`test_wheels_touch_ground_and_match_track`, `test_steering_is_revolute_about_z`,  
`test_links_have_visual_collision_inertial`, `test_inertia_is_physically_possible`  
(неравенство треугольника), `test_wheel_inertia_matches_cylinder` (`izz = m r²/2`),  
`test_dimensions_are_parameterized` (нет литералов в геометрии макросов),  
`test_required_properties_defined`.
Итог: `15 passed, 1 skipped` (SKIPPED — только шаблонный `test_copyright`);  
`model-check.txt`: `check_urdf exit=0`, `colcon test` без `[ with test failures ]`.

## Отчёт и сдача

`evidence/pr06/report.json`: `schema_version`, `practice_id: "PR06"`, `commit` (SHA коммита  
реализации), `course_kit{version, archive_sha256}` из `curl -fsS https://ros.lms.ci.nsu.ru/api/course-kit`, `commands[]`, `tests[]`,  
`defect{reproducer, root_cause, proof_after}`, `claims{public_tests_passed, defect_reproduced, defect_fixed}`, `time{...}`, `ai_used: true`.

```bash
xacro src/course_description/urdf/vehicle.urdf.xacro > /tmp/vehicle.urdf
check_urdf /tmp/vehicle.urdf
python3 .course-kit/v1/tools/check_practice.py PR06 --submission .    # «контракт evidence выполнен»

# стадия 1 / дефект / стадия 3 — три коммита, артефакты уезжают в стадию 3
git add .github/workflows/ci.yml AI_USAGE.md evidence/pr06
git restore --staged evidence/pr06/report.json
git commit -m "PR06: CI, артефакты tf-qos/frames/model-check, финальная реализация"
git rev-parse HEAD                       # -> report.json поле "commit"
python3 -c "import pathlib;p=pathlib.Path('evidence/pr06/report.json');p.write_text(p.read_text(encoding='utf-8-sig'),encoding='utf-8')"
python3 -m json.tool evidence/pr06/report.json > /dev/null && echo "json ок"
git add evidence/pr06/report.json && git commit -m "PR06: report.commit + evidence"
git rev-parse HEAD && git push
```

После вставки SHA — никаких `--amend`/`rebase`. Красные прогоны на промежуточных коммитах  
(в том числе на `e1d28a9`, где 2 теста падают по замыслу) игнорируются: в сдачу идёт зелёный  
прогон на последнем коммите, и его SHA + SHA последнего коммита ветки указываются в форме.

## Вопросы на защите — ответы по этим артефактам

1.  **Почему** `/tf_static` **— TRANSIENT_LOCAL, а** `/tf` **— VOLATILE?** Фиксированные звенья не меняются  
    → издатель хранит последнее сообщение и отдаёт его поздним (`exit=0` против `exit=124`).  
    Одометрия и подвижные звенья стареют → историю не отдают.
    
2.  **Почему** `echo` **без флагов разницы не показывает?** Он подбирает QoS под издателя, сам становясь  
    `transient_local`.
    
3.  **Почему** `check_urdf` **не поймал дефект?** Он проверяет разбор и структуру (один корень, нет  
    циклов), а не смысл; при неверном родителе меняется лишь число детей у корня (7 → 6), код — 0.
    
4.  **Почему лидар есть в** `/tf_static`**, а колёс нет?** `fixed` публикует `publishFixedTransforms`  
    сразу; `continuous`/`revolute` требуют `joint_states`.
    
5.  **Кто владелец** `base_link → lidar_link`**?** Единственный — `robot_state_publisher`  
    (`Publisher count: 1`); второй экземпляр launch убивается перед прогоном.
    
6.  **Что за** `camera_optical_frame`**?** REP-103 для камеры: `z` вперёд, `x` вправо, `y` вниз;  
    `rpy(−π/2, 0, −π/2)`, а кватернион `(0.5, −0.5, 0.5, −0.5)` — тот же поворот, что и `−q`.
    
7.  `tf2_echo` **vs** `transform(...)`**.** Преобразование отвечает на направленный вопрос  
    `p^target = T(target ← source, t) · p^source`; в коде безопаснее типизированный `transform(...)`,  
    запрос вне буфера (~10 с) даёт `ExtrapolationException`.
    

## Известные грабли этой работы

| Симптом | Причина | Решение |
| --- | --- | --- |
| `E: Unable to locate package ros-jazzy-urdfdom-tools` → apt exit 100 | такого пакета в Jazzy нет, `check_urdf` принадлежит `ros-jazzy-urdfdom` | `dpkg -S $(which check_urdf)`, `apt-cache policy <имя>` |
| `ModuleNotFoundError: No module named 'turtlesim'` в CI | базовый образ `ros:jazzy` без turtlesim, а тесты `patrol`/`course_bringup` его импортируют | добавить `ros-jazzy-turtlesim` в apt-список CI |
| В логе apt: `Setting up ...`, затем `Error: exit code 1` | `container:`-job не выполняет `ENTRYPOINT` образа → `/opt/ros/jazzy/bin` не в PATH, и `which xacro check_urdf` падает **после** успешной установки | в apt-шаге оставляем только `apt-get`; `which` — в шаг после `source setup.bash` (или абсолютный путь) |
| `check_urdf` в CI грепается не так | в Jazzy вывод — `root Link: base_link has N child(ren)`, а не `root link: ..., N joints, N links` | `grep -q 'root Link: base_link has 7 child'` |
| `test_flake8`: 4 × `W292 no newline at end of file` | вёрстка чата/редактор съели финальный `\n` | побайтово `p.write_bytes(b + b'\n')` — BOM не трогается |
| `pep257`: `D403` (докстринг со строчной `z`/`visual`), `D213` | саммари многострочного докстринга должно начинаться со 2-й строки | докстринг однострочный, пояснение — в `#`-комментарий |
| `ValueError: could not convert string to float: ''` в тесте | масса в URDF — атрибут: `<mass value="4.000"/>`, а не текст элемента (как в SDF) | читать `inertial.find('mass').get('value')` |
| `mv: cannot stat 'frames.pdf'` | `view_frames` в Jazzy пишет `frames_<дата>_<время>.pdf` | `mv -f "$(ls -1t frames_*.pdf | head -1)" …`; снимать во временном каталоге |
| `Failed to execute command dot` | нет graphviz | `sudo apt install -y graphviz` |
| `pkill -f robot_state_publisher` в окне launch не остановил стенд | launch держит передний план, `pkill` убивает только ноду | Ctrl+C (SIGINT) в окне launch, `pkill` — в другом терминале |
| `exit=124` у `tf2_echo` | его убил `timeout`, сам он не завершается | признак успеха — напечатанный `Translation`; `0` против `124` значим только для пары `echo` с durability |
| `RTPS_TRANSPORT_SHM Error ... open_and_lock_file failed` | косметика Fast DDS в WSL (SHM-порт) | игнорировать: discovery и данные проходят |
| `check_practice`: «неожиданные пути» / BOM в JSON | файл `src` изменён после `report.commit`; VS Code пишет BOM | `git restore --source=<report.commit> -- <файл>` + новый коммит реализации; Files: Encoding → `utf8` |

## Ограничения прогона (честно зафиксировать)

*   Тест сверки размеров с SDF (`test_sdf_geometry.py`) не создавался — пункт «Дополнительно»;  
    поэтому из `report.json` упоминание `test_key_dimensions_come_from_sdf` исключено.
    
*   Колёса в `/tf` не снимались: `joint_states` не публиковался (по заданию не требуется),  
    `frames.md` описывает обязательный случай.
    
*   `colcon test` запускался только для `course_description`; `offsets.py` — вспомогательный модуль  
    для снятия ожидаемых преобразований, не требование задания.