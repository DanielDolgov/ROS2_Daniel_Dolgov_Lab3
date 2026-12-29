# ПР04 · Нода `patrol` на параметрах: проверка значений до применения и пересоздание таймера

Практическая работа №4 курса «Робототехника (ROS 2)».  
**Цель:** менять параметры работающей ноды и отклонять недопустимую частоту **без разрушения**  
**активного состояния**.
| Стадия | Что требуется | Подтверждающий артефакт |
| --- | --- | --- |
| 1 · Собрать | параметры `linear_speed`, `turn_rate`, `publish_hz` управляют командой и таймером | `tests.txt`, `run-fixed.txt`, `parameters.md` |
| 2 · Сломать | проверка частоты временно отключена: значение `0` даёт воспроизводимый отказ | `run-defect.txt`, `tests-defect.txt` |
| 3 · Доказать | ноль отклонён, старая частота сохранена; допустимое значение меняет поток | `tests-restored.txt`, `parameters.md`, `report.json` |

Автопроверка: `check_practice.py PR04` проверяет файлы манифеста и заявления  
`public_tests_passed`, `defect_reproduced`, `defect_fixed`.

## Окружение

| Параметр | Значение |
| --- | --- |
| ОС / среда | WSL2, Ubuntu 24.04 (Noble) |
| Дистрибутив ROS | ROS 2 Jazzy (`/opt/ros/jazzy`) |
| `ROS_DOMAIN_ID` | `16` (`printenv ROS_DOMAIN_ID` → `16`) |
| Python / pytest | 3.12.3 / 7.4.4 |
| Тип позы | `turtlesim/msg/Pose` (`ros2 topic type /turtle1/pose`, проверено в ПР03) |
| Пакеты | `patrol` (из ПР03, переписан), `turtle_bringup` (из ПР02, только используется) |
| Ветка / коммиты | `laba4`; рабочее состояние `1b7af4b` → дефект `d0c5ed6` → возврат `a5f1bf2`; реализация `8c074ce`, отчёт `90518d8` |

Команда окружения для каждого терминала:

```bash
cd ~/COURSE_3.1/Robotics && source /opt/ros/jazzy/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=16
deactivate 2>/dev/null; true          # в .venv не видно ROS-линтеров
```

## Контракт параметров

| Параметр | Значение по умолчанию | Допустимый диапазон | Что делает |
| --- | --- | --- | --- |
| `linear_speed` | `0.5` м/с | `0 … 1` | `Twist.linear.x` |
| `turn_rate` | `0.3` рад/с | `−1 … 1` | `Twist.angular.z` |
| `publish_hz` | `10.0` Гц | `1 … 30` | период таймера `1 / publish_hz` |

Требования задания: проверяется вход **до** изменения таймера и активного состояния; при  
допустимой смене частоты таймер **пересоздаётся**, прежний останавливается, двух работающих  
таймеров не остаётся.

## Что собрано

```text
src/patrol/
├── package.xml             # зависимости не менялись (rclpy, geometry_msgs, turtlesim)
├── patrol/patrol.py        # переписан: параметры + валидация + пересоздание таймера
└── test/
    └── test_patrol.py      # переписан: 11 тестов (чистые функции + живая нода)
evidence/pr04/
├── parameters.md           # реальные команды и вывод (обязательно)
├── tests.txt               # зелёный pytest: 13 passed, 1 skipped
├── tests-defect.txt        # дефект: 6 failed, 5 passed
├── tests-restored.txt      # возврат проверки: 11 passed
├── run-defect.txt          # traceback ZeroDivisionError из терминала ноды
├── run-fixed.txt           # лог «отклонено / таймер пересоздан»
└── report.json             # отчёт (обязательно)
```

### `patrol/patrol.py` — устройство

Порядок кортежей в `LIMITS` = порядок проверки, чтобы сообщение об ошибке было детерминированным:

```python
LIMITS = (
    ('publish_hz', 1.0, 30.0),
    ('linear_speed', 0.0, 1.0),
    ('turn_rate', -1.0, 1.0),
)
```

Чистые функции (тестируются без ROS): `check_value(name, value, low, high) -> (ok, причина)`,  
`validate_values(publish_hz, linear_speed, turn_rate) -> (ok, reason)`,  
`timer_period_for(publish_hz)` (при недопустимом — `ValueError`, иначе `1.0 / float(publish_hz)`),  
`choose_command(pose, linear_speed, turn_rate)` (нет позы → пустой `Twist`).
В конструкторе — подписка на `/turtle1/pose` (QoS 10), издатель `Twist` на относительный `cmd_vel`  
(QoS 10), три параметра и два колбэка:

```python
self.add_on_set_parameters_callback(self.validate)       # отклоняет недопустимое
self.add_post_set_parameters_callback(self.apply)        # пересоздаёт таймер
```

```python
def apply(self, _infos):
    old_hz = self.publish_hz
    # ...читаем фактические значения параметров...
    if self.publish_hz != old_hz:
        self.timer.cancel()
        self.destroy_timer(self.timer)
        self.timer = self.create_timer(1.0 / self.publish_hz, self.tick)   # строка 156
        self.get_logger().info('таймер пересоздан: период %.4f с (%.1f Гц)' % (...))
```

Недопустимые значения, переданные при запуске (`--ros-args -p ...`), отсекаются отдельно:  
`raise ValueError('недопустимые параметры при запуске: %s' % reason)` — то есть нода не стартует  
в битом состоянии.

### `test/test_patrol.py` — 11 тестов

Чистые функции: `test_no_pose_yields_zero_command`, `test_pose_yields_parameter_command`,  
`test_normal_change_10_to_5_hz` (`timer_period_for(10.0) == 0.1`, `timer_period_for(5.0) == 0.2`),  
`test_rejects_zero`, `test_rejects_negative`, `test_rejects_nan`,  
`test_rejects_infinity_and_out_of_range` (`inf`, `30.5`, `hz 0.5`, `speed 1.5`, `turn 1.5`),  
`test_range_boundaries_are_inclusive` (границы включительно),  
`test_validation_does_not_change_input`.
Живая нода (фикстура `patrol_node`: `rclpy.init()` если `not rclpy.ok()`, `Patrol()` без `spin`,  
`destroy_node()` в финале):

```python
result = patrol_node.set_parameters_atomically([Parameter('publish_hz', value=0.0)])
assert not result.successful
assert patrol_node.timer is old_timer          # активное состояние не тронуто
assert patrol_node.publish_hz == pytest.approx(10.0)
assert not patrol_node.timer.is_canceled()
```

и `test_valid_hz_recreates_single_timer`: `5.0` → `result.successful`, `timer is not old_timer`,  
`publish_hz ≈ 5.0`, прежний таймер уничтожен — второго таймера нет.

## Сборка и тесты

```bash
colcon build --symlink-install --packages-select patrol
source install/setup.bash
cd src/patrol && python3 -m pytest test -v 2>&1 | tee ../../evidence/pr04/tests.txt && cd ../..
```

Фактические прогоны:
| Прогон | Результат |
| --- | --- |
| после правок стиля | `13 passed, 1 skipped` (SKIPPED — `test_copyright`, шаблон пакета) |
| дефектное состояние, `pytest test/test_patrol.py` | `6 failed, 5 passed` |
| возврат проверки, тесты не правились | `11 passed in 0.72s` |

Сборка: `Finished <<< patrol [4.06s] … Summary: 1 package finished [4.51s]` (аналогично 3.58/4.20/4.27 с).  
В PR04 `colcon test` не запускался — только pytest из каталога пакета.

## Стенд: три терминала

| Окно | Команда |
| --- | --- |
| A | `ros2 launch turtle_bringup sim.launch.py` |
| B | `ros2 run patrol patrol 2>&1 | tee evidence/pr04/run-fixed.txt` |
| C | `ros2 param get/set/dump`, `ros2 node list --no-daemon --spin-time 2`, `ros2 topic info … --verbose`, `ros2 service call /clear …`, `ros2 action list -t` |

Лог ноды (B) — отклонения и пересоздание видны прямо в нём:

```text
[INFO] [patrol]: patrol: 0.50 м/с, 0.30 рад/с, 10.0 Гц
[WARN] [patrol]: отклонено: publish_hz: 0 вне диапазона [1, 30]
[INFO] [patrol]: таймер пересоздан: период 0.2000 с (5.0 Гц)
[WARN] [patrol]: отклонено: publish_hz: -2 вне диапазона [1, 30]
[WARN] [patrol]: отклонено: publish_hz: nan не является конечным числом
[WARN] [patrol]: отклонено: linear_speed: 2 вне диапазона [0, 1]
```

## Стадия 1 · Собрать

```text
ros2 param get /patrol publish_hz      → Double value is: 10.0
ros2 param set /patrol publish_hz 5.0  → Set parameter successful
ros2 param get /patrol publish_hz      → Double value is: 5.0
ros2 param set /patrol turn_rate -0.4  → Set parameter successful
ros2 param dump /patrol                →
  /patrol:
    ros__parameters:
      linear_speed: 0.5
      publish_hz: 5.0
      start_type_description_service: true
      turn_rate: -0.4
      use_sim_time: false
```

`linear_speed` и `turn_rate` меняются на месте, таймер при этом не трогается — пересоздание  
происходит только при изменении `publish_hz`.

## Стадия 2 · Сломать (проверка частоты отключена)

Правка ровно в две строки в `validate_values`, в отдельном коммите `d0c5ed6`, больше ничего:

```python
    for name, low, high in LIMITS:
        if name == 'publish_hz':      # ВРЕМЕННО - проверка частоты отключена
            continue
```

`ros2 param set /patrol publish_hz 0.0` роняет ноду:

```text
  File ".../rclpy/parameter_service.py", line 117, in _set_parameters_callback
    result = node.set_parameters_atomically([param])
  File ".../build/patrol/patrol/patrol.py", line 156, in apply
    self.timer = self.create_timer(1.0 / self.publish_hz, self.tick)
ZeroDivisionError: float division by zero
[ros2run]: Process exited with failure 1
```

В `tests-defect.txt` — 6 падений: пять `assert not True` (валидатор больше не отклоняет) и  
`test_zero_hz_rejected_without_touching_timer` с тем же `ZeroDivisionError`.
**Вывод для отчёта.** К моменту деления `timer.cancel()` и `destroy_timer()` уже выполнены, поэтому  
активное состояние разрушается дважды: таймер потерян и процесс мёртв. Отсюда правило — проверку  
надо делать **до любых** изменений состояния (колбэк `validate`, а не `apply`).
Возврат — `git checkout HEAD~1 -- src/patrol/patrol/patrol.py` (`grep -n 'ВРЕМЕННО'` пусто,  
коммит `1 file changed, 2 deletions(-)`), код совпадает с `1b7af4b` байт в байт.

## Стадия 3 · Доказать

```text
ros2 param set /patrol publish_hz 0.0   → Setting parameter failed: publish_hz: 0 вне диапазона [1, 30]
ros2 param get /patrol publish_hz       → Double value is: 10.0     # старая частота сохранена
ros2 param set /patrol publish_hz -2.0  → Setting parameter failed: publish_hz: -2 вне диапазона [1, 30]
ros2 param set /patrol publish_hz .nan  → Setting parameter failed: publish_hz: nan не является конечным числом
ros2 param set /patrol linear_speed 2.0 → Setting parameter failed: linear_speed: 2 вне диапазона [0, 1]
ros2 node list --no-daemon --spin-time 2 → /patrol  /turtlesim      # нода жива
pytest test/test_patrol.py               → 11 passed                # тесты не правились
```

Отклонение работает и «в обход» CLI — напрямую через сервис параметров:

```bash
ros2 service call /patrol/set_parameters rcl_interfaces/srv/SetParameters \
  "{parameters: [{name: publish_hz, value: {type: 3, double_value: 0.0}}]}" --timeout 5
```

## Готовые сервис и действие (по лекции)

| Проверка | Вывод |
| --- | --- |
| `ros2 service list -t | grep -E 'clear|reset'` | `/clear [std_srvs/srv/Empty]`, `/reset [std_srvs/srv/Empty]` |
| `ros2 service call /clear std_srvs/srv/Empty '{}'` | `std_srvs.srv.Empty_Response()` — вызван успешно |
| `ros2 topic echo /turtle1/pose --once` до и после | байт в байт: `x: 5.544444561004639, y: 5.544444561004639, theta: 0.0, velocities 0.0` |
| `ros2 action list -t` | `/turtle1/rotate_absolute [turtlesim/action/RotateAbsolute]` |
| `ros2 action info /turtle1/rotate_absolute` | `Action clients: 0`, `Action servers: 1 → /turtlesim` |
| `ros2 interface show turtlesim/action/RotateAbsolute` | goal `float32 theta` / result `float32 delta` / feedback `float32 remaining` |

**Отличие запроса (service) от цели (action)** в два предложения: сервис — это однократный запрос с  
известным быстрым ответом: вызвали `/clear`, получили пустой ответ, действие окончено. Действие —  
это длительная цель, у которой есть прогресс (`feedback: remaining`) и результат (`delta`), которые  
клиент наблюдает, а не одно сообщение ответа.

## Ограничения прогона (честно зафиксировано в `parameters.md`/`report.json`)

*   `timeout 5/10 ros2 topic hz /turtle1/cmd_vel` напечатал **пустоту**: в этом прогоне `patrol`  
    публиковал в относительный `cmd_vel` (то есть `/cmd_vel`), и `ros2 topic info /turtle1/cmd_vel --verbose` показал `Publisher count: 0`, `Subscription count: 1 (turtlesim)`. Прямое измерение  
    потока «10 → 5 Гц» в артефактах отсутствует; смена частоты подтверждена параметром  
    (`publish_hz: 5.0`), логом `таймер пересоздан: период 0.2000 с (5.0 Гц)` и тестом  
    `test_valid_hz_recreates_single_timer`. Для замера нужно `ros2 run patrol patrol --ros-args -r cmd_vel:=/turtle1/cmd_vel` (механизм разобран в ПР03).
    
*   `ros2 action send_goal /turtle1/rotate_absolute … '{theta: 1.57}'` не выполнялся; зафиксированы  
    только тип и структура цели. С `'{target_angle: 1.57}'` — `AttributeError: 'RotateAbsolute_Goal' object has no attribute 'target_angle'`, правильное поле `theta`.
    
*   `/clear` подтверждён как успешный вызов; «след исчез» не наблюдалось, потому что черепаха в этом  
    прогоне не рисовала траекторию.
    

## Отчёт и сдача

`evidence/pr04/report.json`: `schema_version`, `practice_id`, `commit` =  
`8c074ce289601d80a4a4812b38bed4d8700735df`, `course_kit{version, archive_sha256}` (пара из  
`curl -fsS https://ros.lms.ci.nsu.ru/api/course-kit`), `commands[]` (22 команды), `tests[]`  
(10 записей, все `passed`), `defect{reproducer, root_cause, proof_after}`,  
`claims{public_tests_passed: true, defect_reproduced: true, defect_fixed: true}`,  
`time{contact_academic_hours, self_study_hours}`, `ai_used: true`.

```bash
python3 -m json.tool evidence/pr04/report.json > /dev/null && echo "report.json ok"
python3 .course-kit/v1/tools/check_practice.py PR04 --submission .    # «автопроверка успешна»

git add src/patrol evidence/pr04 AI_USAGE.md .github/workflows/ci.yml .gitignore
git commit -m "PR04: patrol на параметрах, проверка значений до применения, пересоздание таймера"
git rev-parse HEAD           # 8c074ce… -> в report.json поле "commit"
git add evidence/pr04/report.json
git commit -m "PR04: report + evidence"    # 90518d8… -> SHA в форму сдачи
git push -u origin laba4
```

После вставки SHA — никаких `--amend`/`rebase`. CI: тот же `.github/workflows/ci.yml`, образ  
`ros:jazzy`, пара `COURSE_KIT_URL`/`COURSE_KIT_SHA256` из API, шаги: сборка → pytest из каталога  
пакета → загрузка комплекта с `sha256sum -c` → `check_practice.py PR04`.

## Вопросы на защите — ответы по этим артефактам

1.  **Где именно проверять параметр?** В `add_on_set_parameters_callback` (отказ до изменения  
    состояния), применение — в `add_post_set_parameters_callback`. Иначе часть состояния уже изменена.
    
2.  **Почему нельзя «просто поменять период»?** У rclpy-таймера нет смены периода: старый нужно  
    `cancel()` + `destroy_timer()` и создать новый, иначе остаются два источника команд.
    
3.  **Что даёт** `validate_values` **отдельно от ноды?** Проверку границ, NaN, inf и включительность  
    границ можно тестировать без ROS — это пять из одиннадцати тестов.
    
4.  **Почему** `0` **опасен именно как значение?** Он формально «число», но `1/0` — `ZeroDivisionError`;  
    проверка на конечность и на нижнюю границу `1.0` отсекает его до деления.
    
5.  **Как параметр долетает до ноды извне?** Через сервис `/patrol/set_parameters`  
    (`rcl_interfaces/srv/SetParameters`), `type: 3` = double — его и повторяет `ros2 param set`.
    
6.  **Service vs Action.** См. формулировку выше: `/clear` — запрос-ответ, `rotate_absolute` — цель  
    с `feedback` и `result`.
    

## Известные грабли этой работы

| Симптом | Причина | Решение |
| --- | --- | --- |
| `test_flake8`: `I100 / I101` — «Import statements are in the wrong order» | порядок импортов в `patrol.py` и `test_patrol.py` (в т.ч. `SetParametersResult` до `rclpy`, имена в `from patrol.patrol import (...)` по алфавиту) | расставить по алфавиту внутри группы |
| `W292 no newline at end of file` | редактор не дописал `\n` | побайтово `p.write_bytes(b + b'\n')`, чтобы не задеть BOM |
| `check_practice`: `Unexpected UTF-8 BOM (decode using utf-8-sig)` | VS Code сохранил `report.json` с BOM | `p.write_text(p.read_text(encoding='utf-8-sig'), encoding='utf-8')`; Files: Encoding → `utf8` |
| `check_practice`: «неожиданные пути: src/patrol/test/test_patrol.py» | файл `src` изменён после коммита из `report.commit` | `git restore --source=8c074ce -- src/patrol/test/test_patrol.py` и новый коммит реализации, либо этот же коммит до отчёта |
| pytest из корня падает на линтерах | `ament_flake8` сканирует `build/` | `cd src/patrol && python3 -m pytest test -v` |
| `AttributeError: 'RotateAbsolute_Goal' object has no attribute 'target_angle'` | угаданное поле цели | `ros2 interface show turtlesim/action/RotateAbsolute` → поле `theta` |
| `ros2 topic hz /turtle1/cmd_vel` пусто | относительное имя топика издателя (см. ПР03) | `-r cmd_vel:=/turtle1/cmd_vel`, затем замер |
| В коммит попали `__pycache__/*.pyc`, `log/` | нет правил в `.gitignore` | `__pycache__/`, `*.pyc`, `.pytest_cache/`, `log/`; `git rm --cached` |
| Два работающих таймера после смены частоты | `create_timer` без `cancel()`/`destroy_timer()` | уничтожать старый таймер в `apply` |