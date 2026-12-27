# character

Персонаж от третьего лица с камерой: библиотека C++23 без графической библиотеки и без ввода.
Подключается сабмодулом: проект-хозяин предоставляет `osgMath` (цель CMake; в нём должен быть заголовок
`<osg/mathCompat.h>` — дополнения к osgMath, единый для проектов) и сам читает клавиатуру
и мышь, рисует модель своим рендерером.

## Что внутри

| Слой | Файлы | Зависит от |
|---|---|---|
| Решатель камеры | `camera/` — `CameraRig`, `ScalarTransition`, `CameraAngles`, `Collision` | osgMath, включая `<osg/mathCompat.h>` |
| Персонаж и оружие | `include/character/Character.h`, `WeaponModel.h`, `Frame.h`; `src/` | решатель (только `mathCompat.h`) |
| Модель как данные | `include/character/ModelParts.h` | — |
| Фасад | `include/character/Player.h` | всё выше |

Всё лежит в `namespace character`.

- **`CameraRig`** — механизм перемещения камеры: первый и третий вид с прицеливанием, орбитальная камера,
  независимая свободная камера, поездка в позу от панели. Ничего не знает о вводе и отрисовке:
  `CameraInput` (поза головы, цели, шаг времени, проверка препятствий `CollisionCast`) → `CameraOutput`
  (поза, поле зрения, `hide_body`, `weapon_fov`).
- **`Character`** — человек из параллелепипедов (рост 1,8 м): ходьба, поворот головы, позы головы и рамок
  тела, правой руки и ружья. `WeaponModel` — оружие от первого лица и смещение камеры к его прицелу.
- **`ModelParts`** — таблица частей модели (центр, размер, материал) и цвета: отрисовка остаётся
  приложению, бэкенд только переводит пиксели скина в треугольники.
- **`Player`** — логика кадра между ними: выбор вида и свободной камеры, поворот головы мышью, перенос
  ружья, телепорт, ходьба относительно камеры, шаг решателя.
- **`Locomotion`** — скорость передвижения в полярных координатах (радиус — скорость, угол — азимут):
  шаг, бег и спринт (`Gait`), набор и сброс скорости с ускорением, разворот с ограниченной угловой
  скоростью; `PlayerInput::gait` выбирает походку.
  ```cpp
  character::PlayerConfig config;
  std::expected<character::Player, character::ConfigError> created = character::Player::create(config);
  character::Player& player = *created;
  player.set_floor_height(floor_y);

  // каждый кадр
  character::PlayerInput input;
  input.dt = dt;
  input.move_forward = ...;  input.look_dx = mouse_dx;  input.cast = scene_cast;
  const character::PlayerOutput output = player.update(input);   // pose, fovy, hide_body, weapon_fov
  ```

## Оси и единицы

X — вперёд, Y — вверх, Z — вправо; метры, секунды, радианы (поля зрения и углы в `CameraConfig` — в градусах).
Поза — `osg::Matrixd`: в строках поворота лежат оси (вперёд, вверх, вправо), в переносе — точка камеры.
Пол — квадрат со стороной `2 * Character::floor_half_size` вокруг начала координат.

## Подключение

```cmake
add_subdirectory(osgMath)          # цель osgMath должна существовать до модуля
add_subdirectory(character)        # цели: character_core, character_tests (CHARACTER_BUILD_TESTS)
target_link_libraries(my_app PRIVATE character_core)
```

Отдельная сборка репозитория (тесты): `osgMath` берётся из соседнего каталога, путь можно задать
`-DCHARACTER_OSGMATH_DIR=...`.

```bash
cmake -S . -B build -G "Visual Studio 18 2026" -A x64
cmake --build build --config Debug
ctest --test-dir build -C Debug --output-on-failure
```

## Требования к файлам решателя камеры

Ко всем файлам `camera/` (`CameraSolver`), а также к `osg/mathCompat.h` в `osgMath`
(английский и ASCII):

1. Все комментарии на английском.
2. Содержимое файла — только ASCII 0x00–0x7F (комментарии, строки, идентификаторы, пробелы).
3. Файлы в кодировке UTF-8 (при правиле 2 — просто без байтов больше 0x7F).
4. Проверять перед каждым коммитом.

Проверяется автоматически тестом `SourceEncoding.CameraSolverIsAscii`. В остальных файлах
модуля комментарии на русском.

## Сторонний код

| Библиотека | Назначение | Лицензия |
|---|---|---|
| osgMath | математика (`osg::Vec3d`, `osg::Quatd`, `osg::Matrixd`), подмножество OpenSceneGraph; приходит из проекта-хозяина | OpenSceneGraph Public License (OSGPL) 0.0 |
| Google Test | тесты, скачивается CMake | BSD-3-Clause |
