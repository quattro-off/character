// Фасад Player: логика кадра между персонажем, оружием и решателем камеры. Без raylib и ввода:
// ввод - числа и флаги, сверяется поведение персонажа и поза камеры.

#include "character/Player.h"
#include "character/ModelParts.h"
#include "Collision.h"

#include "testUtils.h"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <utility>

namespace
{
    constexpr double    kDt = 1.0 / 60.0;
    constexpr double    kSensitivity = 0.0025;    // рад на пиксель, по умолчанию
    constexpr int       kSettleFrames = 600;      // 10 с: хватает любому переходу завершиться

    // Игрок по умолчанию. Неверная конфигурация - провал теста.
    Player      makePlayer(const PlayerConfig& _config = PlayerConfig{})
    {
        std::expected<Player, ConfigError> created = Player::create(_config);
        if (created.has_value())
            return std::move(*created);

        ADD_FAILURE() << "configuration rejected: " << created.error().field << " " << created.error().reason;
        return std::move(*Player::create(PlayerConfig{}));
    }

    // Один кадр.
    PlayerOutput   step(Player& _player, const PlayerInput& _input = PlayerInput{})
    {
        PlayerInput input = _input;
        input.dt = kDt;
        return _player.update(input);
    }

    // Кадры без ввода: переходы завершаются, камера стоит в связанном виде.
    PlayerOutput   idle(Player& _player, int _frames = kSettleFrames)
    {
        PlayerOutput output = _player.output();
        for (int i = 0; i < _frames; ++i)
            output = step(_player);
        return output;
    }

    // Выбрать вид и дать переходу завершиться.
    PlayerOutput   settle(Player& _player, ViewMode _view)
    {
        PlayerInput input;
        input.view = _view;
        step(_player, input);
        return idle(_player);
    }

}

// Старт: третий вид за спиной стоящего в начале координат персонажа, прицел ружья - в конфигурации
// решателя (в прицеле первого вида камера приходит к прицелу).
TEST(Player, StartsInThirdPerson)
{
    Player player = makePlayer();

    EXPECT_EQ(player.view(), ViewMode::third_person);
    EXPECT_FALSE(player.free_camera());
    const PlayerOutput output = idle(player);
    EXPECT_TRUE(test::finiteOutput(output));
    EXPECT_DOUBLE_EQ(output.fovy, CameraConfig{}.fov_third);

    // Камера в узле третьего вида: на длине руки позади глаз, с плечом вверх и вправо.
    const osg::Vec3d expected = player.character().head().getTrans() + CameraConfig{}.shoulder
                              - osg::Vec3d(CameraConfig{}.arm_length, 0.0, 0.0);
    EXPECT_PRED_FORMAT3(test::VecNear, output.pose.getTrans(), expected, 1e-9);
    EXPECT_FALSE(output.hide_body);
}

// Высота пола из конфигурации: персонаж стоит на ней до первого шага камеры, камера - на длине
// руки за ним, пол её не подтягивает.
TEST(Player, FloorHeightIsSetBeforeFirstFrame)
{
    PlayerConfig config;
    config.floor_height = 2.5;
    Player player = makePlayer(config);

    EXPECT_PRED_FORMAT3(test::VecNear, player.character().position, osg::Vec3d(0.0, 2.5, 0.0), 1e-12);
    EXPECT_NEAR(player.output().pose.getTrans()[1], 2.5 + Character::eye_height + CameraConfig{}.shoulder[1], 1e-9);

    // Первый кадр с проверкой препятствий: пол на высоте 2,5 м не мешает камере за персонажем.
    PlayerInput input;
    input.cast = [](const osg::Vec3d& _from, const osg::Vec3d& _to, double _radius)
        { return floor_contact(_from, _to, _radius, 20.0, 2.5); };
    const PlayerOutput output = player.update(input);
    EXPECT_DOUBLE_EQ(output.pose.getTrans()[0], -CameraConfig{}.arm_length);
    EXPECT_FALSE(output.hide_body);

    // Смена высоты пола в ходе игры: персонаж встаёт на неё сразу.
    player.set_floor_height(-4.0);
    EXPECT_DOUBLE_EQ(player.character().position[1], -4.0);
}

// WASD двигает персонажа относительно камеры: W - от неё, D - вправо. Скорость набирается плавно:
// за первую секунду пройдено меньше, чем walk_speed, за вторую (уже на скорости) - ровно walk_speed.
TEST(Player, WalksRelativeToCamera)
{
    Player player = makePlayer();
    const LocomotionConfig config;

    // Секунда вперёд: лицом вдоль +X, ноги на полу.
    for (int i = 0; i < 60; ++i)
    {
        PlayerInput input;
        input.move_forward = true;
        step(player, input);
    }

    EXPECT_NEAR(player.character().position[0], Character::walk_speed * (1.0 - Character::walk_speed / (2.0 * config.acceleration)), 1e-9);
    EXPECT_DOUBLE_EQ(player.character().position[1], 0.0);
    EXPECT_DOUBLE_EQ(player.character().position[2], 0.0);
    EXPECT_DOUBLE_EQ(player.character().yaw, 0.0);
    EXPECT_NEAR(player.character().locomotion.speed(), Character::walk_speed, 1e-12);

    // Вторая секунда: скорость шага достигнута.
    const double reached = player.character().position[0];
    for (int i = 0; i < 60; ++i)
    {
        PlayerInput input;
        input.move_forward = true;
        step(player, input);
    }
    EXPECT_NEAR(player.character().position[0] - reached, Character::walk_speed, 1e-9);

    // Остановившись, персонаж стоит лицом туда же. Голова не следует за корпусом: камера всё ещё
    // смотрит вдоль +X, так что D ведёт вправо, к +Z. Скорости нет (ниже snap_speed), поэтому
    // азимут встаёт на новый курс сразу и первое же перемещение идёт вдоль +Z.
    idle(player);
    EXPECT_DOUBLE_EQ(player.character().yaw, 0.0);
    EXPECT_DOUBLE_EQ(player.character().locomotion.speed(), 0.0);

    const osg::Vec3d start = player.character().position;
    PlayerInput right;
    right.move_right = true;
    step(player, right);
    EXPECT_DOUBLE_EQ(player.character().yaw, std::numbers::pi / 2);
    const osg::Vec3d first = player.character().position - start;
    EXPECT_NEAR(first.length(), 0.5 * config.acceleration * kDt * kDt, 1e-12);
    EXPECT_GT(first[2], 0.0);
    EXPECT_NEAR(first[0], 0.0, 1e-9);

    for (int i = 0; i < 119; ++i)
        step(player, right);
    EXPECT_NEAR(player.character().yaw, std::numbers::pi / 2.0, 1e-12);

    // Последняя секунда - уже лицом к +Z на скорости шага, без смещения по X.
    const osg::Vec3d turned = player.character().position;
    for (int i = 0; i < 60; ++i)
        step(player, right);
    EXPECT_NEAR(player.character().position[2] - turned[2], Character::walk_speed, 1e-9);
    EXPECT_NEAR(player.character().position[0] - turned[0], 0.0, 1e-9);
    EXPECT_LT(turned[2] - start[2], Character::walk_speed * 2.0);
}

// Походка: бег и спринт быстрее шага, каждая - со своей скоростью.
TEST(Player, GaitSetsSpeed)
{
    const LocomotionConfig config;
    for (const auto& [gait, target] : {std::pair{Gait::run, config.run_speed}
                                     , std::pair{Gait::sprint, config.sprint_speed}})
    {
        SCOPED_TRACE(int(gait));
        Player player = makePlayer();

        PlayerInput input;
        input.move_forward = true;
        input.gait = gait;
        for (int i = 0; i < 60 * 3; ++i)
            step(player, input);

        EXPECT_NEAR(player.character().locomotion.speed(), target, 1e-9);
        EXPECT_GT(player.character().position[0], Character::walk_speed * 3.0);
    }
}

// Настройки разгона - из PlayerConfig: другая скорость шага и мгновенный разгон дают другой путь.
TEST(Player, LocomotionConfigIsApplied)
{
    PlayerConfig config;
    config.locomotion.walk_speed = 2.0;
    config.locomotion.acceleration = 120.0;   // разгон укладывается ровно в один кадр
    Player player = makePlayer(config);

    PlayerInput input;
    input.move_forward = true;
    for (int i = 0; i < 60; ++i)
        step(player, input);

    // Секунда ходьбы с разгоном: путь минус доля разгона, ровно walk_speed * (1 - v / 2a).
    EXPECT_NEAR(player.character().position[0], 2.0 * (1.0 - 2.0 / (2.0 * 120.0)), 1e-9);
    EXPECT_NEAR(player.character().locomotion.speed(), 2.0, 1e-12);
}

// Персонаж не сходит с пола: квадрат задан floor_half_size, у края - отступ 0,5 м.
TEST(Player, WalkStaysOnFloor)
{
    Player player = makePlayer();
    player.character().floor_half_size = 2.0;

    for (int i = 0; i < 60 * 60; ++i)
    {
        PlayerInput input;
        input.move_forward = true;
        step(player, input);
    }

    EXPECT_NEAR(player.character().position[0], 1.5, 1e-9);
}

// Мышь с зажатой кнопкой поворота поворачивает голову: вправо и вверх. Движение мыши без кнопки
// приложение в look_* не передаёт.
TEST(Player, LookTurnsHead)
{
    Player player = makePlayer();

    PlayerInput input;
    input.look_dx = 100.0;
    input.look_dy = 50.0;
    step(player, input);

    EXPECT_NEAR(player.character().head_yaw, 100.0 * kSensitivity, 1e-12);
    EXPECT_NEAR(player.character().head_pitch, -50.0 * kSensitivity, 1e-12);
    EXPECT_DOUBLE_EQ(player.character().yaw, 0.0);
}

// Клавиша ружья переносит его за спину и обратно.
TEST(Player, TogglesRifle)
{
    Player player = makePlayer();
    ASSERT_EQ(player.character().rifle, RifleMode::on_back);

    PlayerInput input;
    input.toggle_rifle = true;
    step(player, input);
    EXPECT_EQ(player.character().rifle, RifleMode::at_shoulder);

    step(player, input);
    EXPECT_EQ(player.character().rifle, RifleMode::on_back);
}

// Телепорт: персонаж сразу в новой точке, ноги на высоте пола, камера - относительно новой головы
// с тем же смещением, что до телепорта.
TEST(Player, TeleportKeepsCameraOffset)
{
    Player player = makePlayer();
    player.set_floor_height(2.5);
    PlayerOutput output = idle(player);
    const osg::Vec3d offset = output.pose.getTrans() - player.character().head().getTrans();

    PlayerInput input;
    input.teleport_to = osg::Vec3d(-3.0, 100.0, 2.0);     // высота ввода не важна: ноги встают на пол
    output = step(player, input);

    EXPECT_PRED_FORMAT3(test::VecNear, player.character().position, osg::Vec3d(-3.0, 2.5, 2.0), 1e-12);
    EXPECT_NEAR(player.character().head().getTrans()[1], 2.5 + Character::eye_height, 1e-12);
    EXPECT_PRED_FORMAT3(test::VecNear, output.pose.getTrans() - player.character().head().getTrans(), offset, 1e-9);
    EXPECT_FALSE(output.moving);
}

// Первый вид: камера в голове, тело скрыто. Прицел: поле зрения сужается, камера уходит от глаз
// к прицелу ружья.
TEST(Player, FirstPersonAimComesToSight)
{
    Player player = makePlayer();
    PlayerOutput output = settle(player, ViewMode::first_person);

    EXPECT_TRUE(output.hide_body);
    EXPECT_DOUBLE_EQ(output.fovy, CameraConfig{}.fov_first);
    EXPECT_PRED_FORMAT2(test::PoseIs, output.pose, player.character().head());

    PlayerInput aim;
    aim.aim = true;
    step(player, aim);

    // В прицеле: глаз на прицельной линии ружья - в осях взгляда на sight_offset() от точки глаз.
    for (int i = 0; i < kSettleFrames; ++i)
        output = step(player, aim);

    const osg::Vec3d sight = player.character().head().preMult(player.weapon().sight_offset());
    EXPECT_DOUBLE_EQ(output.fovy, CameraConfig{}.fov_first_aim);
    EXPECT_DOUBLE_EQ(output.weapon_fov, CameraConfig{}.weapon_fov);
    EXPECT_PRED_FORMAT3(test::VecNear, output.pose.getTrans(), sight, 1e-9);
}

// Орбитальная камера: мышь поворачивает орбиту, а не голову; колесо приближает камеру.
TEST(Player, OrbitTurnsOrbitNotHead)
{
    Player player = makePlayer();
    settle(player, ViewMode::orbit);
    const double distance = player.rig().save().free_distance.value;
    const double yaw = player.rig().save().free_yaw.value;
    const double sensitivity = player.rig().state().sensitivity;

    PlayerInput input;
    input.look_dx = 40.0;
    input.wheel = 1.0;
    idle(player, 5);
    step(player, input);
    idle(player);

    EXPECT_DOUBLE_EQ(player.character().head_yaw, 0.0);
    EXPECT_NEAR(player.rig().save().free_yaw.value - yaw, 40.0 * kSensitivity * sensitivity, 1e-9);
    EXPECT_NEAR(player.rig().save().free_distance.value, distance - PlayerConfig{}.zoom_step, 1e-9);
}

// Свободная камера (ТЗ, 1.1): персонаж неподвижен - WASD, мышь и клавиша ружья его не меняют;
// выход выбором вида - поездкой, без скачка, камера приходит в позу головы.
TEST(Player, FreeCameraFreezesCharacter)
{
    Player player = makePlayer();
    idle(player);

    PlayerInput enter;
    enter.free_camera = true;
    step(player, enter);
    EXPECT_TRUE(player.free_camera());

    for (int i = 0; i < 120; ++i)
    {
        PlayerInput input;
        input.move_forward = true;
        input.toggle_rifle = i == 0;
        input.look_dx = 10.0;
        input.mouse_dx = 5.0;
        step(player, input);
    }

    EXPECT_PRED_FORMAT3(test::VecNear, player.character().position, osg::Vec3d(), 1e-12);
    EXPECT_DOUBLE_EQ(player.character().locomotion.speed(), 0.0);
    EXPECT_DOUBLE_EQ(player.character().head_yaw, 0.0);
    EXPECT_EQ(player.character().rifle, RifleMode::on_back);

    // Выход: вид выбран, свободная камера закрыта, кадр выхода не скачет.
    PlayerOutput before = player.output();
    PlayerInput leave;
    leave.view = ViewMode::first_person;
    PlayerOutput after = step(player, leave);

    EXPECT_FALSE(player.free_camera());
    EXPECT_EQ(player.view(), ViewMode::first_person);
    EXPECT_LT(test::matrixDifference(before.pose, after.pose), 0.2);

    EXPECT_PRED_FORMAT2(test::PoseIs, idle(player).pose, player.character().head());
}

// Неверная конфигурация отвергается целиком.
TEST(Player, RejectsInvalidConfig)
{
    PlayerConfig config;
    config.camera.view_duration = 0.0;
    const std::expected<Player, ConfigError> created = Player::create(config);
    ASSERT_FALSE(created.has_value());
    EXPECT_STREQ(created.error().field, "view_duration");
}
