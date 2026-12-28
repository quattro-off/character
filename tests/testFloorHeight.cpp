// Высота пола (отрицательная и положительная): персонаж и объекты стоят на полу при любой
// его высоте, а пересечение камеры с полом считается верно. Тест уровня коллизий (ТЗ, 5.8),
// без raylib: аналитические значения сверяются с независимой проверкой сеткой.

#include "Collision.h"

#include "character/Character.h"

#include "testUtils.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <random>

namespace
{
    constexpr double    kRadius = 0.25;      // м, радиус сферы - collision_radius по умолчанию
    constexpr double    kSize = 20.0;        // м, сторона пола
    constexpr double    kReach = 0.5;        // м, радиус цилиндра-объекта
    constexpr double    kHeight = 2.0;       // м, высота цилиндра-объекта
    constexpr int       kSteps = 20000;      // шагов сетки независимой проверки
    constexpr int       kSamples = 500;      // случайных отрезков в сверке сеткой

    // Высоты пола: отрицательные и положительные.
    constexpr double    kFloorHeights[] = {-5.0, -2.0, 0.0, 2.0, 5.0};

    double pick(std::mt19937_64& _rng, double _from, double _to)
    {
        return std::uniform_real_distribution<double>(_from, _to)(_rng);
    }

    // Касается ли сфера радиуса kRadius с центром в _centre пола на высоте _floor -
    // плоскости в квадрате со стороной kSize вокруг начала координат.
    bool over_floor(const osg::Vec3d& _centre, double _floor)
    {
        return std::abs(_centre[1] - _floor) <= kRadius
            && std::abs(_centre[0]) <= kSize * 0.5
            && std::abs(_centre[2]) <= kSize * 0.5;
    }

    // Касается ли она цилиндра-объекта с осью через _axis: цилиндр стоит на полу на высоте
    // _floor и поднимается до _floor + kHeight, радиус kReach.
    bool in_cylinder(const osg::Vec3d& _centre, const osg::Vec3d& _axis, double _floor)
    {
        const osg::Vec3d offset(_centre[0] - _axis[0], 0.0, _centre[2] - _axis[2]);
        return offset.length() <= kReach + kRadius
            && _centre[1] - kRadius <= _floor + kHeight
            && _centre[1] + kRadius >= _floor;
    }

    // Начало шага сетки, на котором сфера впервые коснулась: касание лежит не раньше него
    // и не позже конца шага. -1, если касания нет.
    template <typename Shape>
    double sampled_contact(const osg::Vec3d& _from, const osg::Vec3d& _to, const Shape& _shape)
    {
        const osg::Vec3d path = _to - _from;

        for (int i = 0; i <= kSteps; ++i)
        {
            if (_shape(_from + path * (double(i) / kSteps)))
                return i == 0 ? 0.0 : double(i - 1) / kSteps;
        }

        return -1.0;
    }

}

// Пол на произвольной высоте: сфера останавливается над плоскостью на радиус, пока точка
// касания в пределах пола. Вертикальные отрезки внутри пола - floor_contact совпадает с
// terrain_contact.   // ТЗ, 5.8
TEST(FloorHeight, FloorStopsSphereAtAnyHeight)
{
    for (const double floor : kFloorHeights)
    {
        SCOPED_TRACE(std::format("floor at {:.2f} m", floor));

        // Спуск сверху: сфера встаёт над полом на радиус, путь 3 - радиус.
        const osg::Vec3d down_from(0.0, floor + 3.0, 0.0);
        const osg::Vec3d down_to(0.0, floor - 3.0, 0.0);
        EXPECT_NEAR(floor_contact(down_from, down_to, kRadius, kSize, floor), 3.0 - kRadius, 1e-12);
        EXPECT_NEAR(terrain_contact(down_from, down_to, floor, kRadius), 3.0 - kRadius, 1e-12);

        // Подъём снизу: симметрично, путь тот же.
        const osg::Vec3d up_from(0.0, floor - 3.0, 0.0);
        const osg::Vec3d up_to(0.0, floor + 3.0, 0.0);
        EXPECT_NEAR(floor_contact(up_from, up_to, kRadius, kSize, floor), 3.0 - kRadius, 1e-12);
        EXPECT_NEAR(terrain_contact(up_from, up_to, floor, kRadius), 3.0 - kRadius, 1e-12);

        // Не достаёт до пола: сфера остаётся выше полосы касания - без контакта, весь отрезок.
        const osg::Vec3d short_from(0.0, floor + 3.0, 0.0);
        const osg::Vec3d short_to(0.0, floor + 1.0, 0.0);
        const double short_length = (short_to - short_from).length();
        EXPECT_NEAR(floor_contact(short_from, short_to, kRadius, kSize, floor), short_length, 1e-12);
        EXPECT_NEAR(terrain_contact(short_from, short_to, floor, kRadius), short_length, 1e-12);

        // Старт на уровне пола: сфера уже касается - контакт в нуле.
        const osg::Vec3d start_from(0.0, floor, 0.0);
        const osg::Vec3d start_to(0.0, floor + 2.0, 0.0);
        EXPECT_NEAR(floor_contact(start_from, start_to, kRadius, kSize, floor), 0.0, 1e-12);
        EXPECT_NEAR(terrain_contact(start_from, start_to, floor, kRadius), 0.0, 1e-12);

        // Проходит под полом: сфера целиком ниже плоскости - контакта нет.
        const osg::Vec3d under_from(-3.0, floor - 1.0, 0.0);
        const osg::Vec3d under_to(3.0, floor - 1.0, 0.0);
        const double under_length = (under_to - under_from).length();
        EXPECT_NEAR(floor_contact(under_from, under_to, kRadius, kSize, floor), under_length, 1e-12);
    }
}

// Пол кончается краем квадрата: если точка касания плоскости уходит за край, floor_contact
// возвращает длину отрезка, хотя на этой высоте плоскость есть (terrain_contact бы зацепил).   // ТЗ, 5.8
TEST(FloorHeight, FloorEndsAtSquareEdge)
{
    for (const double floor : kFloorHeights)
    {
        SCOPED_TRACE(std::format("floor at {:.2f} m", floor));

        // Небольшой пол (сторона 2 м): сфера уходит вбок и вниз, точка касания - за краем.
        const osg::Vec3d from(0.0, floor + 1.6, 0.0);
        const osg::Vec3d to(9.0, floor - 1.0, 0.0);
        const double length = (to - from).length();

        // Пол кончается краем квадрата: по горизонтали до пола сфера не доходит.
        EXPECT_NEAR(floor_contact(from, to, kRadius, 2.0, floor), length, 1e-12);

        // Независимая плоскость той же высоты всё-таки зацепляется - в отличие от пола.
        EXPECT_LT(terrain_contact(from, to, floor, kRadius), length);
    }
}

// Объекты (цилиндры) стоят на полу на высоте floor: касание сбоку, сверху, изнутри и
// промах - на отрицательной и положительной высоте пола.   // ТЗ, 5.8
TEST(FloorHeight, ObjectsStandOnFloor)
{
    const osg::Vec3d axis(5.0, 0.0, 0.0);

    for (const double floor : kFloorHeights)
    {
        SCOPED_TRACE(std::format("floor at {:.2f} m", floor));

        // Касание сбоку: сфера на уровне тела цилиндра, подходит к оси.
        const osg::Vec3d side_from(0.0, floor + 1.0, 0.0);
        const osg::Vec3d side_to(8.0, floor + 1.0, 0.0);
        EXPECT_NEAR(obstacles_contact(side_from, side_to, axis, kReach, kHeight, kRadius, floor), 4.25, 1e-12);

        // Промах сбоку: по z слишком далеко от оси.
        const osg::Vec3d miss_from(0.0, floor + 1.0, 1.0);
        const osg::Vec3d miss_to(8.0, floor + 1.0, 1.0);
        EXPECT_NEAR(obstacles_contact(miss_from, miss_to, axis, kReach, kHeight, kRadius, floor), 8.0, 1e-12);

        // Проходит сверху: сфера выше вершины цилиндра.
        const osg::Vec3d above_from(0.0, floor + 3.0, 0.0);
        const osg::Vec3d above_to(8.0, floor + 3.0, 0.0);
        EXPECT_NEAR(obstacles_contact(above_from, above_to, axis, kReach, kHeight, kRadius, floor), 8.0, 1e-12);

        // Снизу под пол: сфера ниже основания цилиндра - контакта нет.
        const osg::Vec3d below_from(0.0, floor - 1.0, 0.0);
        const osg::Vec3d below_to(8.0, floor - 1.0, 0.0);
        EXPECT_NEAR(obstacles_contact(below_from, below_to, axis, kReach, kHeight, kRadius, floor), 8.0, 1e-12);

        // Приземляется на верх цилиндра, стоящего на полу.
        const osg::Vec3d top_from(5.0, floor + 3.0, 0.0);
        const osg::Vec3d top_to(5.0, floor + 1.0, 0.0);
        EXPECT_NEAR(obstacles_contact(top_from, top_to, axis, kReach, kHeight, kRadius, floor), 0.75, 1e-12);

        // Старт внутри цилиндра: контакт в нуле.
        const osg::Vec3d inside_from(5.0, floor + 1.0, 0.0);
        const osg::Vec3d inside_to(8.0, floor + 1.0, 0.0);
        EXPECT_NEAR(obstacles_contact(inside_from, inside_to, axis, kReach, kHeight, kRadius, floor), 0.0, 1e-12);
    }
}

// Персонаж стоит на полу на высоте floor: глаза на floor + eye_height. Камера, идущая от
// точки глаз вниз к полу, останавливается на eye_height - радиус над полом.   // ТЗ, 5.8
TEST(FloorHeight, CameraStopsUnderCharacterEye)
{
    for (const double floor : kFloorHeights)
    {
        SCOPED_TRACE(std::format("floor at {:.2f} m", floor));

        // Точка глаз персонажа, стоящего на полу на высоте floor.
        const osg::Vec3d eyes(0.0, floor + Character::eye_height, 0.0);
        const osg::Vec3d target(0.0, floor - 3.0, 0.0);     // ниже пола

        // Сфера от глаза вниз касается пола, когда её центр на радиусе над полом:
        // путь eye_height - радиус.
        const double expected = Character::eye_height - kRadius;
        EXPECT_NEAR(terrain_contact(eyes, target, floor, kRadius), expected, 1e-12);
        EXPECT_NEAR(floor_contact(eyes, target, kRadius, kSize, floor), expected, 1e-12);
    }
}

// Случайные отрезки при случайной высоте пола: результат лежит на отрезке и совпадает с
// независимой проверкой сеткой.   // ТЗ, 5.8, 25
TEST(FloorHeight, RandomSegmentsMatchSampledPath)
{
    std::mt19937_64 rng(25);

    for (int sample = 0; sample < kSamples; ++sample)
    {
        SCOPED_TRACE(sample);

        const double floor = pick(rng, -5.0, 5.0);
        const osg::Vec3d from(pick(rng, -12.0, 12.0), floor + pick(rng, -1.0, 4.0), pick(rng, -12.0, 12.0));
        const osg::Vec3d to(pick(rng, -12.0, 12.0), floor + pick(rng, -1.0, 4.0), pick(rng, -12.0, 12.0));
        const osg::Vec3d axis(pick(rng, -6.0, 6.0), 0.0, pick(rng, -6.0, 6.0));
        const double length = (to - from).length();

        const double floor_hit = floor_contact(from, to, kRadius, kSize, floor);
        const double cylinder_hit = obstacles_contact(from, to, axis, kReach, kHeight, kRadius, floor);
        const double floor_share = sampled_contact(from, to, [&](const osg::Vec3d& _centre) { return over_floor(_centre, floor); });
        const double cylinder_share = sampled_contact(from, to, [&](const osg::Vec3d& _centre) { return in_cylinder(_centre, axis, floor); });

        const auto check = [&](const char* _name, double _hit, double _share)
        {
            EXPECT_GE(_hit, 0.0) << _name;
            EXPECT_LE(_hit, length) << _name;

            if (_share < 0.0)
            {
                EXPECT_EQ(_hit, length) << _name << ": no contact expected";
                return;
            }

            EXPECT_GE(_hit, _share * length - 1e-9) << _name;
            EXPECT_LE(_hit, (_share + 1.0 / double(kSteps)) * length + 1e-9) << _name;
        };

        check("floor", floor_hit, floor_share);
        check("cylinder", cylinder_hit, cylinder_share);
    }
}

// Персонаж при высоте пола (ТЗ, 1.2, критерий 27): стопы на уровне пола при любой
// его высоте, глаза над полом на eye_height, ходьба держит персонажа на полу.
TEST(FloorHeight, CharacterStandsOnFloor)
{
    for (const double floor : {-10.0, -2.5, 0.0, 2.5, 10.0})
    {
        SCOPED_TRACE(std::format("floor at {:.2f} m", floor));

        Character character;
        character.floor_height = floor;
        character.position = osg::Vec3d(0.0, floor, 0.0);

        // Секунда ходьбы вдоль +X (с разгоном): стопы остаются на полу.
        character.update(1.0, osg::Vec3d(1.0, 0.0, 0.0));
        EXPECT_DOUBLE_EQ(character.position[1], floor);
        EXPECT_NEAR(character.position[0], Character::walk_speed * (1.0 - Character::walk_speed / (2.0 * LocomotionConfig{}.acceleration)), 1e-9);
        EXPECT_DOUBLE_EQ(character.yaw, 0.0);

        // Шаг в обратную сторону на ходу: разворот 180° шире wide_turn_angle - сперва
        // остановка, корпус ещё смотрит вперёд.
        character.update(0.02, osg::Vec3d(-1.0, 0.0, 0.0));
        EXPECT_DOUBLE_EQ(character.yaw, 0.0);
        EXPECT_NEAR(character.locomotion.speed()
                  , Character::walk_speed - LocomotionConfig{}.deceleration * 0.02, 1e-9);

        // Глаза - над точкой стояния на eye_height.
        const osg::Vec3d eyes = character.head().getTrans();
        EXPECT_NEAR(eyes[1], floor + Character::eye_height, 1e-12);
    }
}

// Камера при высоте пола (ТЗ, 1.2, критерий 27): поза любого связанного вида
// смещается вместе с точкой глаз на ту же величину - мировые координаты
// согласованы с высотой пола, рассогласования нет. Для первого вида поза
// побитово равна позе глаз.
TEST(FloorHeight, CameraPoseShiftsWithFloor)
{
    constexpr double    kShift = -3.7;       // произвольное значение внутри диапазона
    const osg::Matrixd  eyes0 = test::kLevelHead;                                  // взгляд вдоль +X
    const osg::Matrixd  eyesF = test::makePose(0.0, 1.6 + kShift, 0.0, 0.0, 0.0, 0.0);

    // Поза с поднятой на _dy вертикалью.
    const auto shifted = [](const osg::Matrixd& _pose, double _dy)
    {
        osg::Matrixd result = _pose;
        result(3, 1) += _dy;
        return result;
    };

    for (const double view : {0.0, 1.0, 2.0})    // первый вид, третий вид, орбитальная камера
    {
        SCOPED_TRACE(std::format("view {}", view));

        test::Stand stand0;
        test::Stand standF;
        const test::Run run0 = stand0.settle(eyes0, 1.0 / 60.0, view);
        const test::Run runF = standF.settle(eyesF, 1.0 / 60.0, view);

        const osg::Matrixd expected = shifted(run0.last.output.pose, kShift);
        EXPECT_LE(test::matrixDifference(runF.last.output.pose, expected), 1e-12);
    }
}