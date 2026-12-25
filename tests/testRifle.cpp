// Ружьё персонажа: два положения - за спиной и у плеча (правая рука поднята), переключение
// мгновенное. Без raylib: рамки ружья и руки сверяются с осями персонажа, а части ружья - с телом.

#include "character/Character.h"

#include "testUtils.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <format>
#include <string_view>

namespace
{
    constexpr double      kPixel = Character::pixel;       // м, сторона «пикселя» скина
    constexpr double      kTolerance = 1e-12;
    constexpr double      kGap = 0.1;                      // пиксель, минимальный зазор между ружьём и телом

    // Ружьё: половина длины и полуширина. Положение за спиной (Character.cpp) рассчитано на них.
    constexpr double      kHalfLength = 8.25;      // пиксель
    constexpr double      kHalfWidth = 0.7;        // пиксель

    // Части ружья с меньшими номерами - приклад: накладка, приклад, шейка и спусковая скоба.
    constexpr std::size_t kStockParts = 4;

    constexpr std::size_t kRightArmIndex = 5;      // номер правой руки в теле

    // Ось рамки с номером _axis (0 - X, 1 - Y, 2 - Z) в осях, где рамка задана: строка поворота.
    osg::Vec3d axis(const osg::Matrixd& _frame, int _axis)
    {
        return osg::Vec3d(_frame(_axis, 0), _frame(_axis, 1), _frame(_axis, 2));
    }

    // Начало рамки в тех же осях, в пикселях скина.
    osg::Vec3d origin(const osg::Matrixd& _frame)
    {
        return _frame.getTrans() / kPixel;
    }

    // Параллелепипед в пикселях скина: центр и размеры в осях рамки, где он задан.
    struct Box
    {
        osg::Vec3d     center;
        osg::Vec3d     size;
    };

    // Тело в осях персонажа. Голова взята с запасом на глаза, нос и рот, выступающие над лицом;
    // правая рука задана в осях своей рамки.
    const Box         kHead       {{ 0.125, 28.0,  0.0}, { 8.25,  8.0, 8.0}};
    const Box         kTorso      {{ 0.0,   18.0,  0.0}, { 4.0,  12.0, 8.0}};
    const Box         kLeftArm    {{ 0.0,   18.0, -6.0}, { 4.0,  12.0, 4.0}};
    const Box         kLeftLeg    {{ 0.0,    6.0, -2.0}, { 4.0,  12.0, 4.0}};
    const Box         kRightLeg   {{ 0.0,    6.0,  2.0}, { 4.0,  12.0, 4.0}};
    const Box         kRightArm   {{ 0.0,   -4.0,  0.0}, { 4.0,  12.0, 4.0}};

    const std::array<Box, 6> kBody {kHead, kTorso, kLeftArm, kLeftLeg, kRightLeg, kRightArm};
    constexpr std::array<std::string_view, 6> kBodyNames {"head", "torso", "left arm", "left leg", "right leg", "right arm"};

    // Правое плечо в осях персонажа: наружный край руки - 8 пикселей от оси тела, кисть -
    // в 10 пикселях от сустава.
    constexpr double      kShoulderOuter = 8.0;      // пиксель
    constexpr double      kArmReach = 10.0;          // пиксель

    // Ориентированный параллелепипед в метрах: центр, взаимно перпендикулярные единичные оси
    // и полуразмеры вдоль них.
    struct Obb
    {
        osg::Vec3d                 center;
        std::array<osg::Vec3d, 3>  axes;
        osg::Vec3d                 half;
    };

    // Параллелепипед, заданный в осях рамки _frame, - в осях, где задана рамка.
    Obb shape(const osg::Matrixd& _frame, const Box& _box)
    {
        return {_box.center * kPixel * _frame
              , {axis(_frame, 0), axis(_frame, 1), axis(_frame, 2)}
              , _box.size * (kPixel * 0.5)};
    }

    // Тело персонажа в осях персонажа: правая рука - по его рамке, остальное - без поворота.
    std::array<Obb, 6> body_shapes(const Character& _character)
    {
        const osg::Matrixd upright;

        return {shape(upright, kHead), shape(upright, kTorso), shape(upright, kLeftArm)
              , shape(upright, kLeftLeg), shape(upright, kRightLeg), shape(_character.right_arm_frame(), kRightArm)};
    }

    // Пересекаются ли параллелепипеды (разделяющие оси). Зазор больше _gap - не пересекаются:
    // так проверяется и минимальное расстояние до тела.
    bool overlap(const Obb& _a, const Obb& _b, double _gap)
    {
        const osg::Vec3d between = _b.center - _a.center;

        std::array<osg::Vec3d, 15> directions;
        for (std::size_t i = 0; i < 3; ++i)
        {
            directions[i] = _a.axes[i];
            directions[3 + i] = _b.axes[i];

            for (std::size_t j = 0; j < 3; ++j)
                directions[6 + 3 * i + j] = _a.axes[i] ^ _b.axes[j];
        }

        // Проекция полуразмеров параллелепипеда на направление.
        const auto reach = [](const Obb& _box, const osg::Vec3d& _direction)
            { return _box.half[0] * std::abs(_box.axes[0] * _direction)
                   + _box.half[1] * std::abs(_box.axes[1] * _direction)
                   + _box.half[2] * std::abs(_box.axes[2] * _direction); };

        for (const osg::Vec3d& direction : directions)
        {
            if (direction.length2() < 1e-20)      // параллельные оси: это направление ничего не разделяет
                continue;

            if (std::abs(between * direction) > reach(_a, direction) + reach(_b, direction) + _gap * kPixel)
                return false;
        }

        return true;
    }

    // Нижняя точка параллелепипеда по вертикали, в пикселях скина.
    double lowest(const Obb& _box)
    {
        double result = _box.center[1];

        for (std::size_t i = 0; i < 3; ++i)
            result -= _box.half[i] * std::abs(_box.axes[i][1]);

        return result / kPixel;
    }

}

// Ружьё начинается за спиной; переключение сразу переносит ружьё и правую руку и обратно,
// не двигая персонажа и не поворачивая ни корпус, ни голову.
TEST(Rifle, TogglesWithoutMovingTheCharacter)
{
    Character character;
    character.floor_height = -3.0;
    character.position = osg::Vec3d(1.5, character.floor_height, -0.5);
    character.yaw = 0.7;
    character.turn_head(0.4, -0.2);

    const osg::Matrixd body = character.frame();
    const osg::Matrixd head = character.head();
    const osg::Matrixd rifle_on_back = character.rifle_frame();
    const osg::Matrixd arm_down = character.right_arm_frame();

    ASSERT_EQ(character.rifle, RifleMode::on_back);

    character.toggle_rifle();
    EXPECT_EQ(character.rifle, RifleMode::at_shoulder);
    EXPECT_GT(test::matrixDifference(character.rifle_frame(), rifle_on_back), 0.1);
    EXPECT_GT(test::matrixDifference(character.right_arm_frame(), arm_down), 0.1);

    character.toggle_rifle();
    EXPECT_EQ(character.rifle, RifleMode::on_back);
    EXPECT_TRUE(test::sameMatrix(character.rifle_frame(), rifle_on_back));
    EXPECT_TRUE(test::sameMatrix(character.right_arm_frame(), arm_down));

    EXPECT_TRUE(test::sameMatrix(character.frame(), body));
    EXPECT_TRUE(test::sameMatrix(character.head(), head));
    EXPECT_TRUE(test::sameVector(character.position, osg::Vec3d(1.5, character.floor_height, -0.5)));
}

// У плеча ружьё смотрит вперёд, как персонаж: ствол горизонтален, прицел вверх. Приклад -
// перед правым плечом, между верхом плеча и глазами, правее головы.
TEST(Rifle, AtShoulderAimsForwardBesideTheHead)
{
    Character character;
    character.rifle = RifleMode::at_shoulder;

    const osg::Matrixd rifle = character.rifle_frame();

    EXPECT_PRED_FORMAT3(test::VecNear, axis(rifle, 0), osg::Vec3d(1.0, 0.0, 0.0), kTolerance);     // к дулу
    EXPECT_PRED_FORMAT3(test::VecNear, axis(rifle, 1), osg::Vec3d(0.0, 1.0, 0.0), kTolerance);     // прицел вверх
    EXPECT_PRED_FORMAT3(test::VecNear, axis(rifle, 2), osg::Vec3d(0.0, 0.0, 1.0), kTolerance);     // правая сторона вправо

    const osg::Vec3d butt = origin(rifle);
    EXPECT_GT(butt[0], kTorso.center[0] + kTorso.size[0] * 0.5);        // перед туловищем
    EXPECT_GT(butt[1], kTorso.center[1] + kTorso.size[1] * 0.5);        // не ниже плеча
    EXPECT_LT(butt[1], Character::eye_height / kPixel);                 // ниже глаз
    EXPECT_GT(butt[2], kHead.size[2] * 0.5);                            // правее головы
    EXPECT_LT(butt[2], kShoulderOuter);                                 // в пределах плеча
}

// За спиной ружьё лежит плашмя: ствол идёт вверх и влево - от правого бедра к левому плечу -
// и не выходит из плоскости спины, верх ружья перпендикулярен стволу в той же плоскости,
// а правая сторона прижата к спине.
TEST(Rifle, OnBackLiesFlatBehindTheBack)
{
    Character character;

    const osg::Matrixd rifle = character.rifle_frame();
    const osg::Vec3d to_muzzle = axis(rifle, 0);

    EXPECT_NEAR(to_muzzle[0], 0.0, kTolerance);
    EXPECT_GT(to_muzzle[1], 0.7);                              // вверх
    EXPECT_LT(to_muzzle[2], -0.7);                             // влево

    EXPECT_NEAR(axis(rifle, 1)[0], 0.0, kTolerance);           // верх - в плоскости спины
    EXPECT_GT(axis(rifle, 1)[1], 0.0);
    EXPECT_NEAR(axis(rifle, 1) * to_muzzle, 0.0, kTolerance);  // и перпендикулярен стволу
    EXPECT_PRED_FORMAT3(test::VecNear, axis(rifle, 2), osg::Vec3d(1.0, 0.0, 0.0), kTolerance);

    // Середина ружья - за спиной, в пределах торса по высоте, около его середины по ширине.
    const osg::Vec3d middle = origin(rifle) + to_muzzle * kHalfLength;
    EXPECT_LT(middle[0], kTorso.center[0] - kTorso.size[0] * 0.5);
    EXPECT_GT(middle[1], kTorso.center[1] - kTorso.size[1] * 0.5);
    EXPECT_LT(middle[1], kTorso.center[1] + kTorso.size[1] * 0.5);
    EXPECT_NEAR(middle[2], 0.0, 1.0);
}

// Пока ружьё за спиной, рамка правой руки не повёрнута. У плеча рука поднята горизонтально:
// кисть перед плечом на высоте сустава, рука не выступает над плечом.
TEST(Rifle, RightArmRaisedOnlyAtTheShoulder)
{
    Character character;

    const osg::Vec3d shoulder = origin(character.right_arm_frame());
    EXPECT_PRED_FORMAT3(test::VecNear, shoulder, osg::Vec3d(0.0, 22.0, 6.0), kTolerance);
    EXPECT_LE(test::rotationDifference(character.right_arm_frame(), osg::Matrixd()), kTolerance);

    character.rifle = RifleMode::at_shoulder;
    const osg::Matrixd arm = character.right_arm_frame();

    EXPECT_PRED_FORMAT3(test::VecNear, origin(arm), shoulder, kTolerance);                    // сустав на месте
    EXPECT_PRED_FORMAT3(test::VecNear, -axis(arm, 1), osg::Vec3d(1.0, 0.0, 0.0), kTolerance);   // ось «к кисти» (местная -Y) - вперёд

    // Кисть - конец руки в kArmReach от сустава: перед плечом, на высоте сустава.
    const osg::Vec3d hand = osg::Vec3d(0.0, -kArmReach, 0.0) * kPixel * arm / kPixel;
    EXPECT_PRED_FORMAT3(test::VecNear, hand, osg::Vec3d(kArmReach, 22.0, 6.0), kTolerance);

    // Верх поднятой руки - на 2 пикселя выше сустава, то есть на уровне верха туловища.
    const double top = origin(arm)[1] + 2.0;
    EXPECT_NEAR(top, kTorso.center[1] + kTorso.size[1] * 0.5, kTolerance);
}

// Ружьё не проходит сквозь тело ни в одном положении. За спиной оно не задевает ни одной части;
// у плеча касается только поднятого предплечья - приклад лежит на нём, а голова, туловище и ноги
// свободны. В обоих положениях до тела остаётся зазор и ружьё не опускается к полу.
TEST(Rifle, NeverCutsTheBody)
{
    Character character;
    const std::array<RiflePart, 10> rifle = rifle_parts();

    for (const RifleMode mode : {RifleMode::on_back, RifleMode::at_shoulder})
    {
        SCOPED_TRACE(mode == RifleMode::on_back ? "on the back" : "at the shoulder");

        character.rifle = mode;
        const osg::Matrixd frame = character.rifle_frame();
        const std::array<Obb, 6> body = body_shapes(character);

        for (std::size_t part = 0; part < rifle.size(); ++part)
        {
            SCOPED_TRACE(std::format("rifle part {}", part));

            const Box box {rifle[part].center, rifle[part].size};
            const Obb piece = shape(frame, box);
            EXPECT_GT(lowest(piece), 10.0) << "rifle hangs below the hips";

            for (std::size_t body_part = 0; body_part < body.size(); ++body_part)
            {
                // У плеча на предплечье лежит только приклад.
                const bool lies_on_arm = mode == RifleMode::at_shoulder && body_part == kRightArmIndex && part < kStockParts;
                EXPECT_EQ(overlap(piece, body[body_part], kGap), lies_on_arm) << kBodyNames[body_part];
            }
        }
    }
}

// Части ружья: размеры положительны, ружьё идёт от заднего торца приклада к дулу на длину
// 2 * kHalfLength и симметрично относительно оси ствола по ширине 2 * kHalfWidth.
TEST(Rifle, PartsFillLengthAndWidth)
{
    double muzzle = 0.0;
    double width = 0.0;

    for (const RiflePart& part : rifle_parts())
    {
        EXPECT_GT(part.size[0], 0.0);
        EXPECT_GT(part.size[1], 0.0);
        EXPECT_GT(part.size[2], 0.0);

        EXPECT_GE(part.center[0] - part.size[0] * 0.5, 0.0) << "part behind the butt plate";

        muzzle = std::max(muzzle, part.center[0] + part.size[0] * 0.5);
        width = std::max(width, std::abs(part.center[2]) + part.size[2] * 0.5);
    }

    EXPECT_DOUBLE_EQ(muzzle, 2.0 * kHalfLength);
    EXPECT_DOUBLE_EQ(width, kHalfWidth);
}

// Ружьё и рука ходят вместе с персонажем. Матрица части в осях мира - её рамка, умноженная
// на рамку персонажа (так их рисует Character::draw). Точка ружья в осях персонажа поворачивается
// вместе с ним по правилу проекта (при положительном рыскании перед уходит к +Z) и переносится
// в точку стояния; её высота над полом не зависит ни от пола, ни от поворота.
TEST(Rifle, FollowsTheCharacter)
{
    // Точка на ружье в осях ружья, пиксель.
    const osg::Vec3d on_rifle(3.0, 0.5, 0.25);

    double height_above_floor = 0.0;       // м, высота точки ружья над полом - одна на все случаи

    for (const double yaw : {0.0, 90.0, -150.0, 270.0, 33.0})
    {
        SCOPED_TRACE(std::format("yaw {:.0f} deg", yaw));

        for (const double floor : {-10.0, 0.0, 10.0})
        {
            SCOPED_TRACE(std::format("floor {:.0f} m", floor));

            Character character;
            character.rifle = RifleMode::at_shoulder;
            character.floor_height = floor;
            character.position = osg::Vec3d(1.5, floor, -0.5);
            character.yaw = yaw * test::kDeg;

            // Рамка персонажа - ровная поза проекта с тем же рысканием.
            EXPECT_LE(test::matrixDifference(character.frame()
                                             , test::makePose(1.5, floor, -0.5, yaw, 0.0, 0.0)), 1e-12);

            // Ожидание собрано вручную по строкам рамки ружья и правилу поворота персонажа.
            const osg::Matrixd rifle = character.rifle_frame();
            const osg::Vec3d offset = (origin(rifle) + axis(rifle, 0) * on_rifle[0]
                                     + axis(rifle, 1) * on_rifle[1] + axis(rifle, 2) * on_rifle[2]) * kPixel;
            const double sin_yaw = std::sin(character.yaw);
            const double cos_yaw = std::cos(character.yaw);
            const osg::Vec3d expected(1.5 + offset[0] * cos_yaw - offset[2] * sin_yaw
                                    , floor + offset[1]
                                    , -0.5 + offset[2] * cos_yaw + offset[0] * sin_yaw);

            // Так точку ружья переводит в мир Character::draw: рамка ружья, затем рамка персонажа.
            const osg::Vec3d point = on_rifle * kPixel * (rifle * character.frame());
            EXPECT_PRED_FORMAT3(test::VecNear, point, expected, 1e-9);

            if (height_above_floor == 0.0)
                height_above_floor = point[1] - floor;

            EXPECT_NEAR(point[1] - floor, height_above_floor, 1e-9);
        }
    }
}

// Прицельные приспособления: верхушки мушки и обоих столбиков целика на одной высоте над осью
// ствола, поэтому прицельная линия параллельна стволу; между столбиками свободно - по прицельной
// линии взгляд проходит над коробкой и стволом до мушки, по бокам упирается в столбики.
TEST(Rifle, SightLineRunsThroughTheNotchToTheFrontSight)
{
    const std::array<RiflePart, 10> rifle = rifle_parts();

    // Высота прицела - наивысшая точка ружья над осью ствола (z = 0).
    double top = 0.0;
    for (const RiflePart& part : rifle)
    {
        if (part.center[2] - part.size[2] * 0.5 <= 0.0 && part.center[2] + part.size[2] * 0.5 >= 0.0)
            top = std::max(top, part.center[1] + part.size[1] * 0.5);
    }

    EXPECT_GT(top, 0.5) << "the sights stand above the bore";

    // Первая часть ружья на прямой (x, _y, _z) в осях ружья; nullptr, если прямая ружьё не пересекает.
    const auto first_on_line = [&](double _y, double _z) -> const RiflePart*
        {
            for (double x = 0.0; x < 20.0; x += 0.01)
            {
                for (const RiflePart& part : rifle)
                {
                    if (std::abs(x - part.center[0]) <= part.size[0] * 0.5
                        && std::abs(_y - part.center[1]) <= part.size[1] * 0.5
                        && std::abs(_z - part.center[2]) <= part.size[2] * 0.5)
                        return &part;
                }
            }

            return nullptr;
        };

    // Все три части прицела - тёмные и выше коробки - кончаются на одной высоте.
    std::size_t sights = 0;
    for (const RiflePart& part : rifle)
    {
        if (part.material == RifleMaterial::steel_dark && part.center[1] > 0.5)
        {
            EXPECT_NEAR(part.center[1] + part.size[1] * 0.5, top, kTolerance) << "sight part " << sights;
            ++sights;
        }
    }
    EXPECT_EQ(sights, 3u);

    // На волос ниже верхушек: по оси ствола - мушка, по бокам - столбики целика.
    const RiflePart* through = first_on_line(top - 0.05, 0.0);
    ASSERT_NE(through, nullptr);
    EXPECT_GT(through->center[0], 15.0) << "the line of sight must reach the front sight";
    EXPECT_NEAR(through->center[2], 0.0, kTolerance);

    for (const double side : {-1.0, 1.0})
    {
        SCOPED_TRACE(std::format("side {:+.0f}", side));

        const RiflePart* post = first_on_line(top - 0.05, side * 0.25);
        ASSERT_NE(post, nullptr);
        EXPECT_GT(post->center[0], 8.0) << "the rear posts stand on the receiver";
        EXPECT_LT(post->center[0], 9.5);
        EXPECT_GT(side * post->center[2], 0.0) << "on its own side of the notch";
    }

    // Над верхушками свободно на всю длину ружья.
    EXPECT_EQ(first_on_line(top + 0.05, 0.0), nullptr);
}
