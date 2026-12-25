// Оружие от первого лица: ружьё наготове стоит на месте относительно персонажа, а камера в прицеле
// приходит к его прицелу (ТЗ, Ф-5). Без raylib: лучи из глаза по модели из rifle_parts() и правой руки
// проверяются выборкой точек.

#include "character/WeaponModel.h"

#include "character/Character.h"

#include "testUtils.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <format>
#include <optional>
#include <vector>

#include <osg/Vec2d>

namespace
{
    constexpr double      kPixel = Character::pixel;       // м, сторона «пикселя» скина
    constexpr double      kTolerance = 1e-12;

    // Лучи выпускаются с шагом kStep до kReach: 3,4 м хватает, чтобы пройти ружьё насквозь.
    constexpr double      kStep = 0.01;        // пиксель
    constexpr double      kReach = 60.0;       // пиксель

    // Поле зрения прохода оружия и пропорции окна приложения: экранная позиция точки считается
    // в долях половины высоты и ширины кадра, 0 - центр.
    const double          kTanHalfFov = std::tan(CameraConfig{}.weapon_fov * 0.5 * test::kDeg);
    constexpr double      kAspect = 1280.0 / 720.0;

    // Центральная часть экрана, которая должна остаться свободной, когда ружьё наготове.
    constexpr double      kCentre = 0.15;      // доли половины кадра

    // Доли половины кадра для лучей в прицеле: на волос ниже и выше прицельной линии и сквозь
    // столбики целика (на 8,7 пикселя от глаза столбик шириной 0,2 пикселя виден под 0,02-0,04).
    constexpr double      kJustOffAxis = 0.01;
    constexpr double      kThroughPost = 0.03;

    // Правая рука 4x12x4 в осях руки: кисть - верхний конец, локоть - нижний.
    const osg::Vec3d      kArmCenter {0.0, -6.0, 0.0};
    const osg::Vec3d      kArmSize {4.0, 12.0, 4.0};

    // Взгляд персонажа: точка глаз в начале координат, без поворота. Оси мира совпадают с осями взгляда.
    const osg::Matrixd    kHead;

    // Часть модели в осях камеры, в пикселях скина.
    struct Placed
    {
        osg::Vec3d         center;
        osg::Vec3d         size;
        osg::Matrixd       frame;
        const char*        name;
    };

    struct Hit
    {
        double             distance;       // пиксель, от глаза до первого входа в модель
        osg::Vec3d         center;         // центр части, в которую луч вошёл
        const char*        name;
    };

    // Ось рамки с номером _axis (0 - X, 1 - Y, 2 - Z): строка поворота.
    osg::Vec3d axis(const osg::Matrixd& _frame, int _axis)
    {
        return osg::Vec3d(_frame(_axis, 0), _frame(_axis, 1), _frame(_axis, 2));
    }

    // Та же рамка в пикселях скина: оси не меняются, начало пересчитано из метров.
    osg::Matrixd in_pixels(const osg::Matrixd& _frame)
    {
        osg::Matrixd result = _frame;
        result.setTrans(_frame.getTrans() / kPixel);

        return result;
    }

    // Поза камеры для прицела _aim: камера ушла от точки глаз к точке прицела, линейно по прицелу, -
    // так её ведёт решатель (параметр eye_offset_aim). Ориентация - взгляд.
    osg::Matrixd camera_at(double _aim)
    {
        const WeaponModel weapon;

        osg::Matrixd camera;
        camera.setTrans(weapon.sight_offset() * _aim);

        return camera;
    }

    // Модель оружия в осях камеры для прицела _aim: ружьё и правая рука.
    std::vector<Placed> model(double _aim)
    {
        const WeaponModel weapon;
        const osg::Matrixd rifle = in_pixels(weapon.rifle_frame(camera_at(_aim), kHead));

        std::vector<Placed> parts;
        for (const RiflePart& part : rifle_parts())
            parts.push_back({part.center, part.size, rifle, "rifle"});

        parts.push_back({kArmCenter, kArmSize, in_pixels(weapon.arm_frame()) * rifle, "arm"});

        return parts;
    }

    // Точка ружья или руки (в осях ружья, пиксели) в осях камеры, в пикселях.
    osg::Vec3d seen(double _aim, const osg::Vec3d& _on_rifle)
    {
        const WeaponModel weapon;

        return _on_rifle * kPixel * weapon.rifle_frame(camera_at(_aim), kHead) / kPixel;
    }

    // Позиция точки в осях камеры на экране: (вверх, вправо) в долях половины кадра, 0 - центр.
    osg::Vec2d on_screen(const osg::Vec3d& _point)
    {
        return osg::Vec2d(_point[1] / (_point[0] * kTanHalfFov), _point[2] / (_point[0] * kTanHalfFov * kAspect));
    }

    bool inside(const osg::Vec3d& _point, const Placed& _part)
    {
        const osg::Vec3d offset = _point - _part.frame.getTrans();

        for (int i = 0; i < 3; ++i)
        {
            if (std::abs(offset * axis(_part.frame, i) - _part.center[i]) > _part.size[i] * 0.5)
                return false;
        }

        return true;
    }

    // Первый вход луча из глаза в экранную точку с долями _down по высоте и _right по ширине.
    std::optional<Hit> first_hit(const std::vector<Placed>& _model, double _down, double _right)
    {
        const osg::Vec3d direction(1.0, -_down * kTanHalfFov, _right * kTanHalfFov * kAspect);

        for (double distance = kStep; distance < kReach; distance += kStep)
        {
            for (const Placed& part : _model)
            {
                if (inside(direction * distance, part))
                    return Hit{distance, part.center, part.name};
            }
        }

        return std::nullopt;
    }

    // Шейка ложи - рукоять: деревянная часть в 6-8 пикселях от торца приклада.
    osg::Vec3d grip_center()
    {
        for (const RiflePart& part : rifle_parts())
        {
            if (part.material == RifleMaterial::wood && part.center[0] > 6.0 && part.center[0] < 8.0)
                return part.center;
        }

        ADD_FAILURE() << "grip not found among rifle parts";

        return osg::Vec3d();
    }
}

// Смещение к прицелу приводит глаз на прицельную линию ружья: в осях ружья глаз стоит по оси ствола,
// на высоте прицела и за целиком. Само смещение уводит камеру от глаз вниз.   // ТЗ, Ф-5
TEST(WeaponModel, SightOffsetPutsTheEyeOnTheSightLine)
{
    const WeaponModel weapon;

    // Глаз (смещение к прицелу - в осях взгляда) в осях ружья, в пикселях.
    const osg::Vec3d eye = weapon.sight_offset() * osg::Matrixd::inverse(weapon.rifle_frame()) / kPixel;

    EXPECT_NEAR(eye[1], 1.05, kTolerance) << "at the sight height";
    EXPECT_NEAR(eye[2], 0.0, kTolerance) << "on the bore axis";
    EXPECT_LT(eye[0], 8.9 - 0.3) << "behind the rear sight";
    EXPECT_LT(weapon.sight_offset()[1], 0.0) << "the camera goes down to the weapon";

    // Без прицела камера стоит в точке глаз: нулевой сдвиг.
    const osg::Matrixd hip = camera_at(0.0);
    EXPECT_PRED_FORMAT3(test::VecNear, hip.getTrans(), osg::Vec3d(), kTolerance);
}

// В прицеле камера стоит на прицельной линии ружья (Ф-5): ружьё не повёрнуто, над прицелом свободно,
// сквозь прорезь взгляд доходит до мушки, а по бокам от прорези упирается в столбики целика.
TEST(WeaponModel, AimPutsTheSightAxisOnTheCameraAxis)
{
    const WeaponModel weapon;
    const osg::Matrixd rifle = weapon.rifle_frame(camera_at(1.0), kHead);

    EXPECT_PRED_FORMAT3(test::VecNear, axis(rifle, 0), osg::Vec3d(1.0, 0.0, 0.0), kTolerance);     // ствол вперёд
    EXPECT_PRED_FORMAT3(test::VecNear, axis(rifle, 1), osg::Vec3d(0.0, 1.0, 0.0), kTolerance);     // прицел вверх
    EXPECT_PRED_FORMAT3(test::VecNear, axis(rifle, 2), osg::Vec3d(0.0, 0.0, 1.0), kTolerance);     // правая сторона вправо

    const std::vector<Placed> aimed = model(1.0);
    const osg::Vec3d grip = grip_center();

    // На волос ниже прицельной линии взгляд проходит прорезь и попадает в мушку - в дальнюю
    // тёмную часть по оси ствола, а не в целик и не в коробку.
    const std::optional<Hit> through = first_hit(aimed, kJustOffAxis, 0.0);
    ASSERT_TRUE(through.has_value());
    EXPECT_GT(through->center[0], grip[0] + 6.0) << "the first thing on the sight line must be the front sight";
    EXPECT_NEAR(through->center[2], 0.0, kTolerance);

    // Над прицельной линией свободно.
    EXPECT_FALSE(first_hit(aimed, -kJustOffAxis, 0.0).has_value());

    // По бокам от прорези - столбики целика: ближние части ружья, сразу за рукоятью.
    for (const double side : {-1.0, 1.0})
    {
        SCOPED_TRACE(std::format("side {:+.0f}", side));

        const std::optional<Hit> post = first_hit(aimed, kJustOffAxis, side * kThroughPost);
        ASSERT_TRUE(post.has_value());
        EXPECT_NEAR(post->center[0], grip[0] + 2.1, 0.05) << "rear sight posts sit just ahead of the grip";
        EXPECT_GT(side * post->center[2], 0.0) << "on its own side of the notch";
        EXPECT_LT(post->distance, through->distance) << "the posts are nearer than the front sight";
    }

    // Верхушка мушки - в центре экрана, далеко за любой ближней плоскостью.
    const osg::Vec3d sight = seen(1.0, osg::Vec3d(16.05, 1.05, 0.0));
    EXPECT_NEAR(on_screen(sight)[0], 0.0, kTolerance);
    EXPECT_NEAR(on_screen(sight)[1], 0.0, kTolerance);
    EXPECT_GT(sight[0], 2.0);
}

// Наготове ружьё внизу справа: центр экрана свободен, а дуло и кисть видны в поле зрения
// прохода оружия - ниже центра и правее его.
TEST(WeaponModel, ReadyKeepsTheCentreClearAndShowsTheWeapon)
{
    const std::vector<Placed> ready = model(0.0);

    for (const double down : {-kCentre, 0.0, kCentre})
    {
        for (const double right : {-kCentre, 0.0, kCentre})
        {
            SCOPED_TRACE(std::format("down {:.2f}, right {:.2f}", down, right));
            EXPECT_FALSE(first_hit(ready, down, right).has_value()) << "the centre of the screen must stay clear";
        }
    }

    // Кисть - начало рамки руки в осях ружья.
    const WeaponModel weapon;
    const osg::Vec3d hand_on_rifle = in_pixels(weapon.arm_frame()).getTrans();

    for (const osg::Vec3d& point : {seen(0.0, osg::Vec3d(16.5, 0.0, 0.0)), seen(0.0, hand_on_rifle)})
    {
        SCOPED_TRACE(std::format("point ({:.2f}, {:.2f}, {:.2f})", point[0], point[1], point[2]));

        const osg::Vec2d screen = on_screen(point);
        EXPECT_GT(point[0], 0.0) << "ahead of the eye";
        EXPECT_LT(std::abs(screen[0]), 1.0) << "inside the view vertically";
        EXPECT_LT(screen[1], 1.0) << "inside the view horizontally";
        EXPECT_GT(screen[1], 0.0) << "to the right of the centre";
        EXPECT_LT(screen[0], 0.0) << "below the centre";
    }
}

// Камера приходит к прицелу вместе со значением прицела: мушка монотонно идёт к центру экрана и в прицеле
// стоит в нём. Само ружьё при этом не двигается - его рамка в осях взгляда одна и та же.
TEST(WeaponModel, CameraComesToTheSightMonotonically)
{
    const WeaponModel weapon;
    const osg::Vec3d front_sight(16.05, 1.05, 0.0);
    const osg::Matrixd held = weapon.rifle_frame();

    double previous = 10.0;

    for (const double aim : {0.0, 0.25, 0.5, 0.75, 1.0})
    {
        SCOPED_TRACE(std::format("aim {:.2f}", aim));

        const osg::Vec2d screen = on_screen(seen(aim, front_sight));
        const double offset = std::abs(screen[0]) + std::abs(screen[1]);

        EXPECT_GE(screen[1], 0.0) << "comes from the right";
        EXPECT_LT(offset, previous);
        previous = offset;
    }

    EXPECT_LT(previous, 0.01);
    EXPECT_TRUE(test::sameMatrix(weapon.rifle_frame(), held));
}

// Ружьё закреплено за персонажем: в осях камеры оно сдвинуто ровно на столько, насколько камера ушла
// от точки глаз, а когда камера смотрит из точки глаз - стоит там же, где в осях взгляда, при любом
// повороте взгляда.
TEST(WeaponModel, RifleStaysWithTheCharacterWhenTheCameraMoves)
{
    const WeaponModel weapon;
    const osg::Vec3d origin = in_pixels(weapon.rifle_frame()).getTrans();

    // Камера отошла от глаз на метр вперёд и на полметра вправо: ружьё в осях камеры - на столько же назад и влево.
    osg::Matrixd moved;
    moved.setTrans(osg::Vec3d(1.0, 0.0, 0.5));
    EXPECT_PRED_FORMAT3(test::VecNear, in_pixels(weapon.rifle_frame(moved, kHead)).getTrans(),
                        origin - osg::Vec3d(1.0 / kPixel, 0.0, 0.5 / kPixel), kTolerance);

    // Повёрнутый взгляд и камера в точке глаз с той же ориентацией: ружьё на прежнем месте в осях взгляда.
    const osg::Matrixd head = test::makePose(1.0, 1.6, -2.0, 70.0, 15.0, 0.0);
    EXPECT_PRED_FORMAT3(test::VecNear, in_pixels(weapon.rifle_frame(head, head)).getTrans(), origin, kTolerance);
    EXPECT_PRED_FORMAT3(test::VecNear, axis(weapon.rifle_frame(head, head), 0), osg::Vec3d(1.0, 0.0, 0.0), kTolerance);
}

// Правая рука держит рукоять: кисть приложена к шейке ложи с её правой стороны и уходит
// от неё вниз и назад, к локтю.
TEST(WeaponModel, ArmHoldsTheGrip)
{
    const WeaponModel weapon;
    const osg::Matrixd arm = in_pixels(weapon.arm_frame());
    const osg::Vec3d grip = grip_center();

    const osg::Vec3d hand = arm.getTrans();
    EXPECT_LT((grip - hand).length(), kArmSize[0] * 0.5) << "the hand reaches the grip";
    EXPECT_GT(hand[2], grip[2]) << "the hand is on the right of the grip, palm to the left";

    const osg::Vec3d to_elbow = axis(arm, 1) * -1.0;
    EXPECT_LT(to_elbow[0], 0.0) << "back";
    EXPECT_LT(to_elbow[1], 0.0) << "down";
    EXPECT_NEAR(to_elbow.length(), 1.0, kTolerance);
}
