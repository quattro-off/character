// Углы камеры (ТЗ, 5.7, Р-14): модель камеры имеет ровно две угловые степени свободы - Yaw и Pitch.
// Из матрицы взгляда читается только строка «вперёд» (yawPitchFromLook), ориентация строится только
// двухугловым конструктором cameraPoseFromYawPitch(). Крен исходной матрицы отбрасывается; в сингулярной
// зоне Yaw удерживается, Pitch округляется к ±90°. Критерий 24.

#include "CameraAngles.h"
#include "CameraRig.h"
#include "testUtils.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <type_traits>
#include <utility>

namespace
{
    double pick(std::mt19937_64& _rng, double _from, double _to)
    {
        return std::uniform_real_distribution<double>(_from, _to)(_rng);
    }

    osg::Vec3d forward(const osg::Matrixd& _m)
    {
        return osg::Vec3d(_m(0, 0), _m(0, 1), _m(0, 2));
    }

    // Есть ли у типа член roll: идиома обнаружения члена (SFINAE).
    template <typename Type, typename = void>
    struct HasRoll : std::false_type {};

    template <typename Type>
    struct HasRoll<Type, std::void_t<decltype(std::declval<Type&>().roll)>> : std::true_type {};

    double rotationDifference(const osg::Matrixd& _a, const osg::Matrixd& _b)
    {
        double worst = 0.0;
        for (int row = 0; row < 3; ++row)
            for (int column = 0; column < 3; ++column)
                worst = std::max(worst, std::abs(_a(row, column) - _b(row, column)));
        return worst;
    }

    // Разность углов, приведённая к (-180°, 180°], рад.
    double angleDifference(double _a, double _b)
    {
        return std::remainder(_a - _b, 2.0 * test::kPi);
    }

    // Допуск для позы вне сингулярной зоны: вне зоны углы восстанавливаются с погрешностью 2e-13 рад при |Pitch| до 90°,
    // а у самой границы зоны погрешность растёт как 6e-16/|cos(Pitch)| (измерено: не более 5,3e-16/|cos|).
    double zoneBound(double _horizontal)
    {
        return std::max(2e-13, 6e-16 / std::max(_horizontal, 2e-6));
    }
}

// Р-14: в модели камеры нет третьей угловой степени свободы. Каналов поездки позы шесть; в состоянии, вводе,
// выводе и конфигурации камеры нет поля Roll.
static_assert(PanelTransitionState::channel_count == 6);
static_assert(!HasRoll<CameraInput>::value);
static_assert(!HasRoll<CameraOutput>::value);
static_assert(!HasRoll<CameraState>::value);
static_assert(!HasRoll<FreeCameraState>::value);
static_assert(!HasRoll<CameraConfig>::value);
static_assert(yaw_pitch_singular_zone == 2e-6);

// Конвенция mathCompat.h: нулевая ориентация смотрит вдоль +X, вверх - +Y, вправо - +Z; положительный Yaw поворачивает
// взгляд от +X к +Z, положительный Pitch поднимает его к +Y. Строка «вперёд» - та же формула, что в разделе 6 ТЗ;
// оси ортонормированы; вертикальная составляющая «вверх» равна cos(Pitch).   // ТЗ, 5.7, Р-14
TEST(CameraAngles, ConstructorFollowsTheConvention)
{
    const osg::Vec3d position(1.0, -2.0, 3.0);
    const osg::Matrixd zero = cameraPoseFromYawPitch(position, 0.0, 0.0);

    EXPECT_PRED_FORMAT3(test::VecNear, zero.getTrans(), position, 0.0);
    EXPECT_PRED_FORMAT3(test::VecNear, forward(zero), osg::Vec3d(1.0, 0.0, 0.0), 1e-12);
    EXPECT_PRED_FORMAT3(test::VecNear, osg::Vec3d(zero(1, 0), zero(1, 1), zero(1, 2)), osg::Vec3d(0.0, 1.0, 0.0), 1e-12);
    EXPECT_PRED_FORMAT3(test::VecNear, osg::Vec3d(zero(2, 0), zero(2, 1), zero(2, 2)), osg::Vec3d(0.0, 0.0, 1.0), 1e-12);

    const double right = 0.5 * test::kPi;
    const osg::Matrixd turned = cameraPoseFromYawPitch(position, right, 0.0);
    EXPECT_PRED_FORMAT3(test::VecNear, forward(turned), osg::Vec3d(0.0, 0.0, 1.0), 1e-12);      // Yaw +90° - взгляд вдоль +Z

    const osg::Matrixd up = cameraPoseFromYawPitch(position, 0.0, right);
    EXPECT_PRED_FORMAT3(test::VecNear, forward(up), osg::Vec3d(0.0, 1.0, 0.0), 1e-12);          // Pitch +90° - взгляд вверх

    std::mt19937_64 rng(2400);
    double worst_axes = 0.0;
    double worst_forward = 0.0;
    double worst_up = 0.0;
    double worst_roll = 0.0;
    for (int sample = 0; sample < 100000; ++sample)
    {
        const double yaw = pick(rng, -test::kPi, test::kPi);
        const double pitch = pick(rng, -0.5 * test::kPi, 0.5 * test::kPi);
        const osg::Matrixd pose = cameraPoseFromYawPitch(position, yaw, pitch);

        const osg::Vec3d f = forward(pose);
        const osg::Vec3d u(pose(1, 0), pose(1, 1), pose(1, 2));
        const osg::Vec3d r(pose(2, 0), pose(2, 1), pose(2, 2));

        worst_axes = std::max({worst_axes, std::abs(f.length() - 1.0), std::abs(u.length() - 1.0), std::abs(r.length() - 1.0),
                               std::abs(f * u), std::abs(f * r), std::abs(u * r)});
        worst_forward = std::max(worst_forward, (f - lookDirection(yaw, pitch)).length());
        worst_up = std::max(worst_up, std::abs(u[1] - std::cos(pitch)));
        worst_roll = std::max(worst_roll, std::abs(test::anglesOf(pose)[2]));
    }

    test::note(std::format("cameraPoseFromYawPitch, 100000 random angles: axes {:.2e} from orthonormal, forward {:.2e} from the formula, "
                           "up vertical {:.2e} from cos(pitch), roll {:.2e} deg", worst_axes, worst_forward, worst_up, worst_roll));
    EXPECT_LE(worst_axes, 1e-12);
    EXPECT_LE(worst_forward, 1e-12);
    EXPECT_LE(worst_up, 1e-12);
    EXPECT_LE(worst_roll, 1e-9);

    // На пределе наклона 85° вертикальная составляющая «вверх» - 0,087; на 90° она нулевая (ТЗ, 5.6).
    EXPECT_NEAR(cameraPoseFromYawPitch(position, 0.0, 85.0 * test::kDeg)(1, 1), 0.087, 1e-3);
    EXPECT_NEAR(up(1, 1), 0.0, 1e-12);
}

// Критерий 24, вне сингулярной зоны: Yaw и Pitch читаются из строки «вперёд» и восстанавливаются с погрешностью
// не более 2·10⁻¹³ рад (при |Pitch| до 89°); направление Forward и вся матрица без крена - в пределах 2·10⁻¹³;
// крен исходной матрицы до 30° (и больше) на направление Forward не влияет.   // ТЗ, критерий 24
TEST(CameraAngles, RoundTripOutsideTheZone)
{
    std::mt19937_64 rng(2401);
    double worst_yaw = 0.0;
    double worst_pitch = 0.0;
    double worst_forward = 0.0;
    double worst_matrix = 0.0;

    for (int sample = 0; sample < 100000; ++sample)
    {
        const int kind = sample % 3;
        const double yaw = pick(rng, -180.0, 180.0);
        const double pitch = pick(rng, -89.0, 89.0);
        const double roll = kind == 0 ? 0.0 : kind == 1 ? pick(rng, -30.0, 30.0) : pick(rng, -180.0, 180.0);

        const osg::Matrixd plain = test::makePose(0.0, 0.0, 0.0, yaw, pitch, 0.0);
        const osg::Matrixd rolled = test::makePose(0.0, 0.0, 0.0, yaw, pitch, roll);

        const YawPitch angles = test::yawPitchOf(rolled, 0.0);
        const osg::Matrixd restored = cameraPoseFromYawPitch(osg::Vec3d(), angles[yaw_index], angles[pitch_index]);

        worst_yaw = std::max(worst_yaw, std::abs(angleDifference(angles[yaw_index], yaw * test::kDeg)));
        worst_pitch = std::max(worst_pitch, std::abs(angles[pitch_index] - pitch * test::kDeg));
        worst_forward = std::max(worst_forward, (forward(rolled) - forward(restored)).length());
        worst_matrix = std::max(worst_matrix, rotationDifference(plain, restored));
    }

    test::note(std::format("two-angle extraction, 100000 looks with |pitch| <= 89 deg (roll 0, up to 30 and up to 180 deg): "
                           "yaw {:.2e} rad, pitch {:.2e} rad, forward {:.2e}, roll-free matrix {:.2e}",
                           worst_yaw, worst_pitch, worst_forward, worst_matrix));
    EXPECT_LE(worst_yaw, 2e-13);
    EXPECT_LE(worst_pitch, 2e-13);
    EXPECT_LE(worst_forward, 2e-13);
    EXPECT_LE(worst_matrix, 2e-13);
}

// Критерий 24, сингулярность: внутри зоны (горизонтальная проекция Forward короче 2·10⁻⁶) Pitch округляется точно
// к +90° или −90° по знаку вертикальной составляющей, Yaw сохраняется из предыдущего кадра - скачка Yaw нет,
// отдельный канал крена не создаётся; направление Forward - в пределах 2·10⁻⁶ (у границы зоны) и 4·10⁻¹⁶ на полюсе.
// Сразу за зоной погрешность плавно растёт как 6·10⁻¹⁶/|cos(Pitch)|.   // ТЗ, критерий 24, 5.7
TEST(CameraAngles, InsideTheZoneYawIsHeldAndPitchIsRounded)
{
    std::mt19937_64 rng(2402);

    // Горизонтальная проекция взгляда: от явного нуля (полюс) до границы зоны и чуть за неё.
    const double horizontals[] = {0.0, 1e-12, 1e-9, 1e-6, 1.9e-6, 2.1e-6, 3e-6, 1e-5, 1e-4, 1e-3};

    double worst_inside = 0.0;            // наибольшая ошибка Forward внутри зоны
    double worst_at_pole = 0.0;           // та же на полюсе
    double worst_outside_ratio = 0.0;     // вне зоны: ошибка матрицы, умноженная на |cos(Pitch)|
    int inside_samples = 0;

    for (const double horizontal : horizontals)
    {
        for (int sample = 0; sample < 20000; ++sample)
        {
            const double sign = sample % 2 == 0 ? 1.0 : -1.0;
            const double yaw = pick(rng, -180.0, 180.0);
            const double pitch = sign * (90.0 - horizontal * test::kRad);
            const double roll = sample % 3 == 0 ? pick(rng, -30.0, 30.0) : 0.0;
            const double previous_yaw = pick(rng, -6.0, 6.0);        // произвольный Yaw предыдущего кадра, рад

            const osg::Matrixd look = test::makePose(0.0, 0.0, 0.0, yaw, pitch, roll);
            const osg::Matrixd plain = test::makePose(0.0, 0.0, 0.0, yaw, pitch, 0.0);
            const double actual = std::hypot(look(0, 0), look(0, 2));    // фактическая длина горизонтальной проекции

            const YawPitch angles = test::yawPitchOf(look, previous_yaw);
            const osg::Matrixd restored = cameraPoseFromYawPitch(osg::Vec3d(), angles[yaw_index], angles[pitch_index]);
            const double forward_error = (forward(look) - forward(restored)).length();

            ASSERT_GE(actual, 0.0);
            if (actual < yaw_pitch_singular_zone)
            {
                // Внутри зоны: Pitch ровно ±90°, Yaw ровно прежний, направление Forward - в пределах длины проекции.
                ++inside_samples;
                EXPECT_EQ(angles[pitch_index], sign * 0.5 * test::kPi) << "horizontal " << horizontal;
                EXPECT_EQ(angles[yaw_index], previous_yaw) << "horizontal " << horizontal;

                worst_inside = std::max(worst_inside, forward_error);
                if (horizontal == 0.0)
                    worst_at_pole = std::max(worst_at_pole, forward_error);

                EXPECT_LE(forward_error, yaw_pitch_singular_zone + 1e-12) << "horizontal " << horizontal;
            }
            else
            {
                // Вне зоны: обычное извлечение, погрешность - не хуже 6e-16, делённых на длину проекции.
                EXPECT_NEAR(angleDifference(angles[yaw_index], yaw * test::kDeg), 0.0, zoneBound(actual)) << "horizontal " << horizontal;
                EXPECT_NEAR(angles[pitch_index], pitch * test::kDeg, zoneBound(actual)) << "horizontal " << horizontal;

                const double ratio = rotationDifference(plain, restored) * actual;
                worst_outside_ratio = std::max(worst_outside_ratio, ratio);
                EXPECT_LE(ratio, 6e-16) << "horizontal " << horizontal;
            }
        }
    }

    test::note(std::format("singular zone (2e-6): {} looks inside, forward error at most {:.2e} inside, {:.2e} at the pole; "
                           "just outside: matrix error |cos(pitch)| at most {:.2e}", inside_samples, worst_inside, worst_at_pole,
                           worst_outside_ratio));
    EXPECT_GT(inside_samples, 0);
    EXPECT_LE(worst_inside, 2e-6 + 1e-12);
    EXPECT_LE(worst_at_pole, 1e-15);
    EXPECT_LE(worst_outside_ratio, 6e-16);
}

// Критерий 24, Yaw через ±180° и эквивалентные представления: Yaw разворачивается к ближайшему эквиваленту
// относительно предыдущего значения - взгляд, проходящий через 180°, не даёт скачка; матрицы с Yaw, отличающимся
// на целое число оборотов, - одна и та же ориентация.   // ТЗ, 5.2, 5.7, критерий 24
TEST(CameraAngles, YawIsUnwrappedAcross180Degrees)
{
    double previous = 179.0 * test::kDeg;
    double worst_step = 0.0;

    for (int frame = 1; frame <= 60; ++frame)
    {
        const double yaw = 179.0 + 3.0 * double(frame);           // через 180° и дальше, до 359°
        const YawPitch angles = test::yawPitchOf(test::makePose(0.0, 0.0, 0.0, yaw, 10.0, 0.0), previous);

        // Шаг угла - шаг пути (3°), скачка на 360° нет.
        EXPECT_LE(std::abs(angles[yaw_index] - previous), 3.0 * test::kDeg + 1e-9) << "frame " << frame;
        EXPECT_NEAR(angleDifference(angles[yaw_index], yaw * test::kDeg), 0.0, 2e-13) << "frame " << frame;
        worst_step = std::max(worst_step, std::abs(std::abs(angles[yaw_index] - previous) - 3.0 * test::kDeg));
        previous = angles[yaw_index];
    }

    EXPECT_NEAR(previous, 359.0 * test::kDeg, 1e-9);

    // Эквивалентные представления: Yaw, отличающийся на целое число оборотов, даёт ту же строку «вперёд».
    std::mt19937_64 rng(2403);
    double worst_equivalent = 0.0;
    for (int sample = 0; sample < 20000; ++sample)
    {
        const double yaw = pick(rng, -180.0, 180.0);
        const double pitch = pick(rng, -89.0, 89.0);
        const int turns = int(pick(rng, -3.0, 3.0));

        const osg::Matrixd plain = test::makePose(0.0, 0.0, 0.0, yaw, pitch, 0.0);
        const osg::Matrixd turned = test::makePose(0.0, 0.0, 0.0, yaw + 360.0 * double(turns), pitch, 0.0);

        worst_equivalent = std::max(worst_equivalent, (forward(plain) - forward(turned)).length());

        // Извлечение выбирает эквивалент, ближайший к предыдущему Yaw.
        const double previous_yaw = yaw * test::kDeg + 360.0 * test::kDeg * double(turns);
        const YawPitch angles = test::yawPitchOf(plain, previous_yaw);
        EXPECT_NEAR(angles[yaw_index], previous_yaw, 2e-13) << "sample " << sample;
    }

    test::note(std::format("yaw across 180 deg: 60 frames, largest step deviation {:.2e} rad; equivalent representations: "
                           "forward differs by {:.2e}", worst_step, worst_equivalent));
    EXPECT_LE(worst_step, 2e-13);
    EXPECT_LE(worst_equivalent, 2e-13);
}

// Критерий 24, непрерывность: путь через полюс (Pitch 89,9° -> 90° -> 89,9°, Yaw 0° -> 20°, крен 0° -> −10°)
// не даёт скачков углов между соседними кадрами и разрыва матрицы: внутри зоны Yaw держится, на выходе
// продолжает с того же значения.   // ТЗ, критерий 24
TEST(CameraAngles, PathThroughThePoleStaysContinuous)
{
    for (const int frames : {2000, 4000})
    {
        SCOPED_TRACE(std::format("{} frames", frames));

        YawPitch previous {0.0, 89.9 * test::kDeg};
        osg::Matrixd last = cameraPoseFromYawPitch(osg::Vec3d(), previous[yaw_index], previous[pitch_index]);

        double worst_step = 0.0;          // наибольшее изменение углов за кадр, рад
        double worst_matrix = 0.0;        // наибольшее изменение матрицы за кадр
        int zone_frames = 0;

        for (int frame = 1; frame <= frames; ++frame)
        {
            const double t = double(frame) / double(frames);
            const double pitch = 89.9 + (90.0 - 89.9) * (1.0 - std::abs(2.0 * t - 1.0));
            const osg::Matrixd look = test::makePose(0.0, 0.0, 0.0, 20.0 * t, pitch, -10.0 * t);

            const YawPitch angles = test::yawPitchOf(look, previous[yaw_index]);
            const osg::Matrixd restored = cameraPoseFromYawPitch(osg::Vec3d(), angles[yaw_index], angles[pitch_index]);
            const double horizontal = std::hypot(look(0, 0), look(0, 2));

            worst_step = std::max(worst_step, std::abs(angles[yaw_index] - previous[yaw_index]));
            worst_step = std::max(worst_step, std::abs(angles[pitch_index] - previous[pitch_index]));
            worst_matrix = std::max(worst_matrix, rotationDifference(restored, last));
            zone_frames += horizontal < yaw_pitch_singular_zone ? 1 : 0;

            previous = angles;
            last = restored;
        }

        // Шаг Yaw на пути - 20° за все кадры (0,01° или 0,005° за кадр); пока взгляд в зоне, Yaw стоит, а на выходе
        // догоняет сразу - не больше чем на удвоенный шаг пути с запасом на ширину зоны.
        const double path_step = 20.0 * test::kDeg / double(frames);
        const double zone_share = yaw_pitch_singular_zone / (0.1 * test::kDeg);      // доля пути внутри зоны

        test::note(std::format("pole path over {} frames ({} in the zone): angles change at most {:.2e} rad per frame, matrix step {:.2e}",
                               frames, zone_frames, worst_step, worst_matrix));
        EXPECT_GT(zone_frames, 0);
        EXPECT_LE(worst_step, path_step * (2.0 + 4.0 * zone_share * double(frames)) + 2e-13);
        EXPECT_LE(worst_matrix, 1e-3);
    }
}

// Переход по углам не создаёт крена (ТЗ, 5.7): возврат из орбитальной камеры идёт вокруг персонажа по Yaw и Pitch,
// и на всём пути ориентация - уровень, построенная двухугловым конструктором. Смешивание одним кватернионом
// давало бы крен посередине пути.   // ТЗ, критерий 16
TEST(CameraAngles, AngleTransitionHasNoRoll)
{
    const double step = 1.0 / 60.0;
    const osg::Matrixd head = test::kLevelHead;               // взгляд вдоль +X

    // Орбитальная камера: разворот на 120°, наклон +70°, расстояние 3 м.
    test::Stand stand;
    stand.settle(head, step, 2.0, 0.0);

    CameraInput turn = test::makeInput(head, step, 2.0, 0.0);
    turn.free_yaw_delta = 120.0 * test::kDeg;
    turn.free_pitch_delta = 70.0 * test::kDeg;
    stand.step(turn);
    test::runUntilStill(stand, head, step, 2.0, 0.0);

    // Возврат к третьему виду: 60 кадров по углам.
    stand.step(head, step, 1.0, 0.0);
    double worst_roll = 0.0;
    double worst_pose = 0.0;
    for (int frame = 0; frame < 120; ++frame)
    {
        const test::Step s = stand.step(head, step, 1.0, 0.0);

        worst_roll = std::max(worst_roll, std::abs(test::anglesOf(s.output.pose)[2]));

        // Ориентация выхода - двухугловая: совпадает с конструктором, собранным из её же Yaw/Pitch.
        const YawPitch angles = test::yawPitchOf(s.output.pose, 0.0);
        worst_pose = std::max(worst_pose, test::matrixDifference(s.output.pose,
                                                                 cameraPoseFromYawPitch(s.output.pose.getTrans(), angles[yaw_index], angles[pitch_index])));
        if (!s.output.moving)
            break;
    }

    test::note(std::format("orbit return by angles (120 deg, 70 deg): roll at most {:.2e} deg, pose {:.2e} from the two-angle constructor",
                           worst_roll, worst_pose));
    EXPECT_LE(worst_roll, 1e-9);
    EXPECT_LE(worst_pose, 1e-12);
}
