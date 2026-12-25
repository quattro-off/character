// Математика позы (ТЗ, 5.7): пара make_pose()/pose_angles(), непрерывное разложение и его поведение
// у полюса. Критерий 24.

#include "testUtils.h"

#include <gtest/gtest.h>

#include <cmath>
#include <random>

namespace
{
    double pick(std::mt19937_64& _rng, double _from, double _to)
    {
        return std::uniform_real_distribution<double>(_from, _to)(_rng);
    }

    // Путь через полюс: pitch от _start до 90° и назад за _frames кадров, yaw от 0° до 20°, roll от 0° до -10°.
    struct PolePath
    {
        double          inside;         // наибольшее изменение углов за кадр, град, пока поза в области и остаётся в ней
        double          outside;        // то же вне области и на входе в неё и выходе
        double          plain;          // наибольшее изменение углов за кадр у разложения без прежних углов
        double          matrix;         // наибольшее изменение матрицы за кадр
        int             zone_frames;    // кадров внутри сингулярной области
    };

    PolePath polePath(int _frames, double _start)
    {
        // Сингулярная область: |cos(pitch)| < 2e-6 (ТЗ, 5.7).
        constexpr double    zone = 2e-6;

        osg::Vec3d previous(0.0, 0.0, 0.0);
        osg::Vec3d previous_plain(0.0, 0.0, 0.0);
        osg::Matrixd last = test::makePose(0.0, 0.0, 0.0, 0.0, _start, 0.0);
        bool inside = false;
        PolePath result {0.0, 0.0, 0.0, 0.0, 0};

        for (int frame = 0; frame <= _frames; ++frame)
        {
            const double t = double(frame) / double(_frames);
            const double pitch = _start + (90.0 - _start) * (1.0 - std::abs(2.0 * t - 1.0));
            const osg::Matrixd matrix = test::makePose(0.0, 0.0, 0.0, 20.0 * t, pitch, -10.0 * t);
            const osg::Vec3d angles = test::anglesOf(matrix, previous);
            const osg::Vec3d plain = test::anglesOf(matrix);
            const bool now_inside = std::abs(std::cos(pitch * test::kDeg)) < zone;

            if (frame > 0)
            {
                const double step = (angles - previous).length();
                double& worst = inside && now_inside ? result.inside : result.outside;
                worst = std::max(worst, step);
                result.plain = std::max(result.plain, (plain - previous_plain).length());
                result.matrix = std::max(result.matrix, test::rotationDifference(matrix, last));
            }

            inside = now_inside;
            result.zone_frames += now_inside ? 1 : 0;
            previous = angles;
            previous_plain = plain;
            last = matrix;
        }

        return result;
    }
}

// Углы читаются из позы обратно: yaw и roll в диапазоне ±180°, pitch в диапазоне ±90°.
TEST(PoseMath, AnglesRoundTrip)
{
    std::mt19937_64 rng(2401);

    for (int sample = 0; sample < 1000; ++sample)
    {
        const double yaw = pick(rng, -180.0, 180.0);
        const double pitch = pick(rng, -89.0, 89.0);
        const double roll = pick(rng, -180.0, 180.0);

        const osg::Vec3d angles = test::anglesOf(test::makePose(1.0, 2.0, 3.0, yaw, pitch, roll));

        ASSERT_GE(angles[0], -180.0);
        ASSERT_LE(angles[0], 180.0);
        EXPECT_NEAR(angles[0], yaw, 1e-9);
        EXPECT_NEAR(angles[1], pitch, 1e-9);
        EXPECT_NEAR(angles[2], roll, 1e-9);
    }
}

// Матрица восстанавливается по непрерывному разложению: вне сингулярной области не хуже
// 1e-11 + 3e-15/|cos(pitch)|, внутри области - 2e-6, на полюсе - 1e-12.   // ТЗ, критерий 24
TEST(PoseMath, ContinuousAnglesRestoreMatrix)
{
    std::mt19937_64 rng(2402);
    double worst_common = 0.0;
    double worst_near = 0.0;
    double worst_pole = 0.0;

    for (int sample = 0; sample < 60000; ++sample)
    {
        const double yaw = pick(rng, -180.0, 180.0);
        const double roll = pick(rng, -180.0, 180.0);
        const int kind = sample % 3;
        double pitch = pick(rng, -89.9, 89.9);

        // У полюса: |cos(pitch)| от 1e-2 до 1e-6; или ровно полюс.
        if (kind == 1)
            pitch = (sample % 2 == 0 ? 1.0 : -1.0) * (90.0 - std::pow(10.0, -pick(rng, 2.0, 6.0)) * test::kRad);
        if (kind == 2)
            pitch = sample % 2 == 0 ? 90.0 : -90.0;

        const osg::Matrixd matrix = test::makePose(0.0, 0.0, 0.0, yaw, pitch, roll);
        const osg::Vec3d angles = test::anglesOf(matrix, osg::Vec3d(0.0, 0.0, 0.0));
        const osg::Matrixd restored = test::makePose(0.0, 0.0, 0.0, angles[0], angles[1], angles[2]);

        const double error = test::rotationDifference(matrix, restored);
        const double cosine = std::abs(std::cos(pitch * test::kDeg));
        double bound = 0.0;

        if (kind == 2)
        {
            bound = 1e-12;
            worst_pole = std::max(worst_pole, error);
        }
        else if (kind == 0)
        {
            bound = 1e-11 + 3e-15 / cosine;
            worst_common = std::max(worst_common, error);
        }
        else
        {
            bound = cosine < 2e-6 ? 2e-6 : 1e-11 + 3e-15 / cosine;
            worst_near = std::max(worst_near, error);
        }

        if (error > bound)
            ADD_FAILURE() << "sample " << sample << ": pitch " << pitch << " deg, |cos| " << cosine
                          << ", matrix error " << error << " above " << bound;
    }

    test::note(std::format("matrix restored from continuous angles: {:.2e} far from the pole, {:.2e} near it, {:.2e} at the pole",
                           worst_common, worst_near, worst_pole));
}

// Два пути через полюс - 89,65° -> 90° -> назад за 2000 кадров и 89,9° -> 90° -> назад за 4000 кадров,
// yaw 0° -> 20°, roll 0° -> -10°. Пока поза не покидает сингулярную область и пока в ней остаётся, углы
// меняются за кадр не больше чем на 0,02°, а матрица непрерывна; на выходе допустим один скачок yaw
// и roll до 1,4°.   // ТЗ, критерий 24
TEST(PoseMath, PathsThroughPoleStayContinuous)
{
    const PolePath slow = polePath(4000, 89.9);
    const PolePath fast = polePath(2000, 89.65);

    test::note(std::format("pole path 89.9 -> 90 -> 89.9 ({} frames in the zone): {:.4f} deg per frame inside, "
                           "{:.4f} deg at the boundaries, matrix step {:.2e}; plain pose_angles {:.4f} deg per frame",
                           slow.zone_frames, slow.inside, slow.outside, slow.matrix, slow.plain));
    test::note(std::format("pole path 89.65 -> 90 -> 89.65 ({} frames in the zone): {:.4f} deg per frame inside, "
                           "{:.4f} deg at the boundaries, matrix step {:.2e}; plain pose_angles {:.4f} deg per frame",
                           fast.zone_frames, fast.inside, fast.outside, fast.matrix, fast.plain));

    // Оба пути действительно проходят через область.
    EXPECT_GT(slow.zone_frames, 0);
    EXPECT_GT(fast.zone_frames, 0);

    EXPECT_LE(slow.inside, 0.02 + 1e-9);
    EXPECT_LE(fast.inside, 0.02 + 1e-9);

    EXPECT_LE(slow.outside, 1.4 + 0.05);
    EXPECT_LE(fast.outside, 1.4 + 0.05);

    EXPECT_LE(slow.matrix, 1e-3);
    EXPECT_LE(fast.matrix, 1e-3);
}

// Непрерывное разложение разворачивает углы: yaw, прошедший через 180°, не скачет на 360°.   // ТЗ, 5.2, 5.7
TEST(PoseMath, ContinuousAnglesAreUnwrapped)
{
    osg::Vec3d previous(179.0, 0.0, 0.0);
    double worst = 0.0;

    for (int frame = 1; frame <= 60; ++frame)
    {
        const double yaw = 179.0 + 3.0 * double(frame);           // через 180° и дальше, до 359°
        const osg::Vec3d angles = test::anglesOf(test::makePose(0.0, 0.0, 0.0, yaw, 0.0, 0.0), previous);

        worst = std::max(worst, (angles - previous).length());
        previous = angles;
    }

    EXPECT_LE(worst, 3.0 + 1e-9);
    EXPECT_NEAR(previous[0], 359.0, 1e-9);
}

// В сингулярной области yaw удерживается равным прежнему, pitch равен ±90°, а матрица восстанавливается;
// если прежних углов нет, yaw равен нулю.   // ТЗ, 5.7
TEST(PoseMath, AnglesInsideZoneHoldYaw)
{
    for (const double sign : {1.0, -1.0})
    {
        SCOPED_TRACE(std::format("pole {}", sign * 90.0));

        const osg::Matrixd pole = test::makePose(0.0, 0.0, 0.0, 30.0, sign * 90.0, 0.0);
        const osg::Vec3d angles = test::anglesOf(pole, osg::Vec3d(30.0, sign * 89.9, 5.0));

        EXPECT_NEAR(angles[1], sign * 90.0, 1e-12);
        EXPECT_NEAR(angles[0], 30.0, 1e-12);
        EXPECT_LE(test::rotationDifference(test::makePose(0.0, 0.0, 0.0, angles[0], angles[1], angles[2]), pole), 1e-12);

        const osg::Vec3d zero = test::anglesOf(pole, osg::Vec3d(0.0, 0.0, 0.0));
        EXPECT_NEAR(zero[0], 0.0, 1e-12);
        EXPECT_NEAR(zero[1], sign * 90.0, 1e-12);
    }
}
