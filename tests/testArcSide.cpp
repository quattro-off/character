// Выбор стороны дуги-обхода (ТЗ, 5.3) по правилу азимута: A_t - горизонтальное направление
// взгляда из позы глаз, A_d - горизонтальное направление от текущей позиции камеры к точке
// глаз (направление, куда едет камера). Сторона - знак Y векторного произведения A_t x A_d:
// +1 изгиб вдоль локальной правой оси камеры, -1 против неё. Для сонаправленных векторов
// бокового сигнала нет - выбрана стабильная сторона (+1). Сравнение зазоров до расширенного
// AABB отложено (задача на паузе) и здесь не проверяется.
// Решение принимается один раз на отрезок view и держится до его конца (ТЗ, 5.3, Р-2).

#include "testUtils.h"

#include <gtest/gtest.h>

#include <format>

namespace
{
    // Положение камеры в осях головы (вперёд, вверх, вправо) относительно точки глаз.
    osg::Vec3d in_head_axes(const osg::Matrixd& _head, const osg::Vec3d& _point)
    {
        const osg::Vec3d offset = _point - _head.getTrans();
        return osg::Vec3d(offset * osg::Vec3d(_head(0, 0), _head(0, 1), _head(0, 2))
                        , offset * osg::Vec3d(_head(1, 0), _head(1, 1), _head(1, 2))
                        , offset * osg::Vec3d(_head(2, 0), _head(2, 1), _head(2, 2)));
    }
}

TEST(ArcSide, SignOfCrossProductY)
{
    // A_t вдоль +X, A_d уходит в +Z: cross.y = a_t.z*a_d.x - a_t.x*a_d.z = -1, сторона -1.
    EXPECT_EQ(select_arc_side(osg::Vec3d(1.0, 0.0, 0.0), osg::Vec3d(0.0, 0.0, 1.0)), -1);

    // A_d уходит в -Z: cross.y > 0, сторона +1.
    EXPECT_EQ(select_arc_side(osg::Vec3d(1.0, 0.0, 0.0), osg::Vec3d(0.0, 0.0, -1.0)), 1);
}

TEST(ArcSide, BulgeTowardLookSide)
{
    // Камера позади персонажа и смотрит вдоль +X (правая ось - +Z). Персонаж смотрит в свою
    // правую сторону (+Z): дуга изгибается туда же (+1); в левую (-Z) - против (+Z), сторона -1.
    EXPECT_EQ(select_arc_side(osg::Vec3d(0.0, 0.0, 1.0), osg::Vec3d(3.0, 0.0, 0.0)), 1);
    EXPECT_EQ(select_arc_side(osg::Vec3d(0.0, 0.0, -1.0), osg::Vec3d(3.0, 0.0, 0.0)), -1);
}

TEST(ArcSide, ParallelKeepsStableSide)
{
    // Сонаправленные и антипараллельные векторы: cross.y == 0, бокового сигнала нет,
    // выбрана стабильная сторона (+1). Антипараллельный случай отсекается в place()
    // проверкой dot > 0, но функция на нём не падает.
    EXPECT_EQ(select_arc_side(osg::Vec3d(1.0, 0.0, 0.0), osg::Vec3d(4.0, 0.0, 0.0)), 1);
    EXPECT_EQ(select_arc_side(osg::Vec3d(1.0, 0.0, 0.0), osg::Vec3d(-4.0, 0.0, 0.0)), 1);
    EXPECT_EQ(select_arc_side(osg::Vec3d(0.0, 0.0, 1.0), osg::Vec3d(0.0, 0.0, -3.0)), 1);
}

TEST(ArcSide, SignIsScaleInvariant)
{
    // Знак зависит только от направления, не от длины: нормировка векторов не нужна.
    EXPECT_EQ(select_arc_side(osg::Vec3d(2.0, 0.0, 5.0), osg::Vec3d(0.0, 0.0, 7.0)), -1);
    EXPECT_EQ(select_arc_side(osg::Vec3d(0.4, 0.0, 1.0), osg::Vec3d(0.0, 0.0, 1.4)), -1);
}

TEST(ArcSide, AntisymmetricForNonParallel)
{
    // Перестановка векторов меняет знак стороны.
    const osg::Vec3d a(1.0, 0.0, 2.0);
    const osg::Vec3d b(3.0, 0.0, -1.0);
    EXPECT_EQ(select_arc_side(a, b), -select_arc_side(b, a));
}

TEST(ArcSide, YComponentDoesNotAffectSide)
{
    // В cross.y составляющие Y не входят: сторона от них не зависит. Но для проверки
    // dot > 0 в place() оба вектора предварительно обнуляются по Y - там вертикальная
    // составляющая сбивает знак.
    EXPECT_EQ(select_arc_side(osg::Vec3d(1.0, 0.7, 0.0), osg::Vec3d(0.0, 0.0, 1.0)),
              select_arc_side(osg::Vec3d(1.0, 0.0, 0.0), osg::Vec3d(0.0, 0.0, 1.0)));
}

// Поворот головы посреди перехода «третий вид → первый вид» не меняет путь камеры в осях головы:
// решение о дуге принято в начале отрезка и держится до его конца. Без защёлки поворот за один
// кадр в сторону дуги выключал её на один кадр, и камера делала зигзаг (до 1,3 м за кадр).   // ТЗ, 5.3, Р-2
TEST(Arc, HeadTurnDoesNotSwitchTheArc)
{
    const double step = 1.0 / 60.0;
    const osg::Matrixd level = test::kLevelHead;           // взгляд вдоль +X

    for (const int turn_frame : {7, 12, 14, 15})
    {
        for (const double turn : {10.0, 15.0, 30.0, 90.0})
        {
            SCOPED_TRACE(std::format("turn {:+.0f} deg at frame {}", turn, turn_frame));

            test::Stand plain;                              // эталон: без поворота
            plain.settle(level, step);
            test::Stand turned;
            turned.restore(plain.rig().save());
            const osg::Matrixd turned_head = test::makePose(0.0, 1.6, 0.0, turn, 0.0, 0.0);

            double worst = 0.0;
            for (int frame = 0; frame < 22; ++frame)
            {
                // До кадра поворота голова у обоих ригов прежняя.
                const osg::Matrixd head_b = frame >= turn_frame ? turned_head : level;
                const test::Step a = plain.step(level, step, 0.0, 0.0);
                const test::Step b = turned.step(head_b, step, 0.0, 0.0);

                worst = std::max(worst, (in_head_axes(head_b, b.output.pose.getTrans())
                                       - in_head_axes(level, a.output.pose.getTrans())).length());
            }

            EXPECT_LT(worst, 1e-12);
        }
    }
}

// Обращение посреди перехода: новый отрезок принимает решение заново по текущему размещению, и камера
// идёт по той же дуге назад. Путь в осях головы - аналитическая дуга C = E + v·[S + L·d(v)], где
// d(v) = cos(πv/2)·вправо + sin(πv/2)·назад для стороны +1.   // ТЗ, 5.3, Р-8
TEST(Arc, ReversalKeepsTheArc)
{
    const CameraConfig config;
    const double step = 1.0 / 60.0;
    const double arm = config.arm_length;

    test::Stand stand;
    stand.settle(test::kLevelHead, step);
    stand.step(test::kLevelHead, step, 0.0, 0.0);          // цель принята

    for (int frame = 0; frame < 10; ++frame)
        stand.step(test::kLevelHead, step, 0.0, 0.0);      // середина дуги

    const CameraState mid = stand.rig().save();
    ASSERT_TRUE(mid.arc_enabled);
    EXPECT_EQ(mid.arc_side, 1);
    EXPECT_GT(in_head_axes(test::kLevelHead, stand.rig().state().pose.getTrans())[2], 0.8);    // камера сбоку от оси

    // Обращение: назад, к третьему виду.
    for (int frame = 0; frame < 60; ++frame)
    {
        const test::Step s = stand.step(test::kLevelHead, step, 1.0, 0.0);

        const double v = s.state.view.value;
        const osg::Vec3d expected(-arm * v * std::sin(test::kPi * v * 0.5), 0.2 * v
                                , v * (config.shoulder[2] + arm * std::cos(test::kPi * v * 0.5)));

        EXPECT_PRED_FORMAT3(test::VecNear, in_head_axes(test::kLevelHead, s.output.pose.getTrans()), expected, 1e-9) << "frame " << frame;

        if (!s.output.moving)
            break;                                  // переход закончился

        ASSERT_TRUE(s.state.arc_enabled) << "frame " << frame;
        EXPECT_EQ(s.state.arc_side, mid.arc_side) << "frame " << frame;
    }

    // В конце - третий вид; решение снято вместе с отрезком.
    EXPECT_EQ(stand.rig().save().view.value, 1.0);
    EXPECT_FALSE(stand.rig().save().arc_enabled);
}

// Из первого вида камера уходит от точки глаз в сторону, а не по прямой сквозь тело. В точке глаз
// направления к глазам ещё нет: первый кадр - прямая, со второго кадра дуга включена.   // ТЗ, 5.3, Р-10
TEST(Arc, FromFirstPersonTheCameraLeavesSideways)
{
    const double step = 1.0 / 60.0;

    test::Stand stand;
    stand.settle(test::kLevelHead, step, 0.0, 0.0);
    ASSERT_TRUE(stand.rig().state().hide_body);

    stand.step(test::kLevelHead, step, 1.0, 0.0);          // цель принята: решения ещё нет
    EXPECT_FALSE(stand.rig().save().arc_decided);

    stand.step(test::kLevelHead, step, 1.0, 0.0);          // первый кадр: прямая
    EXPECT_FALSE(stand.rig().save().arc_decided);
    EXPECT_LT(in_head_axes(test::kLevelHead, stand.rig().state().pose.getTrans())[2], 0.05);

    const test::Step second = stand.step(test::kLevelHead, step, 1.0, 0.0);
    EXPECT_TRUE(second.state.arc_decided);
    EXPECT_TRUE(second.state.arc_enabled);
    EXPECT_EQ(second.state.arc_side, 1);

    // К середине перехода камера в стороне от прямой: по прямой её боковое смещение было бы 0,25 м.
    for (int frame = 0; frame < 7; ++frame)
        stand.step(test::kLevelHead, step, 1.0, 0.0);

    EXPECT_NEAR(stand.rig().save().view.value, 0.5, 1e-9);
    EXPECT_GT(in_head_axes(test::kLevelHead, stand.rig().state().pose.getTrans())[2], 1.0);
}
