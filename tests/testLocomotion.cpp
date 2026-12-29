// Locomotion: скорость в полярных координатах. Набирается и сбрасывается с заданным ускорением,
// разворачивается с ограниченной угловой скоростью, не зависит от длины кадра.

#include "character/Locomotion.h"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <utility>

using namespace character;

namespace
{
    constexpr double    kDt = 1.0 / 60.0;        // с
    constexpr LocomotionConfig kConfig;
    constexpr double    kWalk = kConfig.walk_speed;
    constexpr double    kSprint = kConfig.sprint_speed;

    // Векторы равны с точностью 1e-3 по каждой оси: правило середин ускорённой разгона даёт
    // ошибку, зависящую от того, как кадры делят перелом разгона.
    ::testing::AssertionResult   VecNear(const char* _a, const char* _b, const osg::Vec3d& _x, const osg::Vec3d& _y)
    {
        for (int i = 0; i < 3; ++i)
            if (std::abs(_x[i] - _y[i]) > 1e-3)
                return ::testing::AssertionFailure() << _a << " - " << _b << " = (" << (_x[0] - _y[0]) << ", " << (_x[1] - _y[1]) << ", " << (_x[2] - _y[2]) << ")";
        return ::testing::AssertionSuccess();
    }

    osg::Vec3d   along_x()      { return osg::Vec3d(1.0, 0.0, 0.0); }
    osg::Vec3d   along_z()      { return osg::Vec3d(0.0, 0.0, 1.0); }
    osg::Vec3d   back()         { return osg::Vec3d(-1.0, 0.0, 0.0); }

    // Путь за _frames кадров в одном направлении и положении.
    osg::Vec3d   travel(Locomotion& _locomotion, int _frames, const osg::Vec3d& _direction, Gait _gait
                      , EUnitMovementStatus _action = EUnitMovementStatus::move_stand)
    {
        osg::Vec3d sum;
        for (int i = 0; i < _frames; ++i)
            sum += _locomotion.step(kDt, _direction, _gait, _action);
        return sum;
    }

    // Кадров на разгон до _speed и на торможение до нуля - из конфигурации, а не из чисел.
    int         ramp_frames(double _speed)  { return int(std::ceil(_speed / kConfig.acceleration / kDt)); }
    int         brake_frames(double _speed) { return int(std::ceil(_speed / kConfig.deceleration / kDt)); }

}   // namespace

// Из покоя скорость растёт не быстрее ускорения: за первый кадр не больше acceleration * dt,
// за время разгона доходит до скорости походки и дальше не растёт.
TEST(Locomotion, AcceleratesToGaitSpeed)
{
    for (const auto& [gait, target] : {std::pair{Gait::walk, kWalk}, std::pair{Gait::run, kConfig.run_speed}
                                     , std::pair{Gait::sprint, kSprint}})
    {
        SCOPED_TRACE(int(gait));
        Locomotion locomotion(kConfig);

        EXPECT_DOUBLE_EQ(locomotion.speed(), 0.0);
        EXPECT_NEAR(locomotion.step(kDt, along_x(), gait).length(), kConfig.acceleration * kDt * kDt * 0.5, 1e-15);
        EXPECT_NEAR(locomotion.speed(), kConfig.acceleration * kDt, 1e-12);

        // Время разгона и чуть дольше: скорость держится на цели, не проскакивая её.
        const double ramp = target / kConfig.acceleration;
        travel(locomotion, int(std::ceil(ramp / kDt)) + 30, along_x(), gait);
        EXPECT_NEAR(locomotion.speed(), target, 1e-12);
        EXPECT_NEAR(locomotion.velocity().length(), target, 1e-12);
    }
}

// plan: из желаемых направления и походки - достижимые скорость и азимут за подшаг.
TEST(Locomotion, PlanReturnsReachableState)
{
    Locomotion locomotion(kConfig);

    LocomotionState from;
    from.speed = kSprint;

    // Ровно по курсу на спринте: состояние не меняется.
    const LocomotionState straight = locomotion.plan(from, kDt, along_x(), kSprint);
    EXPECT_DOUBLE_EQ(straight.speed, kSprint);
    EXPECT_DOUBLE_EQ(straight.azimuth, 0.0);

    // Широкий поворот: скорость гасится, азимут ещё прежний.
    const LocomotionState wide_turn = locomotion.plan(from, kDt, back(), kSprint);
    EXPECT_NEAR(wide_turn.speed, kSprint - kConfig.deceleration * kDt, 1e-12);
    EXPECT_DOUBLE_EQ(wide_turn.azimuth, 0.0);

    // Поворот в пределах предела на скорости: дуга, скорость не меняется.
    const LocomotionState turn = locomotion.plan(from, kDt, along_z(), kSprint);
    EXPECT_DOUBLE_EQ(turn.speed, kSprint);
    EXPECT_NEAR(turn.azimuth, kConfig.turn_acceleration / kSprint * kDt, 1e-12);

    // Стоя: азимут встаёт на направление сразу, скорость начинает расти.
    const LocomotionState rest;
    const LocomotionState snap = locomotion.plan(rest, kDt, back(), kWalk);
    EXPECT_NEAR(snap.azimuth, std::numbers::pi, 1e-12);
    EXPECT_NEAR(snap.speed, kConfig.acceleration * kDt, 1e-12);

    // plan ничего не меняет в классе: step по-прежнему ведёт состояние сам.
    EXPECT_DOUBLE_EQ(locomotion.speed(), 0.0);
    EXPECT_DOUBLE_EQ(locomotion.azimuth(), 0.0);
}

TEST(Locomotion, RampDistance)
{
    // Путь разгона - половина ускорения на квадрат времени разгона; кадры - с запасом.
    const double walk_ramp = kWalk / kConfig.acceleration;
    Locomotion locomotion(kConfig);
    EXPECT_NEAR(travel(locomotion, ramp_frames(kWalk), along_x(), Gait::walk)[0]
              , 0.5 * kConfig.acceleration * walk_ramp * walk_ramp, 1e-9);

    // Полная секунда шага: разгон плюс равномерное движение.
    Locomotion walker(kConfig);
    EXPECT_NEAR(travel(walker, 60, along_x(), Gait::walk)[0], kWalk * (1.0 - walk_ramp / 2.0), 1e-9);

    const double sprint_ramp = kSprint / kConfig.acceleration;
    Locomotion sprinter(kConfig);
    EXPECT_NEAR(travel(sprinter, ramp_frames(kSprint), along_x(), Gait::sprint)[0]
              , 0.5 * kSprint * sprint_ramp, 1e-9);
}

// Без направления скорость падает с замедлением до точного нуля, тело остаётся в последнем азимуте,
// а вернувшееся направление берётся сразу - вокруг покоя не поворачивают.
TEST(Locomotion, DeceleratesToRest)
{
    Locomotion locomotion(kConfig);
    travel(locomotion, 60, along_x(), Gait::walk);
    locomotion.step(kDt, along_z(), Gait::walk);

    const double before = locomotion.speed();
    locomotion.step(kDt, osg::Vec3d(), Gait::walk);
    EXPECT_NEAR(before - locomotion.speed(), kConfig.deceleration * kDt, 1e-12);

    travel(locomotion, 60, osg::Vec3d(), Gait::walk);
    EXPECT_DOUBLE_EQ(locomotion.speed(), 0.0);
    EXPECT_DOUBLE_EQ(locomotion.velocity().length(), 0.0);
    const double stopped_at = locomotion.azimuth();
    EXPECT_NEAR(stopped_at, kConfig.turn_rate * kDt, 1e-12);

    // Стоя (скорость ниже snap_speed): азимут к новому направлению меняется сразу.
    locomotion.step(kDt, back(), Gait::walk);
    EXPECT_DOUBLE_EQ(locomotion.azimuth(), std::numbers::pi);
    EXPECT_LT(locomotion.step(kDt, back(), Gait::walk)[0], 0.0);
}

// Остановка без торможения: скорость обнуляется сразу, азимут сохраняется.
TEST(Locomotion, StopIsImmediate)
{
    Locomotion locomotion(kConfig);
    travel(locomotion, 60, along_x(), Gait::sprint);
    locomotion.step(kDt, along_x(), Gait::sprint);

    locomotion.stop();
    EXPECT_DOUBLE_EQ(locomotion.speed(), 0.0);
    EXPECT_DOUBLE_EQ(locomotion.azimuth(), 0.0);
    EXPECT_DOUBLE_EQ(locomotion.step(kDt, osg::Vec3d(), Gait::sprint).length(), 0.0);
}

// Азимут поворачивается по кратчайшей дуге не быстрее turn_rate и останавливается на цели.
TEST(Locomotion, TurnsTowardsDirection)
{
    Locomotion locomotion(kConfig);
    travel(locomotion, 60, along_x(), Gait::walk);

    // Влево от +X (к -Z): 90° за 0,25 с, каждый кадр ровно по turn_rate * dt.
    for (int i = 0; i < 15; ++i)
    {
        locomotion.step(kDt, osg::Vec3d(0.0, 0.0, -1.0), Gait::walk);
        EXPECT_NEAR(locomotion.azimuth(), -kConfig.turn_rate * kDt * (i + 1), 1e-12) << i;
    }

    const double reached = locomotion.azimuth();
    travel(locomotion, 30, osg::Vec3d(0.0, 0.0, -1.0), Gait::walk);
    EXPECT_DOUBLE_EQ(locomotion.azimuth(), reached);
    EXPECT_NEAR(reached, -std::numbers::pi / 2.0, 1e-12);
    EXPECT_NEAR(locomotion.velocity()[0], 0.0, 1e-12);
    EXPECT_LT(locomotion.velocity()[2], 0.0);
}

// Поворот в пределах wide_turn_angle идёт дугой без смены скорости; шире - сперва остановка,
// разворот на месте и разгон. Через границу ±180° оборот не наматывается.
TEST(Locomotion, ReversalTakesShortestArc)
{
    Locomotion locomotion(kConfig);
    travel(locomotion, 60, along_x(), Gait::walk);

    // 90° - дуга, скорость не меняется.
    travel(locomotion, 30, along_z(), Gait::walk);
    EXPECT_NEAR(locomotion.azimuth(), std::numbers::pi / 2, 1e-12);
    EXPECT_NEAR(locomotion.speed(), kWalk, 1e-12);

    // От 90° к -90° это 180°, шире предела: сперва торможение, азимут ещё прежний.
    const osg::Vec3d down = osg::Vec3d(0.0, 0.0, -1.0);
    travel(locomotion, 3, down, Gait::walk);
    EXPECT_DOUBLE_EQ(locomotion.azimuth(), std::numbers::pi / 2);

    // Скорость доходит до нуля и тело разворачивается на месте - затем разгон.
    travel(locomotion, brake_frames(kWalk) - 4, down, Gait::walk);
    EXPECT_GT(locomotion.speed(), 0.0);
    EXPECT_DOUBLE_EQ(locomotion.azimuth(), std::numbers::pi / 2);
    travel(locomotion, 1, down, Gait::walk);
    EXPECT_DOUBLE_EQ(locomotion.speed(), 0.0);
    EXPECT_DOUBLE_EQ(locomotion.azimuth(), std::numbers::pi / 2);
    travel(locomotion, 1, down, Gait::walk);
    EXPECT_GT(locomotion.speed(), 0.0);
    EXPECT_NEAR(locomotion.azimuth(), -std::numbers::pi / 2, 1e-12);

    travel(locomotion, ramp_frames(kWalk), down, Gait::walk);
    EXPECT_LT(locomotion.velocity()[2], 0.0);
    EXPECT_NEAR(locomotion.speed(), kWalk, 1e-9);

    // Из 170° к -170° кратчайшая дуга проходит через 180° (дуга 20°, в пределах предела).
    Locomotion edge(kConfig);
    travel(edge, 60, osg::Vec3d(std::cos(170.0 * std::numbers::pi / 180.0), 0.0
                              , std::sin(170.0 * std::numbers::pi / 180.0)), Gait::walk);
    travel(edge, 90, osg::Vec3d(std::cos(-170.0 * std::numbers::pi / 180.0), 0.0
                              , std::sin(-170.0 * std::numbers::pi / 180.0)), Gait::walk);
    EXPECT_NEAR(edge.azimuth(), -170.0 * std::numbers::pi / 180.0, 1e-12);
    EXPECT_NEAR(edge.speed(), kWalk, 1e-12);
}

// Поперечное ускорение ограничено: на спринте (6 м/с) поворот замедляется до turn_acceleration / speed,
// шагом (1,4 м/с) лимит не действует - работает turn_rate.
TEST(Locomotion, TurnSlowsDownAtSpeed)
{
    Locomotion locomotion(kConfig);
    travel(locomotion, ramp_frames(kSprint), along_x(), Gait::sprint);
    ASSERT_NEAR(locomotion.speed(), kSprint, 1e-9);

    locomotion.step(kDt, along_z(), Gait::sprint);
    EXPECT_NEAR(locomotion.azimuth(), kConfig.turn_acceleration / kSprint * kDt, 1e-12);
    EXPECT_LT(kConfig.turn_acceleration / kSprint * kDt, kConfig.turn_rate * kDt);

    // Скорость при развороте не теряется: радиус меняется только к цели походки.
    EXPECT_NEAR(locomotion.speed(), kSprint, 1e-12);
}

// Разворот во время торможения не бывает: без направления движение прямое, по последнему азимуту.
TEST(Locomotion, BrakingIsStraight)
{
    Locomotion locomotion(kConfig);
    travel(locomotion, ramp_frames(kSprint), along_x(), Gait::sprint);       // полный спринт

    const osg::Vec3d travel_total = travel(locomotion, brake_frames(kSprint), osg::Vec3d(), Gait::sprint);
    EXPECT_NEAR(travel_total[2], 0.0, 1e-9);
    EXPECT_NEAR(travel_total[0], kSprint * kSprint / (2.0 * kConfig.deceleration), 1e-9);
}

// Ползком - четвёртая походка; положение ограничивает походку: стоя - любая, пригнувшись -
// ползком или шаг, лежа - ползком. Время переходов - из конфигурации.
TEST(Locomotion, SlowGaitAndActionClamp)
{
    EXPECT_DOUBLE_EQ(gait_speed(Gait::slow, kConfig), kConfig.slow_speed);
    EXPECT_EQ(clamped_gait(Gait::sprint, EUnitMovementStatus::move_stand), Gait::sprint);
    EXPECT_EQ(clamped_gait(Gait::slow, EUnitMovementStatus::move_crouch), Gait::slow);
    EXPECT_EQ(clamped_gait(Gait::run, EUnitMovementStatus::move_crouch), Gait::walk);
    EXPECT_EQ(clamped_gait(Gait::sprint, EUnitMovementStatus::move_crouch), Gait::walk);
    EXPECT_EQ(clamped_gait(Gait::sprint, EUnitMovementStatus::move_prone), Gait::slow);
    EXPECT_EQ(clamped_gait(Gait::walk, EUnitMovementStatus::move_prone), Gait::slow);
    EXPECT_DOUBLE_EQ(transition_time(EUnitMovementStatus::move_stand, kConfig), kConfig.stand_transition);
    EXPECT_DOUBLE_EQ(transition_time(EUnitMovementStatus::move_crouch, kConfig), kConfig.crouch_transition);
    EXPECT_DOUBLE_EQ(transition_time(EUnitMovementStatus::move_prone, kConfig), kConfig.prone_transition);
}

// Переход положения: скорость линейно гаснет до нуля за время из конфигурации, положение
// переключается, затем скорость возвращается к походке, доступной в новом положении.
TEST(Locomotion, ActionTransitionSlowsThenReturns)
{
    Locomotion locomotion(kConfig);
    travel(locomotion, ramp_frames(kSprint), along_x(), Gait::sprint);
    ASSERT_NEAR(locomotion.speed(), kSprint, 1e-9);
    EXPECT_EQ(locomotion.action(), EUnitMovementStatus::move_stand);

    // Половина времени пригибания (0.4 с): половина скорости, азимут и положение ещё прежние.
    const int half = int(std::ceil(kConfig.crouch_transition / 2.0 / kDt));
    travel(locomotion, half, along_x(), Gait::sprint, EUnitMovementStatus::move_crouch);
    EXPECT_NEAR(locomotion.speed(), kSprint * 0.5, 1e-9);
    EXPECT_DOUBLE_EQ(locomotion.azimuth(), 0.0);
    EXPECT_EQ(locomotion.action(), EUnitMovementStatus::move_stand);

    // Вторая половина: ровно ноль, положение переключилось.
    travel(locomotion, half, along_x(), Gait::sprint, EUnitMovementStatus::move_crouch);
    EXPECT_DOUBLE_EQ(locomotion.speed(), 0.0);
    EXPECT_EQ(locomotion.action(), EUnitMovementStatus::move_crouch);

    // Скорость возвращается только до шага: спринт пригнувшись недоступен.
    travel(locomotion, 120, along_x(), Gait::sprint, EUnitMovementStatus::move_crouch);
    EXPECT_NEAR(locomotion.speed(), kWalk, 1e-9);
}

// Отменённый переход: запрос вернулся к прежнему положению до нуля - скорость продолжает
// разгоняться, положение не переключается.
TEST(Locomotion, CancelledTransitionResumes)
{
    Locomotion locomotion(kConfig);
    travel(locomotion, ramp_frames(kWalk), along_x(), Gait::walk);

    const int half = int(std::ceil(kConfig.crouch_transition / 2.0 / kDt));
    travel(locomotion, half, along_x(), Gait::walk, EUnitMovementStatus::move_crouch);
    EXPECT_NEAR(locomotion.speed(), kWalk * 0.5, 1e-9);

    travel(locomotion, half, along_x(), Gait::walk, EUnitMovementStatus::move_stand);          // запрос вернулся
    EXPECT_EQ(locomotion.action(), EUnitMovementStatus::move_stand);
    EXPECT_GT(locomotion.speed(), kWalk * 0.5);
    travel(locomotion, 60, along_x(), Gait::walk, EUnitMovementStatus::move_stand);
    EXPECT_DOUBLE_EQ(locomotion.speed(), kWalk);
}

// Лёжа - только ползком; вставание возвращает полный диапазон походок.
TEST(Locomotion, move_proneCrawlsAndmove_standsUp)
{
    Locomotion locomotion(kConfig);
    travel(locomotion, ramp_frames(kSprint), along_x(), Gait::sprint);

    travel(locomotion, int(std::ceil(kConfig.prone_transition / kDt)), along_x(), Gait::sprint, EUnitMovementStatus::move_prone);
    EXPECT_DOUBLE_EQ(locomotion.speed(), 0.0);
    EXPECT_EQ(locomotion.action(), EUnitMovementStatus::move_prone);

    travel(locomotion, 60, along_x(), Gait::sprint, EUnitMovementStatus::move_prone);          // ползком
    EXPECT_NEAR(locomotion.speed(), kConfig.slow_speed, 1e-9);

    travel(locomotion, int(std::ceil(kConfig.stand_transition / kDt)), along_x(), Gait::run, EUnitMovementStatus::move_stand);
    EXPECT_DOUBLE_EQ(locomotion.speed(), 0.0);
    EXPECT_EQ(locomotion.action(), EUnitMovementStatus::move_stand);

    travel(locomotion, 120, along_x(), Gait::run, EUnitMovementStatus::move_stand);
    EXPECT_NEAR(locomotion.speed(), kConfig.run_speed, 1e-9);
}

// Длина кадра не важна: секунда шага, разбитая на 60, на 13 или на один крупный кадр, даёт один путь.
TEST(Locomotion, DoesNotDependOnFrameTime)
{
    osg::Vec3d reference;
    {
        Locomotion locomotion(kConfig);
        reference = travel(locomotion, 60, along_x(), Gait::walk);
    }

    for (const int frames : {1, 7, 13, 144, 300})
    {
        SCOPED_TRACE(frames);
        Locomotion locomotion(kConfig);
        osg::Vec3d sum;
        for (int i = 0; i < frames; ++i)
            sum += locomotion.step(1.0 / double(frames), along_x(), Gait::walk);
        EXPECT_PRED_FORMAT2(VecNear, sum, reference);
    }
}

// Нулевой и отрицательный шаг времени ничего не меняют.
TEST(Locomotion, NonPositiveStepChangesNothing)
{
    Locomotion locomotion(kConfig);
    travel(locomotion, 60, along_x(), Gait::walk);

    EXPECT_DOUBLE_EQ(locomotion.step(0.0, back(), Gait::sprint).length(), 0.0);
    EXPECT_DOUBLE_EQ(locomotion.step(-1.0, back(), Gait::sprint).length(), 0.0);
    EXPECT_DOUBLE_EQ(locomotion.speed(), kWalk);
    EXPECT_DOUBLE_EQ(locomotion.azimuth(), 0.0);
}

// Вертикальная составляющая направления не влияет: движение идёт по полу.
TEST(Locomotion, IgnoresVerticalComponent)
{
    Locomotion flat(kConfig);
    Locomotion tilted(kConfig);
    const osg::Vec3d a = travel(flat, 60, osg::Vec3d(0.3, 0.0, 0.4), Gait::walk);
    const osg::Vec3d b = travel(tilted, 60, osg::Vec3d(3.0, 50.0, 4.0), Gait::walk);
    EXPECT_PRED_FORMAT2(VecNear, a, b);
    EXPECT_DOUBLE_EQ(a[1], 0.0);
    EXPECT_DOUBLE_EQ(b[1], 0.0);
}
