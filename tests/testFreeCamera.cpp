// Свободная камера вокруг персонажа (ТЗ, 5.6): положение и ориентация, стык с третьим видом, вход,
// возврат и каналы. Критерии 16-18.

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

    // Риг в свободной камере вокруг головы _head, с направлением _turn и наклоном _tilt относительно
    // взгляда и расстоянием _distance.
    test::Stand orbitAround(const osg::Matrixd& _head, double _turn, double _tilt, double _distance)
    {
        const double step = 1.0 / 60.0;
    test::Stand stand;
    stand.settle(_head, step, 2.0, 0.0);

    CameraInput turn = test::makeInput(_head, step, 2.0, 0.0);
    turn.free_yaw_delta = _turn;
    turn.free_pitch_delta = _tilt;
    turn.free_distance_delta = _distance - CameraConfig{}.arm_length;
    stand.step(turn);
        for (int frame = 0; frame < 120; ++frame)
            stand.step(_head, step, 2.0, 0.0);

        return stand;
    }
}

// Положение и ориентация: для 100 000 случайных наборов углов (±180° и ±85°) и расстояний (1...8 м) угол
// между осью взгляда камеры и направлением на точку глаз не больше 10⁻⁶°; построенная матрица соответствует
// уровню без крена: оси камеры ортонормированы, и матрица совпадает с cameraPoseFromYawPitch(position, yaw, pitch)
// по углам каналов.   // ТЗ, критерий 16, Р-14
TEST(FreeCamera, LooksAtCharacterAndStaysLevel)
{
    std::mt19937_64 rng(16);
    const osg::Vec3d eyes = test::kHead.getTrans();

    test::Stand stand;
    stand.settle(test::kHead, 1.0 / 60.0, 2.0, 0.0);
    ASSERT_EQ(stand.rig().save().view.value, 2.0);

    const CameraState orbit = stand.rig().save();

    double worst_angle = 0.0;
    double worst_level = 0.0;       // наибольшее отличие матрицы от двухуглового конструктора
    double worst_axes = 0.0;        // наибольшее отклонение осей от ортонормированных
    for (int sample = 0; sample < 100000; ++sample)
    {
        CameraState state = orbit;
        state.free_yaw.value = state.free_yaw.target = pick(rng, -test::kPi, test::kPi);
        state.free_pitch.value = state.free_pitch.target = pick(rng, -85.0 * test::kDeg, 85.0 * test::kDeg);
        state.free_distance.value = state.free_distance.target = pick(rng, 1.0, 8.0);
        ASSERT_TRUE(stand.rig().restore(state).has_value());

        // Шаг 0: выход считается по заданному состоянию.
        const CameraOutput output = stand.rig().update(test::makeInput(test::kHead, 0.0, 2.0));
        const osg::Vec3d forward(output.pose(0, 0), output.pose(0, 1), output.pose(0, 2));
        const osg::Vec3d to_eyes = eyes - output.pose.getTrans();
        const double angle = std::atan2((forward ^ to_eyes).length(), forward * to_eyes) * test::kRad;

        ASSERT_TRUE(test::finiteOutput(output));
        worst_angle = std::max(worst_angle, std::abs(angle));

        // Уровень без крена: ориентация построена двухугловым конструктором из углов каналов.
        const osg::Matrixd expected = cameraPoseFromYawPitch(output.pose.getTrans(), state.free_yaw.value, state.free_pitch.value);
        worst_level = std::max(worst_level, test::matrixDifference(output.pose, expected));

        const osg::Vec3d up(output.pose(1, 0), output.pose(1, 1), output.pose(1, 2));
        const osg::Vec3d right(output.pose(2, 0), output.pose(2, 1), output.pose(2, 2));
        worst_axes = std::max({worst_axes,
                               std::abs(forward.length() - 1.0), std::abs(up.length() - 1.0), std::abs(right.length() - 1.0),
                               std::abs(forward * up), std::abs(forward * right), std::abs(up * right)});
    }

    test::note(std::format("orbit camera, 100000 random orbits: the view axis misses the eye point by {:.2e} deg, "
                           "matrix {:.2e} from cameraPoseFromYawPitch, axes {:.2e} from orthonormal",
                           worst_angle, worst_level, worst_axes));
    EXPECT_LE(worst_angle, 1e-6);
    EXPECT_LE(worst_level, 1e-12);
    EXPECT_LE(worst_axes, 1e-12);
}

// Цель наклона за пределом и цель расстояния за пределом: значения останавливаются на границе.   // ТЗ, критерий 16
TEST(FreeCamera, TargetsBeyondLimitsStopAtBounds)
{
    const CameraConfig config;
    const double step = 1.0 / 60.0;
    const double pitch_limit = config.free_pitch_limit * test::kDeg;

    test::Stand stand;
    stand.settle(test::kHead, step, 2.0, 0.0);

    // За верхние границы.
    for (int frame = 0; frame < 120; ++frame)
    {
        CameraInput push = test::makeInput(test::kHead, step, 2.0, 0.0);
        push.free_pitch_delta = 100.0;
        push.free_distance_delta = 100.0;
        const test::Step s = stand.step(push);

        ASSERT_LE(s.state.free_pitch.value, pitch_limit);
        ASSERT_LE(s.state.free_distance.value, config.free_max_distance);
    }

    CameraState state = stand.rig().save();
    EXPECT_EQ(state.free_pitch.value, pitch_limit);
    EXPECT_EQ(state.free_distance.value, config.free_max_distance);
    EXPECT_FALSE(state.free_pitch.active);
    EXPECT_FALSE(state.free_distance.active);
    EXPECT_EQ(state.free_pitch.target, state.free_pitch.value);
    EXPECT_EQ(state.free_distance.target, state.free_distance.value);

    // За нижние границы.
    for (int frame = 0; frame < 240; ++frame)
    {
        CameraInput pull = test::makeInput(test::kHead, step, 2.0, 0.0);
        pull.free_pitch_delta = -100.0;
        pull.free_distance_delta = -100.0;
        const test::Step s = stand.step(pull);

        ASSERT_GE(s.state.free_pitch.value, -pitch_limit);
        ASSERT_GE(s.state.free_distance.value, config.free_min_distance);
    }

    state = stand.rig().save();
    EXPECT_EQ(state.free_pitch.value, -pitch_limit);
    EXPECT_EQ(state.free_distance.value, config.free_min_distance);
}

// Стык: при view = 1 поза по формулам свободной камеры отличается от позы третьего вида не более чем
// на 10⁻¹² м.   // ТЗ, критерий 16
TEST(FreeCamera, JunctionWithThirdPerson)
{
    const CameraConfig config;
    const osg::Matrixd head = test::kHead;
    const osg::Vec3d eyes = head.getTrans();

    test::Stand stand;
    stand.settle(head, 1.0 / 60.0, 2.0, 0.0);

    std::mt19937_64 rng(161);
    double worst = 0.0;
    for (int sample = 0; sample < 1000; ++sample)
    {
        // Третий вид; каналы свободной камеры - любые: при view = 1 они в формулу не входят.
        CameraState state = stand.rig().save();
        state.view.value = state.view.target = 1.0;
        state.view.active = false;
        state.view_goal = 1.0;
        state.free_yaw.value = state.free_yaw.target = pick(rng, -test::kPi, test::kPi);
        state.free_pitch.value = state.free_pitch.target = pick(rng, -85.0 * test::kDeg, 85.0 * test::kDeg);
        state.free_distance.value = state.free_distance.target = pick(rng, 1.0, 8.0);
        stand.restore(state);

        const test::Step s = stand.step(head, 0.0, 1.0);     // шаг 0: выход по состоянию

        // Формула участка от третьего вида к свободной камере при w = 0 (ТЗ, раздел 6):
        // C = B + S(a) - L(a)·f(yaw, pitch), где f - направление взгляда камеры уровня.
        const osg::Vec3d look = test::anglesOf(head) * test::kDeg;
        const osg::Vec3d f(std::cos(look[1]) * std::cos(look[0]), std::sin(look[1]), std::cos(look[1]) * std::sin(look[0]));
        const osg::Vec3d forward(head(0, 0), head(0, 1), head(0, 2));
        const osg::Vec3d up(head(1, 0), head(1, 1), head(1, 2));
        const osg::Vec3d right(head(2, 0), head(2, 1), head(2, 2));
        const osg::Vec3d expected = eyes + forward * config.shoulder[0] + up * config.shoulder[1]
                                          + right * config.shoulder[2] - f * config.arm_length;

        worst = std::max(worst, (s.output.pose.getTrans() - expected).length());
    }

    test::note(std::format("free camera junction at view = 1: {:.2e} m from the third-person pose", worst));
    EXPECT_LE(worst, 1e-12);
}

// Вход при неподвижном взгляде и без движения мыши: ориентация камеры не меняется, камера сдвигается
// с плеча на ось - на 0,54 м (0,60 м в прицеле) - за view_duration. Ориентация третьего вида взята из
// матрицы взгляда, свободной камеры - собрана по углам: они равны с точностью 10⁻¹², не побитово.   // ТЗ, критерий 17
TEST(FreeCamera, EntryKeepsOrientationAndMovesToAxis)
{
    const CameraConfig config;
    const double step = 1.0 / 60.0;

    for (const double aim : {0.0, 1.0})
    {
        SCOPED_TRACE(std::format("aim {}", aim));

        test::Stand stand;
        stand.settle(test::kHead, step, 1.0, aim);
        const osg::Matrixd third = stand.rig().state().pose;

        stand.step(test::kHead, step, 2.0, aim);              // цель принята

        osg::Matrixd rotation;
        bool constant = true;
        int moving = 0;
        for (int frame = 0; frame < 120; ++frame)
        {
            const test::Step s = stand.step(test::kHead, step, 2.0, aim);
            if (frame == 0)
                rotation = s.output.pose;
            else
                constant = constant && test::rotationDifference(s.output.pose, rotation) <= 1e-12;

            moving += s.output.moving ? 1 : 0;
        }

        const osg::Matrixd orbit = stand.rig().state().pose;
        const double shift = (orbit.getTrans() - third.getTrans()).length();
        const osg::Vec3d& node = aim > 0.5 ? config.shoulder_aim : config.shoulder;

        // Переход заканчивается в кадре, следующим за последним движущимся.
        test::note(std::format("free camera entry, aim {}: shift {:.4f} m in {:.4f} s", aim, shift, double(moving + 1) * step));
        EXPECT_TRUE(constant);
        EXPECT_LE(test::rotationDifference(orbit, third), 1e-12);
        EXPECT_NEAR(shift, node.length(), 1e-9);
        EXPECT_GE(moving, 17);
        EXPECT_LE(moving, 19);
    }
}

// Возврат из свободной камеры: камера идёт вокруг персонажа по углам. Разворот на 90° (наклон от 20° к 0°)
// при расстоянии 3 м занимает 0,70 с, на 180° - 1,22 с; при 8 м - 2,3 с и 3,7 с. Скорость камеры не выше
// 13,5 м/с, наклон - между значениями на концах, расстояние до точки глаз не меньше 1,0 м, в конце поза
// побитово равна третьему виду.   // ТЗ, критерий 17
TEST(FreeCamera, ReturnGoesAroundCharacter)
{
    const CameraConfig config;
    const double step = 1.0 / 60.0;
    const osg::Matrixd head = test::kLevelHead;
    const osg::Vec3d eyes = head.getTrans();
    const double tilt = 20.0 * test::kDeg;

    struct Case
    {
        double          turn;           // разворот, град
        double          distance;       // м
        double          expected;       // с, контрольное значение ТЗ
    };

    const Case cases[] = {
        {90.0, 3.0, 0.70},
        {180.0, 3.0, 1.22},
        {90.0, 8.0, 2.3},
        {180.0, 8.0, 3.7},
    };

    for (const Case& item : cases)
    {
        SCOPED_TRACE(std::format("turn {} deg, distance {} m", item.turn, item.distance));

        // Оценка длины пути и длительность единицы view (ТЗ, раздел 6 и 5.6).
        const double turn = item.turn * test::kDeg;
        const double estimate = std::max(item.distance, config.arm_length) * (turn + tilt)
                                + std::abs(item.distance - config.arm_length) + config.shoulder.length();
        const double duration = std::max(config.view_duration, estimate / config.free_swing_speed);

        test::Stand stand = orbitAround(head, turn, tilt, item.distance);

        const CameraState orbit = stand.rig().save();
        ASSERT_NEAR(orbit.free_yaw.value, turn, 1e-12);
        ASSERT_NEAR(orbit.free_pitch.value, tilt, 1e-12);
        ASSERT_NEAR(orbit.free_distance.value, item.distance, 1e-12);

        stand.step(head, step, 1.0, 0.0);                     // цель принята

        osg::Vec3d previous = stand.rig().state().pose.getTrans();
        double worst_speed = 0.0;
        double closest = 1e9;
        bool pitched = true;
        int frames = 0;
        for (; frames < 2000; ++frames)
        {
            const test::Step s = stand.step(head, step, 1.0, 0.0);
            if (!s.output.moving)
                break;

            const osg::Vec3d camera = s.output.pose.getTrans();
            const double pitch = test::anglesOf(s.output.pose)[1];
            worst_speed = std::max(worst_speed, (camera - previous).length() / step);
            closest = std::min(closest, (camera - eyes).length());
            pitched = pitched && pitch >= -1e-6 && pitch <= 20.0 + 1e-6;
            previous = camera;
        }

        // Переход заканчивается в кадре, следующим за последним движущимся.
        const double elapsed = double(frames + 1) * step;
        test::note(std::format("free camera return: turn {} deg, distance {} m: {:.4f} s (estimate {:.4f}, TZ {}), "
                               "camera speed at most {:.2f} m/s, closest {:.3f} m",
                               item.turn, item.distance, elapsed, duration, item.expected, worst_speed, closest));

        EXPECT_LE(elapsed, duration + step + 1e-9);
        EXPECT_GE(elapsed, duration - step - 1e-9);
        EXPECT_NEAR(elapsed, item.expected, 0.03 + step);
        EXPECT_LE(worst_speed, 13.5);
        EXPECT_GE(closest, 1.0 - 1e-9);
        EXPECT_TRUE(pitched);
        EXPECT_EQ(stand.rig().save().view.value, 1.0);

        test::Stand reference;
        reference.settle(head, step);
        EXPECT_PRED_FORMAT2(test::PoseIs, stand.rig().state().pose, reference.rig().state().pose);
    }
}

// Переход первый вид -> свободная камера и обратно проходит через третий вид: при view = 1 поза побитово
// равна третьему виду.   // ТЗ, критерий 17
TEST(FreeCamera, PassesThroughThirdPerson)
{
    const double step = 1.0 / 60.0;

    test::Stand reference;
    reference.settle(test::kHead, step);
    const CameraOutput third = reference.rig().state();

    test::Stand stand;
    stand.settle(test::kHead, step, 0.0, 0.0);

    for (const double goal : {2.0, 0.0})
    {
        SCOPED_TRACE(std::format("view goal {}", goal));

        stand.step(test::kHead, step, goal, 0.0);             // цель принята

        bool passed = false;
        for (int frame = 0; frame < 120; ++frame)
        {
            const test::Step s = stand.step(test::kHead, step, goal, 0.0);
            if (s.state.view.value != 1.0)
                continue;

            // Второй отрезок начинается в том же кадре, в котором первый пришёл в значение 1.
            passed = true;
            EXPECT_PRED_FORMAT2(test::PoseIs, s.output.pose, third.pose);
            EXPECT_EQ(s.output.fovy, third.fovy);
            EXPECT_TRUE(s.output.moving);
        }

        EXPECT_TRUE(passed);
    }
}

// Каналы свободной камеры (ТЗ, 5.6): цель направления вращается с постоянной скоростью 5, 20 и 30 рад/с
// при 30, 60 и 144 кадрах/с - отставание ровно нулевое: к каждому кадру значение в точности равно цели,
// установленной в конце предыдущего; то же для расстояния, пока цель движется медленнее 5 м/с.   // ТЗ, критерий 18
TEST(FreeCamera, ChannelsTrackMovingTargetWithoutLag)
{
    for (const double speed : {5.0, 20.0, 30.0})
    {
        for (const int fps : {30, 60, 144})
        {
            SCOPED_TRACE(std::format("yaw {} rad/s at {} fps", speed, fps));

            const double step = 1.0 / double(fps);
            test::Stand stand;
            stand.settle(test::kHead, step, 2.0, 0.0);

            double worst = 0.0;
            double expected = stand.rig().save().free_yaw.target;      // цель на начало кадра
            for (int frame = 0; frame < 3 * fps; ++frame)
            {
                CameraInput input = test::makeInput(test::kHead, step, 2.0, 0.0);
                input.free_yaw_delta = speed * step;
                const test::Step s = stand.step(input);

                worst = std::max(worst, std::abs(s.state.free_yaw.value - expected));
                expected = s.state.free_yaw.target;
            }

            EXPECT_EQ(worst, 0.0);
        }
    }

    for (const double speed : {1.0, 4.0})
    {
        const double step = 1.0 / 30.0;
        test::Stand stand;
        stand.settle(test::kHead, step, 2.0, 0.0);

        double worst = 0.0;
        double expected = stand.rig().save().free_distance.target;     // цель на начало кадра
        for (int frame = 0; frame < 90; ++frame)
        {
            CameraInput input = test::makeInput(test::kHead, step, 2.0, 0.0);
            input.free_distance_delta = (frame / 30) % 2 == 0 ? speed * step : -speed * step;
            const test::Step s = stand.step(input);

            worst = std::max(worst, std::abs(s.state.free_distance.value - expected));
            expected = s.state.free_distance.target;
        }

        EXPECT_EQ(worst, 0.0);
    }
}

// Скачок цели направления на 90° отрабатывается за 0,047 с, шаг расстояния на 0,5 м - за 0,10 с.   // ТЗ, критерий 18
TEST(FreeCamera, StepsAreProcessedInTheirDuration)
{
    const double step = 1.0 / 60.0;

    const auto processed = [&](bool _yaw)
        {
            test::Stand stand;
            stand.settle(test::kHead, step, 2.0, 0.0);

            CameraInput jump = test::makeInput(test::kHead, step, 2.0, 0.0);
            if (_yaw)
                jump.free_yaw_delta = 90.0 * test::kDeg;
            else
                jump.free_distance_delta = 0.5;
            stand.step(jump);                                 // приращение применено в конце кадра

            for (int frame = 1; frame <= 1000; ++frame)
            {
                const test::Step s = stand.step(test::kHead, step, 2.0, 0.0);
                const ScalarTransitionState& channel = _yaw ? s.state.free_yaw : s.state.free_distance;
                if (!channel.active)
                    return double(frame) * step;
            }

            return -1.0;
        };

    const double yaw_time = processed(true);
    const double zoom_time = processed(false);

    test::note(std::format("free camera: 90 deg yaw step in {:.4f} s, 0.5 m distance step in {:.4f} s", yaw_time, zoom_time));
    EXPECT_GE(yaw_time, 0.047 - 1e-9);
    EXPECT_LE(yaw_time, 0.047 + step + 1e-9);
    EXPECT_GE(zoom_time, 0.10 - 1e-9);
    EXPECT_LE(zoom_time, 0.10 + step + 1e-9);
}

// Смена цели направления с 179° на -179° поворачивает камеру на 2°, а не на 358°; внутреннее значение
// free_yaw остаётся непрерывным и развёрнутым.   // ТЗ, критерий 18
TEST(FreeCamera, YawTakesShortestWayAndStaysUnwrapped)
{
    const double step = 1.0 / 60.0;
    const double look_yaw = test::anglesOf(test::kHead)[0] * test::kDeg;

    test::Stand stand;
    stand.settle(test::kHead, step, 2.0, 0.0);

    CameraInput first = test::makeInput(test::kHead, step, 2.0, 0.0);
    first.free_yaw_delta = 179.0 * test::kDeg;
    stand.step(first);
    test::runUntilStill(stand, test::kHead, step, 2.0, 0.0);

    const double before = stand.rig().save().free_yaw.value;
    ASSERT_NEAR(before, look_yaw + 179.0 * test::kDeg, 1e-12);

    // Цель просится на 358° назад; ближайшая разность - 2° вперёд.
    CameraInput second = test::makeInput(test::kHead, step, 2.0, 0.0);
    second.free_yaw_delta = -358.0 * test::kDeg;
    stand.step(second);

    double lowest = before;
    for (int frame = 0; frame < 120; ++frame)
        lowest = std::min(lowest, stand.step(test::kHead, step, 2.0, 0.0).state.free_yaw.value);

    const double after = stand.rig().save().free_yaw.value;
    test::note(std::format("free camera yaw: target 179 -> -179 deg turned the camera by {:.4f} deg", (after - before) * test::kRad));
    EXPECT_NEAR(after - before, 2.0 * test::kDeg, 1e-12);
    EXPECT_GE(lowest, before - 1e-12);
}

// Взгляд, переходящий через ±180° посреди перехода, не даёт разрыва позы (разница не более 10⁻¹² м).   // ТЗ, критерий 18
TEST(FreeCamera, LookCrossing180DoesNotBreakPose)
{
    const double step = 1.0 / 60.0;
    const osg::Matrixd before_turn = test::makePose(0.0, 1.6, 0.0, 179.95, 0.0, 0.0);
    const osg::Matrixd after_turn_wrapped = test::makePose(0.0, 1.6, 0.0, -179.95, 0.0, 0.0);     // через 180°
    const osg::Matrixd after_turn_plain = test::makePose(0.0, 1.6, 0.0, 180.05, 0.0, 0.0);         // без перехода

    test::Stand crossing;
    test::Stand plain;
    crossing.step(test::makeInput(before_turn, step, 2.0, 0.0));       // цель принята
    plain.step(test::makeInput(before_turn, step, 2.0, 0.0));

    double worst = 0.0;
    for (int frame = 0; frame < 60; ++frame)
    {
        const bool turned = frame >= 9;                                 // посреди перехода взгляд проходит через 180°
        const test::Step a = crossing.step(turned ? after_turn_wrapped : before_turn, step, 2.0, 0.0);
        const test::Step b = plain.step(turned ? after_turn_plain : before_turn, step, 2.0, 0.0);

        worst = std::max(worst, test::matrixDifference(a.output.pose, b.output.pose));
    }

    test::note(std::format("look crossing 180 deg during a transition: poses differ by {:.2e}", worst));
    EXPECT_LE(worst, 1e-12);
}
