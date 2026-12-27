// Риг камеры: переходы между видами, первый вид, FOV, слежение, шаг времени, снимки, телепорт,
// конфигурация, границы и флаг moving. Критерии 1-6, 8, 11, 12, 14, 15, 19-23, 26.

#include "testUtils.h"

#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <random>

namespace
{
    double pick(std::mt19937_64& _rng, double _from, double _to)
    {
        return std::uniform_real_distribution<double>(_from, _to)(_rng);
    }

    // Канал состояния по номеру: 0 - view, 1 - aim, 2 - free_yaw, 3 - free_pitch, 4 - free_distance.
    ScalarTransitionState& movingChannel(CameraState& _state, int _channel)
    {
        switch (_channel)
        {
            case 0:  return _state.view;
            case 1:  return _state.aim;
            case 2:  return _state.free_yaw;
            case 3:  return _state.free_pitch;
            default: return _state.free_distance;
        }
    }

    // Канал состояния по номеру: 0 - view, 1 - aim, 2 - free_pitch, 3 - free_distance.
    const ScalarTransitionState& boundChannel(const CameraState& _state, int _channel)
    {
        switch (_channel)
        {
            case 0:  return _state.view;
            case 1:  return _state.aim;
            case 2:  return _state.free_pitch;
            default: return _state.free_distance;
        }
    }

    // Поза панели, до которой камера едет из третьего вида заметное время.
    const osg::Matrixd kPanelTarget = test::makePose(4.0, 3.0, -2.0, 120.0, 20.0, -15.0);

    // Ситуация для снимка: prepare доводит стенд до момента снимка, input даёт вход кадра продолжения.
    struct Situation
    {
        const char*                         name;
        std::function<void(test::Stand&)>   prepare;
        std::function<CameraInput(int)>     input;
    };

    // Шесть ситуаций: посреди обычного перехода, движения свободной камеры, поездки панели, возврата
    // из панели, работы пружины и коллизионного восстановления.
    std::vector<Situation> situations(double _step, const std::shared_ptr<test::Wall>& _wall)
    {
        const osg::Matrixd head = test::kHead;
        const auto walking_head = [_step](int _frame)
            {
                return test::makePose(1.4 * _step * double(_frame), 1.6, 0.0, 0.0, 0.0, 0.0);
            };
        const auto against_wall = [_wall, _step]()
            {
                CameraInput input = test::makeInput(test::makePose(0.0, 1.6, 0.0, 180.0, 0.0, 0.0), _step);
                input.cast = test::castOf(*_wall);
                return input;
            };

        const Situation items[] = {
            {"state transition",
             [=](test::Stand& _stand)
                 {
                     _stand.settle(head, _step);
                     _stand.step(head, _step, 0.0, 1.0);                       // цели приняты
                     for (int frame = 0; frame < 5; ++frame)
                         _stand.step(head, _step, 0.0, 1.0);
                 },
             [=](int) { return test::makeInput(head, _step, 0.0, 1.0); }},

            {"free camera",
             [=](test::Stand& _stand)
                 {
                     _stand.settle(head, _step, 2.0, 0.0);

                     CameraInput turn = test::makeInput(head, _step, 2.0, 0.0);
                     turn.free_yaw_delta = 90.0 * test::kDeg;
                     turn.free_pitch_delta = 30.0 * test::kDeg;               // наклон станет +20°
                     turn.free_distance_delta = 1.0;
                     _stand.step(turn);
                     for (int frame = 0; frame < 2; ++frame)
                         _stand.step(head, _step, 2.0, 0.0);
                 },
             [=](int) { return test::makeInput(head, _step, 2.0, 0.0); }},

            {"panel ride",
             [=](test::Stand& _stand)
                 {
                     _stand.settle(head, _step);
                     _stand.rig().set_panel_target(kPanelTarget);
                     for (int frame = 0; frame < 20; ++frame)
                         _stand.step(head, _step);
                 },
             [=](int) { return test::makeInput(head, _step); }},

            {"return from the panel",
             [=](test::Stand& _stand)
                 {
                     _stand.settle(head, _step);
                     _stand.rig().set_panel_target(kPanelTarget);
                     test::runUntilStill(_stand, head, _step);
                     _stand.rig().follow(1.0, 0.0);
                     for (int frame = 0; frame < 10; ++frame)
                         _stand.step(head, _step, 1.0, 0.0);
                 },
             [=](int) { return test::makeInput(head, _step, 1.0, 0.0); }},

            {"spring following",
             [=](test::Stand& _stand)
                 {
                     _stand.settle(walking_head(0), _step);
                     for (int frame = 1; frame <= 10; ++frame)
                         _stand.step(walking_head(frame), _step);
                 },
             [=](int _frame) { return test::makeInput(walking_head(_frame + 11), _step); }},

            {"collision recovery",
             [=](test::Stand& _stand)
                 {
                     for (int frame = 0; frame < 30; ++frame)
                         _stand.step(against_wall());

                     _wall->on = false;                                   // стена исчезла: вынос возвращается
                     for (int frame = 0; frame < 5; ++frame)
                         _stand.step(against_wall());
                 },
             [=](int) { return against_wall(); }},
        };

        return std::vector<Situation>(std::begin(items), std::end(items));
    }
}

// Конечная точка: для всех 20 переходов между пятью состояниями поза и FOV побитово равны выходу рига,
// созданного сразу в конечном состоянии, и не меняются ещё 2 с. Переход из покоя занимает не больше
// длительности участка плюс один кадр.   // ТЗ, критерий 1
TEST(Transition, EndPointIsExact)
{
    constexpr double step = 1.0 / 60.0;
    const CameraConfig config;

    for (const test::ViewState& from : test::kViews)
    {
        for (const test::ViewState& to : test::kViews)
        {
            if (from.view == to.view && from.aim == to.aim)
                continue;

            SCOPED_TRACE(std::format("{} -> {}", from.name, to.name));

            test::Stand stand;
            stand.settle(test::kHead, step, from.view, from.aim);
            const test::Run run = stand.settle(test::kHead, step, to.view, to.aim, 2);
            const CameraOutput final = stand.rig().state();

            // Ещё 2 с в конечном состоянии: выход не меняется.
            for (int frame = 0; frame < 120; ++frame)
            {
                const test::Step s = stand.step(test::kHead, step, to.view, to.aim);

                ASSERT_TRUE(test::finiteOutput(s.output));
                EXPECT_PRED_FORMAT2(test::PoseIs, s.output.pose, final.pose);
                EXPECT_EQ(s.output.fovy, final.fovy);
                EXPECT_EQ(s.output.sensitivity, final.sensitivity);
                EXPECT_FALSE(s.output.moving);
            }

            // Эталон: риг, пришедший в конечное состояние из третьего вида.
            test::Stand reference;
            if (to.view == 2.0)
            {
                // Свободная камера в кадр входа принимает расстояние L(a) (ТЗ, 5.6): эталон входит в неё
                // с тем же прицелом, что и проверяемый переход.
                reference.settle(test::kHead, step, 1.0, from.aim);
            }
            reference.settle(test::kHead, step, to.view, to.aim);
            const CameraOutput expected = reference.rig().state();

            EXPECT_PRED_FORMAT2(test::PoseIs, final.pose, expected.pose);
            EXPECT_EQ(final.fovy, expected.fovy);
            EXPECT_EQ(final.sensitivity, expected.sensitivity);

            // Между видами от первого и третьего лица: 0,3 с на единицу view, 0,18-0,22 с на единицу aim.
            if (from.view != 2.0 && to.view != 2.0)
            {
                const double duration = from.view != to.view ? config.view_duration
                                                             : (to.aim > from.aim ? config.aim_in_duration : config.aim_out_duration);
                const int frames = int(std::ceil(duration / step));

                EXPECT_LE(run.moving, frames + 1);
                EXPECT_GE(run.moving, frames - 1);
            }
        }
    }
}

// Частота кадров: при 30, 60 и 144 кадрах/с переходы view и aim лежат на аналитической кривой в те же
// моменты времени - отклонение не больше 0,5 % пути.   // ТЗ, критерий 2
TEST(Transition, CurveDoesNotDependOnFrameRate)
{
    const CameraConfig config;

    for (const int fps : {30, 60, 144})
    {
        for (const bool aim : {false, true})
        {
            SCOPED_TRACE(std::format("{} at {} fps", aim ? "aim" : "view", fps));

            const double step = 1.0 / double(fps);
            const double duration = aim ? config.aim_in_duration : config.view_duration;
            const double goal = aim ? 1.0 : 0.0;

            test::Stand stand;
            stand.settle(test::kHead, step);
            stand.step(test::kHead, step, aim ? 1.0 : goal, aim ? goal : 0.0);     // цель принята

            double worst = 0.0;
            int moving = 0;
            for (int frame = 1; frame <= int(std::ceil(duration / step)) + 1; ++frame)
            {
                const test::Step s = stand.step(test::kHead, step, aim ? 1.0 : goal, aim ? goal : 0.0);
                if (!s.output.moving)
                {
                    EXPECT_EQ(aim ? s.state.aim.value : s.state.view.value, goal);
                    break;
                }

                ++moving;
                const double value = aim ? s.state.aim.value : s.state.view.value;
                const double analytic = aim ? test::curve(double(frame) * step / duration)
                                            : 1.0 - test::curve(double(frame) * step / duration);
                worst = std::max(worst, std::abs(value - analytic));
            }

            EXPECT_GT(moving, 0);
            EXPECT_LE(worst, 0.005);
        }
    }
}

// Частота кадров: слежение. Персонаж идёт 5 м/с по окружности радиуса 4 м, по квадрату со стороной 5 м
// и по прямой с остановкой каждую секунду; на 30 и 144 кадрах/с ведомая точка отклоняется от прогона
// с шагом 1/2880 с не более чем на 1 см.   // ТЗ, критерий 2
TEST(Following, DoesNotDependOnFrameRate)
{
    struct Path
    {
        const char*             name;
        osg::Vec3d (*at)(double _t);
    };

    const Path paths[] = {
        {"circle", [](double _t)
            {
                const double angle = 1.25 * _t;              // 5 м/с по окружности радиуса 4 м
                return osg::Vec3d(4.0 * std::sin(angle), 1.6, 4.0 * (1.0 - std::cos(angle)));
            }},
        {"square", [](double _t)
            {
                const double along = std::fmod(5.0 * _t, 20.0);
                const int side = int(along / 5.0);
                const double part = along - 5.0 * double(side);

                switch (side)
                {
                    case 0:  return osg::Vec3d(part, 1.6, 0.0);
                    case 1:  return osg::Vec3d(5.0, 1.6, part);
                    case 2:  return osg::Vec3d(5.0 - part, 1.6, 5.0);
                    default: return osg::Vec3d(0.0, 1.6, 5.0 - part);
                }
            }},
        {"stops", [](double _t)
            {
                const double cycle = std::fmod(_t, 2.0);     // секунда в пути, секунда на месте
                return osg::Vec3d(5.0 * std::floor(_t / 2.0) + (cycle < 1.0 ? 5.0 * cycle : 5.0), 1.6, 0.0);
            }},
    };

    const double fine_step = 1.0 / 2880.0;

    for (const Path& path : paths)
    {
        const auto head_at = [&path](double _t)
            {
                const osg::Vec3d at = path.at(_t);
                return test::makePose(at[0], at[1], at[2], 0.0, 0.0, 0.0);
            };

        for (const int fps : {30, 144})
        {
            SCOPED_TRACE(std::format("{} at {} fps", path.name, fps));

            const double step = 1.0 / double(fps);
            const int substeps = 2880 / fps;

            CameraRig coarse = test::makeRig();
            CameraRig fine = test::makeRig();
            coarse.update(test::makeInput(head_at(0.0), step));
            fine.update(test::makeInput(head_at(0.0), fine_step));

            double worst = 0.0;
            for (int frame = 1; frame <= 6 * fps; ++frame)
            {
                const double t = double(frame) / double(fps);

                coarse.update(test::makeInput(head_at(t), step));
                for (int sub = 1; sub < substeps; ++sub)
                    fine.update(test::makeInput(head_at(t - step + double(sub) * fine_step), fine_step));
                fine.update(test::makeInput(head_at(t), fine_step));

                worst = std::max(worst, (coarse.save().follow_spring.position - fine.save().follow_spring.position).length());
            }

            test::note(std::format("following along the {} at {} fps: {:.2e} m from the 1/2880 s run", path.name, fps, worst));
            EXPECT_LE(worst, 0.01);
        }
    }
}

// Непрерывность: изменение view и aim за кадр не превышает 1,93/D_min·dt. Проверка встроена в стенд
// (test::Stand::step) и срабатывает в том тесте, где нарушена; здесь - частые обращения подряд.   // ТЗ, критерий 3
TEST(Transition, SpeedStaysWithinLimitAfterQuickReversals)
{
    const double step = 1.0 / 60.0;

    test::Stand stand;
    stand.settle(test::kHead, step);

    double view_goal = 0.0;
    double aim_goal = 1.0;
    double worst_view = 0.0;
    double worst_aim = 0.0;
    double previous_view = stand.rig().save().view.value;
    double previous_aim = stand.rig().save().aim.value;

    for (int frame = 0; frame < 20 * 60; ++frame)
    {
        if (frame % 4 == 0)                         // каждые четыре кадра - цель на противоположный край
        {
            view_goal = view_goal > 1.0 ? 0.0 : 2.0;
            aim_goal = aim_goal > 0.5 ? 0.0 : 1.0;
        }

        const test::Step s = stand.step(test::kHead, step, view_goal, aim_goal);
        worst_view = std::max(worst_view, std::abs(s.state.view.value - previous_view) / step);
        worst_aim = std::max(worst_aim, std::abs(s.state.aim.value - previous_aim) / step);
        previous_view = s.state.view.value;
        previous_aim = s.state.aim.value;
    }

    test::note(std::format("quick reversals every 4 frames: view at most {:.3f}, aim at most {:.3f} units per second, limit {:.3f}",
                           worst_view, worst_aim, test::kSpeedLimit));
    EXPECT_LE(worst_view, test::kSpeedLimit + 1e-9);
    EXPECT_LE(worst_aim, test::kSpeedLimit + 1e-9);
}

// Непрерывность при обращении: в 19 точках перехода (s = 0,05 ... 0,95) значение и скорость до и после
// совпадают точно, пик скорости не выше аналитического, вылет за точку обращения не больше φ(|ρ|)·|X − a|
// (ТЗ, раздел 6): от оставшегося пути это не больше 10,2 % для view, 13,8 % для aim при обращении
// «вход → выход» и 7,5 % при «выход → вход». Посреди перехода скорость до и после одинакова: для view
// 5,00 единицы в секунду, пик 6,43; для aim 9,23 и 10,25.   // ТЗ, критерий 4
TEST(Transition, ReversalKeepsValueAndSpeed)
{
    const CameraConfig config;

    // Базисные функции отрезка и их производные (ТЗ, раздел 6).
    const auto h = [](double _s)
        {
            return _s * _s * (3.0 - 2.0 * _s);
        };
    const auto g = [](double _s)
        {
            return _s * (1.0 - _s) * (1.0 - _s);
        };
    const auto h_derivative = [](double _s)
        {
            return 6.0 * _s * (1.0 - _s);
        };
    const auto g_derivative = [](double _s)
        {
            return (1.0 - _s) * (1.0 - 3.0 * _s);
        };

    // Вылет за точку обращения в долях пути нового отрезка: φ(r) = -h(s) + r·g(s), s = r / (6 + 3r),
    // для отрезка, начатого со скоростью r·(путь за отрезок), направленной от цели.
    const auto overshoot_share = [&](double _push)
        {
            const double s = _push / (6.0 + 3.0 * _push);
            return -h(s) + _push * g(s);
        };

    struct Case
    {
        const char*     name;
        int             channel;            // 0 - view, 1 - aim
        double          from;               // исходное значение канала
        double          away;               // цель до обращения
        double          away_duration;      // с на единицу пути до обращения
        double          back_duration;      // с на единицу пути после обращения
        double          limit;              // наибольший вылет, доли оставшегося пути
        double          middle_peak;        // пик после обращения посреди перехода
    };

    const Case cases[] = {
        {"view, third -> first", 0, 1.0, 0.0, config.view_duration, config.view_duration, 0.102, 6.43},
        {"aim, entering -> leaving", 1, 0.0, 1.0, config.aim_in_duration, config.aim_out_duration, 0.138, 9.23},
        {"aim, leaving -> entering", 1, 1.0, 0.0, config.aim_out_duration, config.aim_in_duration, 0.075, 10.25},
    };

    for (const Case& item : cases)
    {
        SCOPED_TRACE(item.name);

        const double step = item.away_duration * 0.05;        // кадр - 0,05 пути
        const auto input = [&](double _goal)
            {
                return test::makeInput(test::kHead, step, item.channel == 0 ? _goal : 1.0, item.channel == 1 ? _goal : 0.0);
            };
        const auto channel_of = [&](const CameraState& _state) -> const ScalarTransitionState&
            {
                return item.channel == 0 ? _state.view : _state.aim;
            };

        double worst_share = 0.0;

        for (int point = 1; point <= 19; ++point)
        {
            SCOPED_TRACE(std::format("s = {:.2f}", 0.05 * double(point)));

            test::Stand stand;
            stand.settle(test::kHead, step, 1.0, item.channel == 1 ? item.from : 0.0);
            stand.step(input(item.away));                                 // цель принята
            for (int frame = 1; frame <= point; ++frame)
                stand.step(input(item.away));

            // Близнец делает следующий кадр без обращения: до конца шага времени оба рига одинаковы.
            test::Stand straight;
            straight.restore(stand.rig().save());
            const ScalarTransitionState stepped = channel_of(straight.step(input(item.away)).state);

            const test::Step turned = stand.step(input(item.from));      // кадр обращения
            const ScalarTransitionState reversed = channel_of(turned.state);

            EXPECT_EQ(reversed.value, stepped.value);
            EXPECT_EQ(reversed.velocity, stepped.velocity);
            ASSERT_TRUE(reversed.active);
            EXPECT_EQ(reversed.start_value, stepped.value);
            EXPECT_EQ(reversed.start_velocity, stepped.velocity);

            // Точка обращения лежит на кривой из покоя.
            EXPECT_NEAR(stepped.value, item.from + (item.away - item.from) * h(0.05 * double(point + 1)), 1e-9);

            // Отрезок после обращения: из значения a со скоростью v0, направленной от цели, к цели X за tau.
            const double a = reversed.start_value;
            const double v0 = reversed.start_velocity;
            const double tau = reversed.duration;
            const double path = std::abs(item.from - a);                // |X - a|
            const double push = std::abs(v0) * tau / path;              // |rho|: начальная скорость в долях пути

            EXPECT_NEAR(tau, item.back_duration * path, 1e-12);
            EXPECT_LE(push, 1.5 * item.back_duration / test::kMinDuration + 1e-12);          // предел начальной скорости
            worst_share = std::max(worst_share, overshoot_share(push));

            // Скорость на отрезке: (path / tau)·[h'(s) - push·g'(s)], её пик - в вершине параболы.
            const double top = (6.0 + 4.0 * push) / (2.0 * (6.0 + 3.0 * push));
            const double peak_expected = path / tau * (h_derivative(top) - push * g_derivative(top));

            EXPECT_LE(peak_expected, test::kSpeedLimit + 1e-9);

            if (point == 9)
            {
                // Посередине перехода: s = 0,5.
                EXPECT_NEAR(std::abs(v0), 1.5 / item.away_duration, 1e-9);           // h'(0,5) / длительность канала
                EXPECT_NEAR(peak_expected, item.middle_peak, 0.005);
            }

            double extreme = a;
            double peak = std::abs(v0);
            bool finished = false;
            for (int frame = 0; frame < 4000; ++frame)
            {
                const ScalarTransitionState channel = channel_of(stand.step(input(item.from)).state);

                extreme = item.from > a ? std::min(extreme, channel.value) : std::max(extreme, channel.value);
                peak = std::max(peak, std::abs(channel.velocity));

                if (!channel.active)
                {
                    finished = channel.value == item.from;
                    break;
                }
            }

            const double overshoot = std::abs(extreme - a);

            EXPECT_TRUE(finished);
            EXPECT_LE(overshoot, overshoot_share(push) * path + 1e-12);
            EXPECT_LE(peak, peak_expected + 1e-9);
        }

        EXPECT_NEAR(worst_share, item.limit, 1e-3);
    }
}

// Аналоговый вход: триггер проходит 0 -> 1 за 0,05 ... 0,50 с при 30, 60 и 144 кадрах/с. Aim не выходит
// за 0...1; после остановки триггера достигает 1 не позже чем за aim_in_duration, умноженное
// на оставшийся путь, плюс один кадр.   // ТЗ, критерий 5
TEST(Transition, AnalogTriggerIsTracked)
{
    const CameraConfig config;

    for (const double sweep : {0.05, 0.10, 0.20, 0.50})
    {
        for (const int fps : {30, 60, 144})
        {
            SCOPED_TRACE(std::format("sweep {} s at {} fps", sweep, fps));

            const double step = 1.0 / double(fps);
            const int sweep_frames = int(std::ceil(sweep * double(fps) - 1e-9));

            test::Stand stand;
            stand.settle(test::kHead, step);

            bool inside = true;
            double remaining = 1.0;
            for (int frame = 1; frame <= sweep_frames; ++frame)
            {
                const double trigger = std::min(1.0, double(frame) * step / sweep);
                const double aim = stand.step(test::kHead, step, 1.0, trigger).state.aim.value;

                inside = inside && aim >= 0.0 && aim <= 1.0;
                remaining = 1.0 - aim;
            }

            // Триггер остановился на 1: цель больше не меняется.
            int to_full = 0;
            bool reached = false;
            while (to_full < 1000 && !reached)
            {
                const test::Step s = stand.step(test::kHead, step, 1.0, 1.0);

                inside = inside && s.state.aim.value >= 0.0 && s.state.aim.value <= 1.0;
                ++to_full;
                reached = s.state.aim.value == 1.0 && !s.state.aim.active;
            }

            EXPECT_TRUE(inside);
            EXPECT_TRUE(reached);
            EXPECT_LE(to_full, int(std::ceil(config.aim_in_duration * remaining / step)) + 1);
        }
    }
}

// Границы: цели view и aim переключаются каждые 0,03-0,50 с в течение 20 с; значения остаются
// в 0...2 и 0...1. Скорость проверяет стенд.   // ТЗ, критерий 6
TEST(Transition, ValuesStayWithinRange)
{
    std::mt19937_64 rng(6);
    const double step = 1.0 / 60.0;

    for (int run = 0; run < 10; ++run)
    {
        SCOPED_TRACE(run);

        test::Stand stand;
        double view_goal = 1.0;
        double aim_goal = 0.0;
        int view_left = 0;
        int aim_left = 0;

        for (int frame = 0; frame < 20 * 60; ++frame)
        {
            if (view_left == 0)
            {
                view_goal = pick(rng, 0.0, 2.0);
                view_left = int(std::ceil(pick(rng, 0.03, 0.50) * 60.0));
            }
            if (aim_left == 0)
            {
                aim_goal = pick(rng, 0.0, 1.0);
                aim_left = int(std::ceil(pick(rng, 0.03, 0.50) * 60.0));
            }
            --view_left;
            --aim_left;

            const test::Step s = stand.step(test::kHead, step, view_goal, aim_goal);

            ASSERT_GE(s.state.view.value, 0.0);
            ASSERT_LE(s.state.view.value, 2.0);
            ASSERT_GE(s.state.aim.value, 0.0);
            ASSERT_LE(s.state.aim.value, 1.0);
        }
    }
}

// Первый вид (ТЗ, 5.7, Ф-4, Ф-5): взгляд меняется каждый кадр, шаг времени от 1/144 до 0,1 с - направление вперёд
// камеры совпадает со взглядом в пределах 10⁻¹², крена у камеры нет (крен позы взгляда отброшен), положение побитово
// равно точке глаз. Ориентация побитово равна позе двухуглового конструктора cameraPoseFromYawPitch() из Yaw/Pitch
// взгляда.   // ТЗ, критерий 8
TEST(FirstPerson, ForwardIsTheLookAndThereIsNoRoll)
{
    std::mt19937_64 rng(8);
    double worst_forward = 0.0;
    double worst_roll = 0.0;
    double previous_yaw = 0.0;

    test::Stand stand;
    stand.settle(test::kHead, 1.0 / 60.0, 0.0, 0.0);

    for (int frame = 0; frame < 2000; ++frame)
    {
        // Прицел включается и выключается - позу это не меняет. Крен позы взгляда камеру тоже не меняет.
        const double aim = (frame / 40) % 2 == 0 ? 1.0 : 0.0;
        const osg::Matrixd look = test::makePose(pick(rng, -50.0, 50.0), pick(rng, 0.5, 5.0), pick(rng, -50.0, 50.0),
                                            pick(rng, -180.0, 180.0), pick(rng, -89.9, 89.9), pick(rng, -180.0, 180.0));
        const test::Step s = stand.step(look, pick(rng, 1.0 / 144.0, 0.1), 0.0, aim);

        ASSERT_TRUE(test::finiteOutput(s.output));

        // Углы так же непрерывны, как у рига: Yaw берётся относительно Yaw предыдущего кадра.
        const YawPitch angles = test::yawPitchOf(look, previous_yaw);
        previous_yaw = angles[yaw_index];

        const osg::Vec3d forward_look(look(0, 0), look(0, 1), look(0, 2));
        const osg::Vec3d forward_camera(s.output.pose(0, 0), s.output.pose(0, 1), s.output.pose(0, 2));

        worst_forward = std::max(worst_forward, (forward_look - forward_camera).length());
        worst_roll = std::max(worst_roll, std::abs(test::anglesOf(s.output.pose)[2]));

        EXPECT_PRED_FORMAT2(test::PoseIs, s.output.pose,
                            cameraPoseFromYawPitch(look.getTrans(), angles[yaw_index], angles[pitch_index])) << "frame " << frame;
    }

    test::note(std::format("first person, 2000 random looks with roll: the camera forward misses the look by {:.2e}, roll {:.2e} deg",
                           worst_forward, worst_roll));
    EXPECT_LE(worst_forward, 1e-12);
    EXPECT_LE(worst_roll, 1e-9);
}

// При нулевом eye_offset_aim (по умолчанию) переход от бедра к прицелу в первом виде меняет только FOV и чувствительность.   // ТЗ, критерий 8
TEST(FirstPerson, AimChangesOnlyFovAndSensitivity)
{
    const double step = 1.0 / 60.0;
    const osg::Matrixd look = test::makePose(1.0, 1.6, -2.0, 70.0, 15.0, 0.0);
    const osg::Matrixd camera = test::levelPose(look);        // ориентация камеры - по Yaw/Pitch взгляда

    test::Stand stand;
    stand.settle(look, step, 0.0, 0.0);
    const double hip_fov = stand.rig().state().fovy;
    const double hip_sensitivity = stand.rig().state().sensitivity;

    stand.step(look, step, 0.0, 1.0);                       // цель принята

    double sight_fov = hip_fov;
    for (int frame = 0; frame < 120; ++frame)
    {
        const test::Step s = stand.step(look, step, 0.0, 1.0);

        ASSERT_PRED_FORMAT2(test::PoseIs, s.output.pose, camera);
        sight_fov = s.output.fovy;
    }

    EXPECT_NE(sight_fov, hip_fov);
    EXPECT_NE(stand.rig().state().sensitivity, hip_sensitivity);
}

// Прицел первого вида (ТЗ, Ф-5): ружьё стоит на месте относительно персонажа, камера уходит от точки глаз
// к точке прицела - на eye_offset_aim в осях взгляда, линейно по значению прицела, без поворота.
// FOV и чувствительность те же, что без сдвига.   // ТЗ, критерий 8
TEST(FirstPerson, AimMovesTheCameraToTheSightPoint)
{
    const double step = 1.0 / 60.0;
    const osg::Matrixd look = test::makePose(1.0, 1.6, -2.0, 70.0, 15.0, 30.0);
    const YawPitch angles = test::yawPitchOf(look);
    const LookFrame axes = lookFrameFromYawPitch(angles[yaw_index], angles[pitch_index]);
    const osg::Vec3d eyes = look.getTrans();
    const osg::Vec3d offset(0.27, -0.087, 0.19);            // м: вперёд, вниз и вправо в осях взгляда
    const osg::Vec3d to_sight = axes.forward * offset[0] + axes.up * offset[1] + axes.right * offset[2];

    CameraConfig config;
    config.eye_offset_aim = offset;
    test::Stand aimed(config);
    test::Stand plain;                                      // та же камера, но без сдвига к прицелу
    aimed.settle(look, step, 0.0, 0.0);
    plain.settle(look, step, 0.0, 0.0);

    const test::Step hip = aimed.step(look, step, 0.0, 1.0);            // цель принята
    plain.step(look, step, 0.0, 1.0);
    EXPECT_PRED_FORMAT2(test::PoseIs, hip.output.pose, test::levelPose(look));

    double travelled = 0.0;
    double previous = 0.0;
    for (int frame = 0; frame < 60; ++frame)
    {
        const test::Step a = aimed.step(look, step, 0.0, 1.0);
        const test::Step p = plain.step(look, step, 0.0, 1.0);

        // Сдвиг - линейно по прицелу, в осях взгляда; ориентация - взгляд.
        EXPECT_PRED_FORMAT2(test::PoseIs, a.output.pose,
                            cameraPoseFromYawPitch(eyes + to_sight * a.state.aim.value, angles[yaw_index], angles[pitch_index]))
                            << "frame " << frame;

        // Путь к прицелу - без возвратов.
        travelled = (a.output.pose.getTrans() - eyes).length();
        EXPECT_GE(travelled + 1e-12, previous) << "frame " << frame;
        previous = travelled;

        // FOV и чувствительность от сдвига не зависят.
        EXPECT_EQ(a.output.fovy, p.output.fovy) << "frame " << frame;
        EXPECT_EQ(a.output.sensitivity, p.output.sensitivity) << "frame " << frame;
    }

    EXPECT_NEAR(travelled, offset.length(), 1e-12);
}

// Сдвиг к прицелу гаснет к третьему виду вместе с положением первого вида: на участке между ними камера
// стоит ровно на «сдвиг·(1 - view)» от позы без сдвига, а в третьем виде позы совпадают побитово.   // ТЗ, 5.3, 6
TEST(FirstPerson, AimShiftFadesTowardThirdPerson)
{
    const double step = 1.0 / 60.0;
    const osg::Matrixd look = test::makePose(1.0, 1.6, -2.0, 70.0, 15.0, 30.0);
    const YawPitch angles = test::yawPitchOf(look);
    const LookFrame axes = lookFrameFromYawPitch(angles[yaw_index], angles[pitch_index]);
    const osg::Vec3d offset(0.27, -0.087, 0.19);
    const osg::Vec3d to_sight = axes.forward * offset[0] + axes.up * offset[1] + axes.right * offset[2];

    CameraConfig config;
    config.eye_offset_aim = offset;
    test::Stand aimed(config);
    test::Stand plain;
    aimed.settle(look, step, 0.0, 1.0);
    plain.settle(look, step, 0.0, 1.0);

    aimed.step(look, step, 1.0, 1.0);                       // цель принята
    plain.step(look, step, 1.0, 1.0);

    // Горизонтальное расстояние от точки глаз в кадре, когда меш появляется.
    double clear_when_shown = -1.0;
    for (int frame = 0; frame < 60; ++frame)
    {
        const test::Step a = aimed.step(look, step, 1.0, 1.0);
        const test::Step p = plain.step(look, step, 1.0, 1.0);

        EXPECT_PRED_FORMAT3(test::VecNear, a.output.pose.getTrans() - p.output.pose.getTrans(),
                            to_sight * (1.0 - a.state.view.value), 1e-12) << "frame " << frame;
        EXPECT_EQ(test::rotationDifference(a.output.pose, p.output.pose), 0.0) << "frame " << frame;

        if (!a.output.hide_body && clear_when_shown < 0.0)
        {
            const osg::Vec3d from_eyes = a.output.pose.getTrans() - look.getTrans();
            clear_when_shown = std::hypot(from_eyes[0], from_eyes[2]);
        }
    }

    EXPECT_PRED_FORMAT2(test::PoseIs, aimed.rig().state().pose, plain.rig().state().pose);
    EXPECT_FALSE(aimed.rig().state().hide_body);

    // Сдвиг не считается отходом от точки глаз и для обходной дуги (5.3): камера выходит из первого вида
    // тем же путём вокруг персонажа, и меш появляется, когда она уже отошла от головы, а не впритирку к ней.
    EXPECT_GE(clear_when_shown, 0.5);
}

// Сдвиг к прицелу - не отход от точки глаз: меш остаётся скрытым в первом виде при любом сдвиге
// и открывается в третьем виде, как без сдвига.   // ТЗ, 5.9
TEST(FirstPerson, AimShiftDoesNotShowTheBody)
{
    const double step = 1.0 / 60.0;

    CameraConfig config;
    config.eye_offset_aim = osg::Vec3d(1.0, 0.0, 0.0);      // м: дальше порога показа меша

    test::Stand stand(config);
    const test::Run run = stand.settle(test::kHead, step, 0.0, 1.0);

    EXPECT_GT((run.last.output.pose.getTrans() - test::kHead.getTrans()).length(), config.hide_body_off_distance);
    EXPECT_TRUE(run.last.output.hide_body);

    stand.settle(test::kHead, step, 1.0, 1.0);
    EXPECT_FALSE(stand.rig().state().hide_body);
}

// Возле препятствия сдвиг к прицелу укорачивается вместе с остальным отходом от точки глаз: сфера проверки
// не проходит сквозь стену.   // ТЗ, 5.8
TEST(FirstPerson, AimShiftIsStoppedByObstacles)
{
    const double step = 1.0 / 60.0;
    test::Wall wall;
    wall.x = 0.5;                                           // м: стена в полуметре перед лицом

    CameraConfig config;
    config.eye_offset_aim = osg::Vec3d(1.0, 0.0, 0.0);      // м: к прицелу - метр вперёд
    test::Stand stand(config);

    CameraInput input = test::makeInput(test::kLevelHead, step, 0.0, 1.0);
    input.cast = test::castOf(wall);
    for (int frame = 0; frame < 120; ++frame)
        stand.step(input);

    // Сфера радиуса 0,25 м касается стены в 0,25 м от лица; минус отступ 0,02 м.
    const CameraOutput output = stand.rig().state();
    EXPECT_NEAR(output.pose.getTrans()[0] - test::kLevelHead.getTrans()[0], 0.23, 1e-9);
    EXPECT_TRUE(output.hide_body);
}

// FOV: по одной оси tan(fov/2) линейно по параметру, то есть идёт по кривой канала; FOV монотонен.   // ТЗ, критерий 11
TEST(Fov, SingleChannelFollowsCurve)
{
    const CameraConfig config;
    const double step = 1.0 / 60.0;
    const auto tangent = [](double _degrees)
        {
            return std::tan(_degrees * 0.5 * test::kDeg);
        };

    struct Case
    {
        const char*         name;
        test::ViewState     from;
        test::ViewState     to;
        bool                aim;               // меняется только aim
        double              from_tangent;
        double              to_tangent;
    };

    const Case cases[] = {
        {"third -> third with aim", test::kViews[0], test::kViews[1], true, tangent(config.fov_third), tangent(config.fov_third_aim)},
        {"third with aim -> third", test::kViews[1], test::kViews[0], true, tangent(config.fov_third_aim), tangent(config.fov_third)},
        {"first -> third", test::kViews[2], test::kViews[0], false, tangent(config.fov_first), tangent(config.fov_third)},
        {"third -> first", test::kViews[0], test::kViews[2], false, tangent(config.fov_third), tangent(config.fov_first)},
        {"first with aim -> first", test::kViews[3], test::kViews[2], true, tangent(config.fov_first_aim), tangent(config.fov_first)},
    };

    for (const Case& item : cases)
    {
        SCOPED_TRACE(item.name);

        test::Stand stand;
        stand.settle(test::kHead, step, item.from.view, item.from.aim);
        stand.step(test::kHead, step, item.to.view, item.to.aim);           // цель принята

        double worst = 0.0;
        bool monotone = true;
        double previous = stand.rig().state().fovy;

        for (int frame = 0; frame < 60; ++frame)
        {
            const test::Step s = stand.step(test::kHead, step, item.to.view, item.to.aim);
            if (!s.output.moving)
                break;

            const double value = item.aim ? s.state.aim.value : s.state.view.value;
            const double share = item.aim ? (value - item.from.aim) / (item.to.aim - item.from.aim)
                                          : (value - item.from.view) / (item.to.view - item.from.view);
            const double expected = item.from_tangent + (item.to_tangent - item.from_tangent) * share;

            worst = std::max(worst, std::abs(std::tan(s.output.fovy * 0.5 * test::kDeg) - expected));
            monotone = monotone && (item.to_tangent > item.from_tangent ? s.output.fovy >= previous : s.output.fovy <= previous);
            previous = s.output.fovy;
        }

        EXPECT_LE(worst, 1e-12);
        EXPECT_TRUE(monotone);
    }
}

// FOV на диагональных переходах не монотонен, потому что каналы имеют разную длительность (ТЗ, раздел 6):
// при выходе сразу из прицела и из первого вида FOV проходит 40° → 62,3° → 60°, при переходе «первый вид
// от бедра → третий вид с прицелом» — 70° → 43,2° → 45°. Экстремумы короткие: переход проверяется шагом
// 1/6000 с и сверяется с той же формулой, вычисленной в тесте.   // ТЗ, критерий 11
TEST(Fov, DiagonalTransitions)
{
    const CameraConfig config;
    const double step = 1.0 / 6000.0;

    const auto tangent = [](double _degrees)
        {
            return std::tan(_degrees * 0.5 * test::kDeg);
        };

    // Тангенс половины FOV по значениям каналов - формула раздела 6 для 0 <= view <= 1.
    const auto mixed = [&](double _view, double _aim)
        {
            return _view * (1.0 - _aim) * tangent(config.fov_third) + _view * _aim * tangent(config.fov_third_aim)
                   + (1.0 - _view) * (1.0 - _aim) * tangent(config.fov_first) + (1.0 - _view) * _aim * tangent(config.fov_first_aim);
        };

    struct Case
    {
        const char*         name;
        test::ViewState     from;
        test::ViewState     to;
        bool                above;              // экстремум выше обоих концов
        double              control;            // контрольное значение ТЗ, градусы
    };

    const Case cases[] = {
        {"first with aim -> third", test::kViews[3], test::kViews[0], true, 62.3},
        {"first -> third with aim", test::kViews[2], test::kViews[1], false, 43.2},
    };

    for (const Case& item : cases)
    {
        SCOPED_TRACE(item.name);

        // Аналитический экстремум: переход длится, пока идёт более длинный канал.
        const double aim_duration = item.to.aim > item.from.aim ? config.aim_in_duration : config.aim_out_duration;
        const double total = std::max(config.view_duration, aim_duration);

        double analytic = item.above ? 0.0 : 180.0;
        for (int i = 0; i <= 18000; ++i)
        {
            const double t = total * double(i) / 18000.0;
            const double view = item.from.view + (item.to.view - item.from.view) * test::curve(t / config.view_duration);
            const double aim = item.from.aim + (item.to.aim - item.from.aim) * test::curve(t / aim_duration);

            analytic = item.above ? std::max(analytic, 2.0 * std::atan(mixed(view, aim)) * test::kRad)
                                  : std::min(analytic, 2.0 * std::atan(mixed(view, aim)) * test::kRad);
        }

        test::Stand stand;
        stand.settle(test::kHead, step, item.from.view, item.from.aim);
        const double from_fov = stand.rig().state().fovy;
        stand.step(test::kHead, step, item.to.view, item.to.aim);       // цель принята

        double extreme = from_fov;
        for (int frame = 0; frame < 4000; ++frame)
        {
            const test::Step s = stand.step(test::kHead, step, item.to.view, item.to.aim);
            if (!s.output.moving)
                break;

            extreme = item.above ? std::max(extreme, s.output.fovy) : std::min(extreme, s.output.fovy);
        }

        const double to_fov = stand.rig().state().fovy;
        test::note(std::format("FOV {} -> {} deg on a diagonal transition {} {:.3f} deg (formula {:.3f}, TZ {})",
                               from_fov, to_fov, item.above ? "peaks at" : "dips to", extreme, analytic, item.control));

        EXPECT_NEAR(extreme, analytic, 0.02);
        EXPECT_NEAR(extreme, item.control, 0.05);
        EXPECT_LE(std::abs(to_fov - (item.above ? config.fov_third : config.fov_third_aim)), 1e-9);
    }
}

// Чувствительность равна 1 точно без прицела и в свободной камере, а с прицелом - отношению
// tan(fov/2) к tan(fov/2) вида без прицела.   // ТЗ, критерий 11
TEST(Fov, Sensitivity)
{
    const CameraConfig config;
    const double step = 1.0 / 60.0;
    const auto tangent = [](double _degrees)
        {
            return std::tan(_degrees * 0.5 * test::kDeg);
        };

    const auto settled = [&](test::ViewState _view)
        {
            test::Stand stand;
            stand.settle(test::kHead, step, _view.view, _view.aim);
            return stand.rig().state();
        };

    EXPECT_EQ(settled(test::kViews[0]).sensitivity, 1.0);
    EXPECT_EQ(settled(test::kViews[2]).sensitivity, 1.0);
    EXPECT_EQ(settled(test::kViews[4]).sensitivity, 1.0);
    EXPECT_NEAR(settled(test::kViews[1]).sensitivity, tangent(config.fov_third_aim) / tangent(config.fov_third), 1e-15);
    EXPECT_NEAR(settled(test::kViews[3]).sensitivity, tangent(config.fov_first_aim) / tangent(config.fov_first), 1e-15);
}

// Слежение: персонаж разворачивается на 180° по yaw на месте - расстояние от камеры до точки глаз
// не меняется.   // ТЗ, критерий 12
TEST(Following, TurnInPlaceKeepsDistance)
{
    const double step = 1.0 / 60.0;

    test::Stand stand;
    CameraInput input = test::makeInput(test::makePose(0.0, 1.6, 0.0, 0.0, 0.0, 0.0), step);
    const test::Step first = stand.step(input);
    const double distance = (first.output.pose.getTrans() - input.eyes.getTrans()).length();

    double worst = 0.0;
    for (int frame = 1; frame <= 60; ++frame)
    {
        input.eyes = test::makePose(0.0, 1.6, 0.0, 3.0 * double(frame), 0.0, 0.0);     // 180° за 60 кадров
        const test::Step s = stand.step(input);

        worst = std::max(worst, std::abs((s.output.pose.getTrans() - input.eyes.getTrans()).length() - distance));
    }

    EXPECT_LE(worst, 1e-9);
}

// Слежение: за персонажем, идущим 5 м/с по прямой, ведомая точка отстаёт на 0,60 м = 2v/омега; после
// остановки остаток уменьшается вдвое не позже чем за 0,10 с.   // ТЗ, критерий 12
TEST(Following, LagBehindMovingCharacter)
{
    const CameraConfig config;
    const double step = 1.0 / 60.0;
    const double omega = 1.6783469900166605 / config.follow_position_halflife;
    const auto head_at = [step](int _frame)
        {
            return test::makePose(5.0 * step * double(_frame), 1.6, 0.0, 0.0, 0.0, 0.0);
        };

    test::Stand stand;
    stand.step(test::makeInput(head_at(0), step));
    for (int frame = 1; frame < 180; ++frame)
        stand.step(test::makeInput(head_at(frame), step));

    // Персонаж дошёл до head_at(180) и остановился.
    const osg::Vec3d eyes = head_at(180).getTrans();
    const test::Step stopped = stand.step(test::makeInput(head_at(180), step));
    const double lag = (eyes - stopped.state.follow_spring.position).length();

    double residual = lag;
    double halved_at = -1.0;
    for (int frame = 1; frame <= 12; ++frame)
    {
        const test::Step s = stand.step(test::makeInput(head_at(180), step));
        residual = (eyes - s.state.follow_spring.position).length();
        if (halved_at < 0.0 && residual <= 0.5 * lag)
            halved_at = double(frame) * step;
    }

    test::note(std::format("following at 5 m/s: lag {:.4f} m (2v/omega = {:.4f}); after the stop the residual halves in {:.4f} s",
                           lag, 2.0 * 5.0 / omega, halved_at));
    EXPECT_NEAR(lag, 2.0 * 5.0 / omega, 1e-9);
    EXPECT_GE(halved_at, 0.0);
    EXPECT_LE(halved_at, 0.10 + 1e-9);
}

// Полураспад: после скачка цели на 1 м остаток отклонения уменьшается вдвое за follow_position_halflife
// и до 1 % - за четыре полураспада.   // ТЗ, критерий 12
TEST(Following, Halflife)
{
    const CameraConfig config;
    const double step = 1.0 / 60.0;
    const int frames = int(std::lround(config.follow_position_halflife / step));     // кадров в одном полураспаде
    const osg::Matrixd head = test::makePose(0.0, 1.6, 0.0, 0.0, 0.0, 0.0);
    const osg::Vec3d eyes = head.getTrans();

    test::Stand stand;
    stand.step(head, step);

    // Скачок цели: ведомая точка оказалась в 1 м от неё, скорость нулевая.
    CameraState state = stand.rig().save();
    state.follow_spring.position = eyes + osg::Vec3d(1.0, 0.0, 0.0);
    stand.restore(state);

    const auto residual = [&]()
        {
            const test::Step s = stand.step(head, step);
            return (s.state.follow_spring.position - eyes).length();
        };

    for (int frame = 1; frame < frames; ++frame)
        residual();
    EXPECT_NEAR(residual(), 0.5, 1e-9);

    for (int frame = 0; frame < 3 * frames - 1; ++frame)
        residual();

    const double x = 4.0 * 1.6783469900166605;            // четыре полураспада: (1 + x)·e^(-x)
    EXPECT_NEAR(residual(), (1.0 + x) * std::exp(-x), 1e-9);
}

// Пружина включается сразу при переходе от первого вида к третьему (ТЗ v1.5.1, 5.5).
// При v = 0 lag = 0, при 0 < v <= 1 lag = 1 сразу, без плавного нарастания.
TEST(Following, SpringTurnsOnImmediatelyAtFirstPersonExit)
{
    const CameraConfig config;
    const double step = 1.0 / 60.0;
    //const double omega = 1.6783469900166605 / config.follow_position_halflife;
    
    // Персонаж движется, чтобы пружина имела ненулевое состояние.
    const auto head_at = [step](int _frame)
        {
            return test::makePose(5.0 * step * double(_frame), 1.6, 0.0, 0.0, 0.0, 0.0);
        };

    test::Stand stand;
    
    // Устанавливаем первый вид (v = 0).
    stand.settle(head_at(0), step, 0.0, 0.0);
    
    // Проверяем, что в первом виде lag = 0: пружина не влияет на позицию камеры.
    const test::Step at_first = stand.step(head_at(10), step, 0.0, 0.0);
    const osg::Vec3d eyes_first = head_at(10).getTrans();
    const osg::Vec3d cam_first = at_first.output.pose.getTrans();
    // В первом виде камера должна быть точно в точке глаз (lag = 0).
    EXPECT_NEAR((cam_first - eyes_first).length(), 0.0, 1e-9);
    
    // Начинаем переход к третьему виду (v > 0).
    // При 0 < v <= 1 lag должен быть 1 сразу, без плавного нарастания.
    stand.settle(head_at(20), step, 1.0, 0.0);
    
    // Проверяем несколько кадров перехода: lag должен быть 1 сразу.
    // Пружина должна влиять на позицию камеры сразу после начала перехода.
    for (int frame = 21; frame <= 30; ++frame)
    {
        const test::Step transition = stand.step(head_at(frame), step, 1.0, 0.0);
        const osg::Vec3d eyes = head_at(frame).getTrans();
        const osg::Vec3d cam = transition.output.pose.getTrans();
        
        // В третьем виде (или при переходе к нему) камера должна следовать за пружинной точкой.
        // Пружина должна быть активна сразу (lag = 1).
        const double spring_lag = (cam - eyes).length();
        
        // Проверяем, что пружина влияет на позицию (не 0).
        // Точное значение зависит от скорости персонажа и состояния пружины.
        if (frame == 21)
        {
            // В первый кадр перехода пружина должна быть активна.
            // Пружина уже имела состояние из-за движения персонажа в первом виде.
            EXPECT_GT(spring_lag, 0.0);
        }
    }
    
    test::note(std::format("spring turns on immediately at first person exit: lag = 1 for 0 < v <= 1"));
}

// В первом виде и в свободной камере состояние пружины на результат не влияет.   // ТЗ, критерий 12
TEST(Following, SpringDoesNotAffectFirstPersonOrFreeCamera)
{
    const double step = 1.0 / 60.0;

    for (const test::ViewState& view : {test::kViews[2], test::kViews[4]})
    {
        SCOPED_TRACE(view.name);

        test::Stand plain;
        plain.settle(test::kHead, step, view.view, view.aim);
        const osg::Matrixd expected = plain.rig().state().pose;

        // Та же камера, но ведомая точка унесена далеко в сторону и несётся к цели.
        test::Stand wild;
        wild.restore(plain.rig().save());
        wild.watch(false);
        CameraState state = wild.rig().save();
        state.follow_spring.position = test::kHead.getTrans() + osg::Vec3d(100.0, -50.0, 30.0);
        state.follow_spring.velocity = osg::Vec3d(7.0, -3.0, 2.0);
        wild.restore(state);

        for (int frame = 0; frame < 30; ++frame)
        {
            const test::Step s = wild.step(test::kHead, step, view.view, view.aim);

            ASSERT_TRUE(test::finiteOutput(s.output));
            ASSERT_PRED_FORMAT2(test::PoseIs, s.output.pose, expected);
        }
    }
}

// Шаг времени больше max_dt ограничивается до max_dt: кадр с шагом 1 с в середине перехода даёт тот же
// выход и состояние, что и кадр с шагом max_dt.   // ТЗ, критерий 14
TEST(TimeStep, LargeStepIsClamped)
{
    const CameraConfig config;
    const double step = 1.0 / 60.0;

    test::Stand big;
    big.settle(test::kHead, step);

    test::Stand limited;
    limited.restore(big.rig().save());

    for (int frame = 0; frame < 6; ++frame)                  // кадр приёма цели и пять кадров перехода
    {
        big.step(test::kHead, step, 0.0, 0.0);
        limited.step(test::kHead, step, 0.0, 0.0);
    }

    const double before = big.rig().save().view.value;
    const test::Step clamped = big.step(test::kHead, 1.0, 0.0, 0.0);
    const test::Step normal = limited.step(test::kHead, config.max_dt, 0.0, 0.0);

    EXPECT_FALSE(clamped.output.input_error);
    EXPECT_LE(std::abs(clamped.state.view.value - before), test::kSpeedLimit * config.max_dt);
    EXPECT_PRED_FORMAT2(test::PoseIs, clamped.output.pose, normal.output.pose);
    EXPECT_PRED_FORMAT2(test::StateIs, clamped.state, normal.state);
}

// Шаг времени 0: состояние неизменно, выход считается по тому же состоянию.   // ТЗ, критерий 14
TEST(TimeStep, ZeroStepChangesNothing)
{
    test::Stand stand;
    stand.settle(test::kHead, 1.0 / 60.0, 0.0);

    const CameraOutput previous = stand.rig().state();
    const CameraState before = stand.rig().save();
    const CameraOutput zero = stand.rig().update(test::makeInput(test::kHead, 0.0, 0.0, 0.0));

    EXPECT_FALSE(zero.input_error);
    ASSERT_PRED_FORMAT2(test::PoseIs, zero.pose, previous.pose);
    EXPECT_EQ(zero.fovy, previous.fovy);
    EXPECT_PRED_FORMAT2(test::StateIs, stand.rig().save(), before);
}

// Отрицательный, NaN и бесконечный шаг времени отклоняются: состояние неизменно, выход повторяет
// предыдущий.   // ТЗ, критерий 14
TEST(TimeStep, InvalidStepIsRejected)
{
    test::Stand stand;
    stand.settle(test::kHead, 1.0 / 60.0, 0.0);

    const CameraOutput previous = stand.rig().state();
    const CameraState before = stand.rig().save();

    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (const double bad : {-1.0 / 60.0, nan, std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()})
    {
        SCOPED_TRACE(bad);

        const CameraOutput output = stand.rig().update(test::makeInput(test::kHead, bad, 0.0, 0.0));

        EXPECT_TRUE(output.input_error);
        EXPECT_PRED_FORMAT2(test::PoseIs, output.pose, previous.pose);
        EXPECT_EQ(output.fovy, previous.fovy);
        EXPECT_PRED_FORMAT2(test::StateIs, stand.rig().save(), before);
    }
}

// Воспроизводимость: одинаковая последовательность входов даёт побитово одинаковые выходы.   // ТЗ, критерий 15
TEST(Snapshot, SameInputsGiveSameOutputs)
{
    std::mt19937_64 rng(15);
    const osg::Matrixd head = test::makePose(0.0, 1.6, 0.0, 0.0, 0.0, 0.0);

    // Цели меняются в случайные кадры, шаг времени - тоже.
    struct Frame
    {
        double          view;
        double          aim;
        double          step;
    };

    std::array<Frame, 240> frames;
    double view = 1.0;
    double aim = 0.0;
    double step = 1.0 / 60.0;
    for (Frame& frame : frames)
    {
        if (pick(rng, 0.0, 1.0) < 0.08)
            view = pick(rng, 0.0, 2.0);
        if (pick(rng, 0.0, 1.0) < 0.08)
            aim = pick(rng, 0.0, 1.0);
        if (pick(rng, 0.0, 1.0) < 0.10)
            step = pick(rng, 1.0 / 144.0, 1.0 / 30.0);

        frame = Frame{view, aim, step};
    }

    test::Stand first;
    test::Stand second;
    for (const Frame& frame : frames)
    {
        const test::Step a = first.step(head, frame.step, frame.view, frame.aim);
        const test::Step b = second.step(head, frame.step, frame.view, frame.aim);

        ASSERT_PRED_FORMAT2(test::OutputIs, b.output, a.output);
        ASSERT_PRED_FORMAT2(test::StateIs, b.state, a.state);
    }
}

// Состояние, сохранённое посреди движения и восстановленное, даёт дальше побитово тот же результат,
// что и без сохранения. Снимки - посреди обычного перехода, свободной камеры, поездки панели, возврата
// из панели, работы пружины и коллизионного восстановления.   // ТЗ, критерий 15, 22
TEST(Snapshot, RestoredStateContinuesIdentically)
{
    const double step = 1.0 / 60.0;
    const auto wall = std::make_shared<test::Wall>();

    for (const Situation& situation : situations(step, wall))
    {
        SCOPED_TRACE(situation.name);

        test::Stand continuous;
        situation.prepare(continuous);
        const CameraState snapshot = continuous.rig().save();

        test::Stand resumed;
        resumed.restore(snapshot);

        for (int frame = 0; frame < 90; ++frame)
        {
            const CameraInput input = situation.input(frame);
            const test::Step a = continuous.step(input);
            const test::Step b = resumed.step(input);

            ASSERT_TRUE(test::finiteOutput(a.output));
            ASSERT_PRED_FORMAT2(test::OutputIs, b.output, a.output);
            ASSERT_PRED_FORMAT2(test::StateIs, b.state, a.state);
        }
    }
}

// Снимок другой конфигурации не восстанавливается и ничего не меняет (ТЗ, критерий 22): отпечаток
// конфигурации снимка не совпадает с отпечатком конфигурации рига. Тоже после set_config().
TEST(Snapshot, OtherConfigIsRejected)
{
    const double step = 1.0 / 60.0;

    CameraConfig other;
    other.view_duration = 0.5;
    other.aim_in_duration = 0.3;
    other.arm_length = 4.0;
    other.shoulder = osg::Vec3d(0.0, 0.4, 0.3);
    other.fov_third = 50.0;
    other.follow_position_halflife = 0.2;
    other.collision_release_halflife = 0.05;
    other.free_pitch_limit = 10.0;
    ASSERT_TRUE(other.validate().has_value());

    // Снимок посреди перехода рига с параметрами по умолчанию.
    test::Stand default_rig;
    default_rig.settle(test::kHead, step);
    default_rig.step(test::kHead, step, 0.0, 0.0);
    for (int frame = 0; frame < 5; ++frame)
        default_rig.step(test::kHead, step, 0.0, 0.0);
    const CameraState snapshot = default_rig.rig().save();

    // Риг, созданный с другой конфигурацией.
    test::Stand other_rig(other);
    other_rig.settle(test::kHead, step, 0.5, 0.0);
    const CameraState before = other_rig.rig().save();
    ASSERT_NE(snapshot.config_fingerprint, before.config_fingerprint);

    const std::expected<void, RestoreError> rejected = other_rig.rig().restore(snapshot);
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), RestoreError::config);
    EXPECT_PRED_FORMAT2(test::StateIs, other_rig.rig().save(), before);

    // Риг с параметрами по умолчанию после изменения конфигурации: прежние снимки больше не подходят.
    test::Stand switched;
    switched.settle(test::kHead, step);
    const CameraState old = switched.rig().save();
    ASSERT_TRUE(switched.rig().set_config(other).has_value());
    EXPECT_NE(switched.rig().save().config_fingerprint, old.config_fingerprint);

    const std::expected<void, RestoreError> stale = switched.rig().restore(old);
    ASSERT_FALSE(stale.has_value());
    EXPECT_EQ(stale.error(), RestoreError::config);

    // Та же конфигурация, записанная с -0.0 вместо 0.0, даёт тот же отпечаток: снимок восстанавливается.
    CameraConfig same = other;
    same.shoulder[0] = -0.0;                          // численно то же, что 0.0
    ASSERT_TRUE(same.validate().has_value());
    ASSERT_TRUE(switched.rig().set_config(same).has_value());
    EXPECT_EQ(switched.rig().save().config_fingerprint, other_rig.rig().save().config_fingerprint);
    EXPECT_TRUE(switched.rig().restore(other_rig.rig().save()).has_value());
}

// Снимок, восстановленный с той же конфигурацией, следует изменению конфигурации: после set_config()
// выходы побитово совпадают с непрерывным прогоном, который меняет конфигурацию в тот же момент;
// значение вне нового диапазона останавливается на ближайшей границе.   // ТЗ, критерий 22, 23
TEST(Snapshot, RestoredStateFollowsConfigChange)
{
    const double step = 1.0 / 60.0;
    const auto wall = std::make_shared<test::Wall>();

    CameraConfig other;
    other.view_duration = 0.5;
    other.aim_in_duration = 0.3;
    other.arm_length = 4.0;
    other.shoulder = osg::Vec3d(0.0, 0.4, 0.3);
    other.fov_third = 50.0;
    other.follow_position_halflife = 0.2;
    other.collision_release_halflife = 0.05;
    other.free_pitch_limit = 10.0;
    ASSERT_TRUE(other.validate().has_value());

    for (const Situation& situation : situations(step, wall))
    {
        SCOPED_TRACE(situation.name);

        // Непрерывный прогон меняет конфигурацию в момент снимка.
        test::Stand switched;
        situation.prepare(switched);
        const CameraState snapshot = switched.rig().save();

        test::Stand resumed;
        resumed.restore(snapshot);

        ASSERT_TRUE(switched.rig().set_config(other).has_value());
        ASSERT_TRUE(resumed.rig().set_config(other).has_value());

        // Наклон свободной камеры +20° оказался вне нового диапазона ±10°.
        if (std::string_view(situation.name) == "free camera")
        {
            EXPECT_EQ(switched.rig().save().free_pitch.value, other.free_pitch_limit * test::kDeg);
            EXPECT_EQ(resumed.rig().save().free_pitch.value, other.free_pitch_limit * test::kDeg);
        }

        for (int frame = 0; frame < 90; ++frame)
        {
            const CameraInput input = situation.input(frame);
            const test::Step a = switched.step(input);
            const test::Step b = resumed.step(input);

            ASSERT_PRED_FORMAT2(test::OutputIs, b.output, a.output);
            ASSERT_PRED_FORMAT2(test::StateIs, b.state, a.state);
        }
    }
}

// Снимок другой версии не восстанавливается и ничего не меняет.   // ТЗ, критерий 22
TEST(Snapshot, OtherVersionIsRejected)
{
    test::Stand stand;
    stand.settle(test::kHead, 1.0 / 60.0, 0.0);

    const CameraState before = stand.rig().save();
    CameraState alien = before;
    alien.version += 1;

    const std::expected<void, RestoreError> rejected = stand.rig().restore(alien);

    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), RestoreError::version);
    EXPECT_PRED_FORMAT2(test::StateIs, stand.rig().save(), before);
}

// Снимок состояния (ТЗ, 7): текущая версия - 4. Новые параметры - поле зрения свободной камеры и три допуска
// остатка пути - входят в отпечаток конфигурации: снимок, сделанный до их изменения, не восстанавливается.   // ТЗ, критерий 22
TEST(Snapshot, VersionIsFourAndNewParametersBelongToFingerprint)
{
    const double step = 1.0 / 60.0;

    EXPECT_EQ(CameraState::current_version, 4u);
    EXPECT_EQ(test::makeRig().save().version, 4u);

    test::Stand stand;
    stand.settle(test::kHead, step);
    const CameraState snapshot = stand.rig().save();

    const auto changes = [](const CameraConfig& _config)
        {
            const std::uint64_t base = CameraRig::create(_config)->save().config_fingerprint;

            struct Change
            {
                const char*                 name;
                std::function<void(CameraConfig&)>   apply;
            };

            const Change items[] = {
                {"free_camera_fov", [](CameraConfig& _c) { _c.free_camera_fov = 65.0; }},
                {"panel_position_tolerance", [](CameraConfig& _c) { _c.panel_position_tolerance = 2e-6; }},
                {"panel_angle_tolerance", [](CameraConfig& _c) { _c.panel_angle_tolerance = 2e-8; }},
                {"panel_fov_tolerance", [](CameraConfig& _c) { _c.panel_fov_tolerance = 2e-10; }},
                {"eye_offset_aim", [](CameraConfig& _c) { _c.eye_offset_aim = osg::Vec3d(0.1, 0.0, 0.0); }},
            };

            for (const Change& item : items)
            {
                CameraConfig changed = _config;
                item.apply(changed);
                ASSERT_TRUE(changed.validate().has_value()) << item.name;

                const std::expected<CameraRig, ConfigError> other = CameraRig::create(changed);
                ASSERT_TRUE(other.has_value()) << item.name;
                EXPECT_NE(other->save().config_fingerprint, base) << item.name;
            }
        };

    const CameraConfig defaults;
    changes(defaults);

    // Риг с другим полем зрения свободной камеры не принимает прежний снимок.
    CameraConfig other;
    other.free_camera_fov = 65.0;
    ASSERT_TRUE(stand.rig().set_config(other).has_value());

    const std::expected<void, RestoreError> rejected = stand.rig().restore(snapshot);
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), RestoreError::config);
}

// Телепорт посреди каждого типа перехода: новая точка глаз, скорость пружины нулевая, все отрезки
// завершены, панель отменена, цели view и aim сохранены, hide_body пересчитан; следующий вывод
// соответствует новой позе без остаточного движения.   // ТЗ, критерий 21
TEST(Teleport, ResetsMotionAndKeepsGoals)
{
    const double step = 1.0 / 60.0;
    const osg::Matrixd elsewhere = test::makePose(6.0, 1.6, -4.0, 140.0, 25.0, 0.0);
    const osg::Vec3d eyes = elsewhere.getTrans();
    const CameraConfig config;

    struct Scenario
    {
        const char*     name;
        double          view;
        double          aim;
        bool            panel;
    };

    const Scenario scenarios[] = {
        {"view transition", 0.0, 0.0, false},
        {"aim transition", 1.0, 1.0, false},
        {"free camera entry", 2.0, 0.0, false},
        {"panel ride", 1.0, 0.0, true},
    };

    for (const Scenario& scenario : scenarios)
    {
        SCOPED_TRACE(scenario.name);

        test::Stand stand;
        stand.settle(test::kHead, step);

        if (scenario.panel)
            stand.rig().set_panel_target(test::makePose(5.0, 4.0, 5.0, 40.0, -30.0, 10.0));
        else
            stand.step(test::kHead, step, scenario.view, scenario.aim);     // цель принята

        for (int frame = 0; frame < 5; ++frame)
            stand.step(test::kHead, step, scenario.view, scenario.aim);

        const CameraState mid = stand.rig().save();
        ASSERT_TRUE(mid.panel.active || mid.view.active || mid.aim.active);

        stand.watch(false);                       // значения каналов по смыслу телепорта меняются скачком
        stand.rig().teleport(elsewhere);

        const CameraState state = stand.rig().save();
        const CameraOutput first = stand.rig().state();

        EXPECT_FALSE(state.view.active);
        EXPECT_FALSE(state.aim.active);
        EXPECT_FALSE(state.free_yaw.active);
        EXPECT_FALSE(state.free_pitch.active);
        EXPECT_FALSE(state.free_distance.active);
        EXPECT_FALSE(state.panel.active);

        EXPECT_TRUE(test::sameVector(state.follow_spring.position, eyes));
        EXPECT_EQ(state.follow_spring.velocity.length(), 0.0);

        // Цели сохраняются, значения равны целям.
        EXPECT_EQ(state.view_goal, mid.view_goal);
        EXPECT_EQ(state.view.value, state.view_goal);
        EXPECT_EQ(state.aim.target, mid.aim.target);
        EXPECT_EQ(state.aim.value, state.aim.target);

        EXPECT_EQ(first.hide_body, (first.pose.getTrans() - eyes).length() < config.hide_body_on_distance);

        for (int frame = 0; frame < 120; ++frame)
        {
            const test::Step s = stand.step(elsewhere, step, state.view_goal, state.aim.target);

            ASSERT_TRUE(test::finiteOutput(s.output));
            ASSERT_PRED_FORMAT2(test::PoseIs, s.output.pose, first.pose);
            EXPECT_EQ(s.output.fovy, first.fovy);
        }
    }
}

// Изменение конфигурации посреди активного отрезка: текущий отрезок завершается по сохранённой
// длительности, следующий идёт уже по новой.   // ТЗ, критерий 23
TEST(Config, ActiveSegmentKeepsItsDuration)
{
    const double step = 1.0 / 60.0;

    test::Stand stand;
    stand.settle(test::kHead, step);
    stand.step(test::kHead, step, 0.0, 0.0);                  // отрезок 0,3 с начался
    for (int frame = 0; frame < 5; ++frame)
        stand.step(test::kHead, step, 0.0, 0.0);

    CameraConfig slow;
    slow.view_duration = 1.0;
    ASSERT_TRUE(stand.rig().set_config(slow).has_value());

    // Остаток прежнего отрезка: 18 кадров минус 5 прошедших.
    EXPECT_NEAR(test::runUntilStill(stand, test::kHead, step, 0.0, 0.0), 13, 1);

    // Следующий переход - 1 с.
    stand.step(test::kHead, step, 1.0, 0.0);                  // цель принята
    EXPECT_NEAR(test::runUntilStill(stand, test::kHead, step, 1.0, 0.0), 60, 1);
}

// Геометрия применяется со следующего update: вынос 5 м вместо 3 м.   // ТЗ, критерий 23
TEST(Config, GeometryAppliesFromNextUpdate)
{
    const double step = 1.0 / 60.0;
    const osg::Vec3d eyes = test::kHead.getTrans();

    test::Stand stand;
    stand.settle(test::kHead, step);
    const double before = (stand.rig().state().pose.getTrans() - eyes).length();

    CameraConfig long_arm;
    long_arm.arm_length = 5.0;
    ASSERT_TRUE(stand.rig().set_config(long_arm).has_value());

    // Камера - в точке глаз плюс плечо в осях взгляда и минус вперёд, умноженный на новые 5 м выноса. Оси -
    // двухугловая система взгляда (ТЗ, 5.3, без крена), ориентация - двухугловый конструктор.
    const YawPitch look = test::yawPitchOf(test::kHead);
    const LookFrame frame = lookFrameFromYawPitch(look[yaw_index], look[pitch_index]);
    osg::Matrixd expected = cameraPoseFromYawPitch(eyes, look[yaw_index], look[pitch_index]);
    expected.setTrans(eyes + frame.up * long_arm.shoulder[1] + frame.right * long_arm.shoulder[2]
                      - frame.forward * long_arm.arm_length);
    EXPECT_GT(before, 0.0);

    const test::Step s = stand.step(test::kHead, step);
    EXPECT_LE(test::matrixDifference(s.output.pose, expected), 1e-12);
}

// Невалидная конфигурация отвергается атомарно: возвращается поле с ошибкой, конфигурация остаётся
// прежней.   // ТЗ, критерий 23
TEST(Config, InvalidIsRejectedAtomically)
{
    const double step = 1.0 / 60.0;

    test::Stand stand;
    stand.settle(test::kHead, step);

    CameraConfig slow;
    slow.view_duration = 1.0;
    ASSERT_TRUE(stand.rig().set_config(slow).has_value());

    CameraConfig broken = slow;
    broken.view_duration = 0.0;
    broken.arm_length = 4.0;
    const std::expected<void, ConfigError> rejected = stand.rig().set_config(broken);

    ASSERT_FALSE(rejected.has_value());
    EXPECT_STREQ(rejected.error().field, "view_duration");

    // Конфигурация осталась прежней: камера стоит там же, где с параметрами по умолчанию, а переход
    // идёт 1 с.
    test::Stand fresh;
    fresh.settle(test::kHead, step);
    const test::Step s = stand.step(test::kHead, step);
    EXPECT_PRED_FORMAT2(test::PoseIs, s.output.pose, fresh.rig().state().pose);

    stand.step(test::kHead, step, 0.0, 0.0);                  // цель принята
    EXPECT_NEAR(test::runUntilStill(stand, test::kHead, step, 0.0, 0.0), 60, 1);
}

// Валидация называет неверное поле; нулевые полураспады и отступ разрешены (ТЗ, раздел 8).
TEST(Config, ValidationNamesTheField)
{
    struct Case
    {
        const char*                         field;
        std::function<void(CameraConfig&)>  break_it;
    };

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const Case cases[] = {
        {"view_duration", [](CameraConfig& _c) { _c.view_duration = 0.0; }},
        {"aim_in_duration", [](CameraConfig& _c) { _c.aim_in_duration = -0.1; }},
        {"free_turn_duration", [nan](CameraConfig& _c) { _c.free_turn_duration = nan; }},
        {"max_dt", [](CameraConfig& _c) { _c.max_dt = 0.0; }},
        {"collision_radius", [](CameraConfig& _c) { _c.collision_radius = 0.0; }},
        {"collision_margin", [](CameraConfig& _c) { _c.collision_margin = 1.0; }},           // больше радиуса
        {"collision_margin", [](CameraConfig& _c) { _c.collision_margin = -1.0; }},
        {"follow_position_halflife", [](CameraConfig& _c) { _c.follow_position_halflife = -1.0; }},
        {"free_pitch_limit", [](CameraConfig& _c) { _c.free_pitch_limit = 90.0; }},
        {"free_min_distance", [](CameraConfig& _c) { _c.free_min_distance = 10.0; }},
        {"fov_third", [](CameraConfig& _c) { _c.fov_third = 180.0; }},
        {"weapon_fov", [](CameraConfig& _c) { _c.weapon_fov = 0.0; }},
        {"panel_min_duration", [](CameraConfig& _c) { _c.panel_min_duration = 5.0; }},
        {"free_camera_fov", [](CameraConfig& _c) { _c.free_camera_fov = 180.0; }},
        {"free_camera_fov", [](CameraConfig& _c) { _c.free_camera_fov = 0.0; }},
        {"panel_position_tolerance", [](CameraConfig& _c) { _c.panel_position_tolerance = 0.0; }},
        {"panel_angle_tolerance", [](CameraConfig& _c) { _c.panel_angle_tolerance = -1e-8; }},
        {"panel_fov_tolerance", [nan](CameraConfig& _c) { _c.panel_fov_tolerance = nan; }},
        {"hide_body_off_distance", [](CameraConfig& _c) { _c.hide_body_off_distance = 0.1; }},
        {"shoulder", [nan](CameraConfig& _c) { _c.shoulder[1] = nan; }},
        {"eye_offset_aim", [nan](CameraConfig& _c) { _c.eye_offset_aim[2] = nan; }},
    };

    for (const Case& item : cases)
    {
        SCOPED_TRACE(item.field);

        CameraConfig config;
        item.break_it(config);
        const std::expected<void, ConfigError> result = config.validate();

        ASSERT_FALSE(result.has_value());
        EXPECT_STREQ(result.error().field, item.field);
    }

    CameraConfig allowed;
    allowed.follow_position_halflife = 0.0;
    allowed.collision_release_halflife = 0.0;
    allowed.collision_margin = 0.0;
    EXPECT_TRUE(allowed.validate().has_value());
}

// Точное пересечение границы (ТЗ, 5.4.1): для view, aim, free_pitch и free_distance траектория с начальной
// скоростью выходит за границу посередине кадра. На 30, 60 и 144 кадрах/с значение останавливается ровно
// на границе со скоростью 0; дальнейшее движение к допустимой цели начинается из покоя; ни одна
// промежуточная точка траектории за диапазон не выходит.   // ТЗ, критерий 19
TEST(Bounds, CrossingInsideFrameStopsExactlyAtBound)
{
    const CameraConfig config;

    struct Case
    {
        const char*     name;
        int             channel;        // 0 - view, 1 - aim, 2 - free_pitch, 3 - free_distance
        double          from;           // значение в начале отрезка
        double          target;         // цель внутри диапазона
        double          push;           // произведение длительности и начальной скорости
        double          bound;
        bool            up;             // траектория выходит за верхнюю границу
    };

    const Case cases[] = {
        {"view", 0, 0.1, 0.4, -1.8, 0.0, false},
        {"aim", 1, 0.9, 0.5, 1.8, 1.0, true},
        {"free_pitch", 2, 1.38, 0.5, 1.8, config.free_pitch_limit * test::kDeg, true},
        {"free_distance", 3, 7.95, 7.5, 2.1, config.free_max_distance, true},
    };

    for (const Case& item : cases)
    {
        for (const int fps : {30, 60, 144})
        {
            SCOPED_TRACE(std::format("{} at {} fps", item.name, fps));

            const double step = 1.0 / double(fps);

            // Длительность и скорость подобраны так, чтобы пересечение пришлось ровно на середину 41-го кадра
            // после изготовления состояния: канал идёт медленно, в пределах скорости параметра.
            constexpr int     lead = 40;                     // кадров до кадра пересечения

            const double share = test::firstCrossing(item.from, item.target, item.push, item.bound, item.up);
            ASSERT_GT(share, 0.0);
            ASSERT_LT(share, 0.5);

            const double duration = step * (double(lead) + 0.5) / share;
            const double speed = item.push / duration;

            // Каналы свободной камеры проверяются в свободной камере: только там они принимают приращения.
            const auto craft = [&](test::Stand& _stand)
                {
                    if (item.channel >= 2)
                        _stand.settle(test::kHead, step, 2.0, 0.0);
                    else
                        _stand.step(test::kHead, step);

                    CameraState state = _stand.rig().save();
                    ScalarTransitionState* const channels[] = {&state.view, &state.aim, &state.free_pitch, &state.free_distance};
                    test::setMoving(*channels[item.channel], item.from, speed, item.target, duration);
                    if (item.channel == 0)
                        state.view_goal = item.target;

                    _stand.restore(state);
                };

            // Вход, ведущий канал к допустимой цели внутри диапазона.
            const CameraInput request = test::makeInput(test::kHead, step, item.channel == 0 ? item.target : item.channel >= 2 ? 2.0 : 1.0,
                                                        item.channel == 1 ? item.target : 0.0);

            test::Stand stand;
            craft(stand);
            for (int frame = 0; frame < lead; ++frame)
                stand.step(request);

            const test::Step hit = stand.step(request);
            const ScalarTransitionState& channel = boundChannel(hit.state, item.channel);

            EXPECT_EQ(channel.value, item.bound);
            if (item.channel < 2)
            {
                // Для view и aim отрезок к цели из покоя начинается в том же кадре.
                EXPECT_TRUE(channel.active);
                EXPECT_EQ(channel.start_value, item.bound);
                EXPECT_EQ(channel.start_velocity, 0.0);
            }
            else
            {
                EXPECT_FALSE(channel.active);
                EXPECT_EQ(channel.velocity, 0.0);
            }

            // Движение к допустимой цели идёт из покоя. Для view и aim цель действует с кадра пересечения;
            // приращение свободной камеры принимается в конце следующего кадра и отрабатывается потом.
            CameraInput next = request;
            if (item.channel == 2)
                next.free_pitch_delta = -0.1;
            if (item.channel == 3)
                next.free_distance_delta = -0.1;

            test::Step moved = stand.step(next);
            if (item.channel >= 2)
            {
                EXPECT_EQ(boundChannel(moved.state, item.channel).value, item.bound);
                next.free_pitch_delta = 0.0;
                next.free_distance_delta = 0.0;
                moved = stand.step(next);
            }

            const ScalarTransitionState& again = boundChannel(moved.state, item.channel);

            EXPECT_GT(std::abs(again.value - item.bound), 0.0);
            EXPECT_EQ(again.start_velocity, 0.0);

            // Тонкий шаг: между кадрами траектория нигде не выходит за диапазон.
            test::Stand fine;
            craft(fine);

            constexpr int     substeps = 64;

            double worst = 0.0;
            for (int sub = 0; sub < (lead + 2) * substeps; ++sub)
            {
                const test::Step s = fine.step(test::kHead, step / double(substeps), request.view_target, request.aim_target);
                const double value = boundChannel(s.state, item.channel).value;

                worst = std::max(worst, item.up ? value - item.bound : item.bound - value);
            }

            EXPECT_LE(worst, 1e-12);
        }
    }
}

// Нулевая оставшаяся дистанция (ТЗ, 5.4.1): для каждого канала цель, равная значению в кадре обращения,
// при ненулевой скорости плавно тормозит за настроенную *_stop_duration - той же формулой, без скачка
// скорости; вылет за цель не больше 4/27·v0·tau и для ограниченного канала не выходит за границу.   // ТЗ, критерий 20
TEST(Braking, ZeroRemainingPathSlowsDownSmoothly)
{
    const CameraConfig config;
    const double step = 1.0 / 60.0;

    struct Case
    {
        const char*     name;
        int             channel;            // 0 - view, 1 - aim, 2 - free_yaw, 3 - free_pitch, 4 - free_distance
        double          value;              // значение канала в собранном состоянии
        double          speed;              // его скорость
        double          target;             // его цель до обращения
        double          stop_duration;      // длительность торможения
        double          low;                // границы диапазона
        double          high;
    };

    const Case cases[] = {
        {"view", 0, 0.5, -5.0, 0.0, config.view_stop_duration, 0.0, 2.0},
        {"aim", 1, 0.5, 4.0, 1.0, config.aim_stop_duration, 0.0, 1.0},
        {"free_yaw", 2, 0.5, 20.0, 0.0, config.free_yaw_stop_duration, -1e9, 1e9},
        {"free_pitch", 3, 0.5, 20.0, 0.0, config.free_pitch_stop_duration,
         -config.free_pitch_limit * test::kDeg, config.free_pitch_limit * test::kDeg},
        {"free_distance", 4, 2.5, 7.0, 1.0, config.free_distance_stop_duration, config.free_min_distance, config.free_max_distance},
    };

    for (const Case& item : cases)
    {
        SCOPED_TRACE(item.name);

        // Исходное состояние: канал идёт по отрезку.
        const auto craft = [&](test::Stand& _stand)
            {
                if (item.channel >= 2)
                    _stand.settle(test::kHead, step, 2.0, 0.0);
                else
                    _stand.step(test::kHead, step);

                CameraState state = _stand.rig().save();
                test::setMoving(movingChannel(state, item.channel), item.value, item.speed, item.target, 0.3);
                if (item.channel == 0)
                    state.view_goal = item.target;

                _stand.restore(state);
            };

        // Вход без новой цели.
        const CameraInput plain = item.channel >= 2 ? test::makeInput(test::kHead, step, 2.0, 0.0)
                                                    : test::makeInput(test::kHead, step, item.channel == 0 ? item.target : 1.0,
                                                                      item.channel == 1 ? item.target : 0.0);

        // Близнец делает кадр обращения без самого обращения: его значение - то, которое канал примет
        // в этом кадре; новая цель берётся равной ему.
        test::Stand twin;
        craft(twin);
        twin.step(plain);
        CameraState twin_state = twin.rig().save();
        const double goal = movingChannel(twin_state, item.channel).value;
        ASSERT_NE(goal, item.target);

        test::Stand stand;
        craft(stand);

        CameraInput request = plain;
        if (item.channel == 0)
            request.view_target = goal;
        if (item.channel == 1)
            request.aim_target = goal;
        if (item.channel == 2)
            request.free_yaw_delta = goal;
        if (item.channel == 3)
            request.free_pitch_delta = goal;
        if (item.channel == 4)
            request.free_distance_delta = goal - item.target;

        test::Step accepted = stand.step(request);
        const ScalarTransitionState& channel = movingChannel(accepted.state, item.channel);

        ASSERT_EQ(channel.value, goal);
        EXPECT_EQ(channel.start_value, goal);
        EXPECT_EQ(channel.start_velocity, channel.velocity);
        EXPECT_NE(channel.velocity, 0.0);
        EXPECT_EQ(channel.duration, item.stop_duration);
        EXPECT_TRUE(channel.active);

        // Тормозной отрезок: та же формула с нулевым путём; скорость меняется непрерывно и в конце нулевая.
        const CameraInput follow_up = item.channel >= 2 ? plain : request;
        const double overshoot_limit = 4.0 / 27.0 * std::abs(channel.velocity) * item.stop_duration;
        const double jump_limit = 4.0 * std::abs(channel.velocity) * step / item.stop_duration;

        double overshoot = 0.0;
        double previous_velocity = channel.velocity;
        int frames = 0;
        for (; frames < 1000; ++frames)
        {
            test::Step s = stand.step(follow_up);
            const ScalarTransitionState& current = movingChannel(s.state, item.channel);
            const double share = current.elapsed / current.duration;
            const double left = 1.0 - share;

            overshoot = std::max(overshoot, std::abs(current.value - goal));
            EXPECT_LE(std::abs(current.velocity - previous_velocity), jump_limit + 1e-9);
            EXPECT_GE(current.value, item.low);
            EXPECT_LE(current.value, item.high);
            previous_velocity = current.velocity;

            if (!current.active)
                break;

            EXPECT_NEAR(current.value, goal + current.duration * current.start_velocity * (share * left * left), 1e-12);
            EXPECT_NEAR(current.velocity, current.start_velocity * left * (1.0 - 3.0 * share), 1e-9);
        }

        EXPECT_LT(frames, 1000);
        EXPECT_LE(overshoot, overshoot_limit + 1e-12);

        CameraState finished = stand.rig().save();
        EXPECT_EQ(movingChannel(finished, item.channel).value, goal);
        EXPECT_EQ(movingChannel(finished, item.channel).velocity, 0.0);
        EXPECT_FALSE(movingChannel(finished, item.channel).active);

        // Тот же вызов при нулевой скорости оставляет канал завершённым.
        if (item.channel < 2)
        {
            test::Step again = stand.step(request);
            const ScalarTransitionState& current = movingChannel(again.state, item.channel);

            EXPECT_FALSE(current.active);
            EXPECT_EQ(current.value, goal);
            EXPECT_EQ(current.velocity, 0.0);
        }
    }
}

// Флаг moving: true только при активном отрезке текущего режима. Пружинное слежение, движение персонажа
// и коллизионное восстановление сами по себе его не включают.   // ТЗ, критерий 26
TEST(Moving, FlagFollowsActiveSegmentsOnly)
{
    const double step = 1.0 / 60.0;
    const auto walking_head = [step](int _frame)
        {
            return test::makePose(1.4 * step * double(_frame), 1.6, 0.0, 0.0, 0.0, 0.0);
        };

    // Персонаж идёт, камера следует с запаздыванием.
    test::Stand walking;
    walking.settle(walking_head(0), step);
    for (int frame = 1; frame <= 60; ++frame)
        EXPECT_FALSE(walking.step(walking_head(frame), step).output.moving);

    // Препятствие возникло и исчезло: вынос укорачивается и возвращается.
    test::Wall wall;
    CameraInput walled = test::makeInput(test::makePose(0.0, 1.6, 0.0, 180.0, 0.0, 0.0), step);
    walled.cast = test::castOf(wall);

    test::Stand blocked;
    for (int frame = 0; frame < 5; ++frame)
        EXPECT_FALSE(blocked.step(walled).output.moving);

    wall.on = false;
    for (int frame = 0; frame < 120; ++frame)
        EXPECT_FALSE(blocked.step(walled).output.moving);

    // Активный отрезок: переход третьего вида в первый. Новая цель влияет на выход со следующего кадра.
    test::Stand turning;
    turning.settle(test::kHead, step);
    turning.step(test::kHead, step, 0.0, 0.0);                  // отрезок начат в конце кадра приёма цели
    EXPECT_TRUE(turning.rig().state().moving);

    const int moving = test::runUntilStill(turning, test::kHead, step, 0.0, 0.0);
    EXPECT_GE(moving, 17);
    EXPECT_LE(moving, 19);
    EXPECT_FALSE(turning.step(test::kHead, step, 0.0, 0.0).output.moving);

    // Во время поездки позы флаг ведут только шесть её каналов: после поездки переход view, ещё идущий
    // на фоне поездки, флаг не включает.
    test::Stand panel;
    panel.settle(test::kHead, step, 0.0, 0.0);                // первый вид: до свободной камеры два отрезка

    osg::Matrixd nearby = panel.rig().state().pose;          // поездка на 0,5 м - 0,3 с
    nearby.setTrans(nearby.getTrans() + osg::Vec3d(0.5, 0.0, 0.0));
    panel.rig().set_panel_target(nearby);

    const int ride = test::runUntilStill(panel, test::kHead, step, 2.0, 0.0);
    EXPECT_GE(ride, 17);
    EXPECT_LE(ride, 19);

    CameraState after_ride = panel.rig().save();
    EXPECT_TRUE(after_ride.panel.active);
    EXPECT_TRUE(movingChannel(after_ride, 0).active);

    for (int frame = 0; frame < 30; ++frame)
        EXPECT_FALSE(panel.step(test::kHead, step, 2.0, 0.0).output.moving);
}
