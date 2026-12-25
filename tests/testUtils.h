#pragma once

// Общие помощники тестов: стенд рига камеры и сравнение поз, состояний и выходов.

#include "CameraRig.h"
#include "ScalarTransition.h"
#include <osg/mathCompat.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <format>
#include <numbers>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <osg/Matrixd>
#include <osg/Vec3d>

// Тесты проверяют модуль по его именам без префикса character::.
using namespace character;

namespace test
{
    constexpr double    kPi = std::numbers::pi;
    constexpr double    kDeg = kPi / 180.0;           // радиан в одном градусе
    constexpr double    kRad = 180.0 / kPi;           // градусов в одном радиане

    // Для параметров по умолчанию: наименьшая длительность view и aim (ТЗ, 5.4) и предел скорости
    // параметра из раздела 6 - 1,93/D_min.
    constexpr double    kMinDuration = 0.18;
    constexpr double    kSpeedLimit = 1.93 / kMinDuration;

    // Каналы поездки позы: x, y, z, yaw, pitch, tan(fov/2). Канала крена нет (ТЗ, 5.7, 5.10).
    enum Channel
    {
        channel_x,
        channel_y,
        channel_z,
        channel_yaw,
        channel_pitch,
        channel_tan
    };

    // Поза по положению (м) и углам Эйлера (градусы) - запись проекта: osg::Matrixd().make_pose(...).
    inline osg::Matrixd makePose(double _x, double _y, double _z, double _yaw, double _pitch, double _roll)
    {
        return osg::matrixFromEuler(_x, _y, _z, _yaw, _pitch, _roll);
    }

    // Углы Эйлера позы, градусы: обычное разложение и непрерывное относительно _previous.
    inline osg::Vec3d anglesOf(const osg::Matrixd& _pose)
    {
        return osg::eulerFromMatrix(_pose);
    }

    inline osg::Vec3d anglesOf(osg::Matrixd _pose, const osg::Vec3d& _previous)
    {
        return osg::eulerDegFromMatrixPrev(_pose,_previous);
    }

    // Углы камеры позы: только Yaw и Pitch читаются из строки «вперёд» (ТЗ, 5.7); крен позы отбрасывается.
    inline YawPitch yawPitchOf(const osg::Matrixd& _pose, double _previous_yaw = 0.0)
    {
        return yawPitchFromLook(_pose, _previous_yaw);
    }

    // Та же поза без крена: положение прежнее, ориентация построена двухугловым конструктором из её Yaw/Pitch.
    // Так риг видит целевую позу поездки и так же строит ориентацию во всех режимах.
    inline osg::Matrixd levelPose(const osg::Matrixd& _pose, double _previous_yaw = 0.0)
    {
        const YawPitch look = yawPitchFromLook(_pose, _previous_yaw);
        return cameraPoseFromYawPitch(_pose.getTrans(), look[yaw_index], look[pitch_index]);
    }

    // Голова стоящего персонажа: точка глаз на высоте 1,6 м, взгляд вправо и вниз, чтобы оси камеры
    // не совпадали с осями мира.
    inline const osg::Matrixd kHead = makePose(0.0, 1.6, 0.0, 20.0, -10.0, 0.0);

    // Голова с горизонтальным взглядом вдоль +X: для проверок, у которых контрольные значения ТЗ
    // посчитаны именно для такого взгляда.
    inline const osg::Matrixd kLevelHead = makePose(0.0, 1.6, 0.0, 0.0, 0.0, 0.0);

    // Состояние камеры: вид и прицел.
    struct ViewState
    {
        double          view;
        double          aim;
        const char*     name;
    };

    // Пять состояний ТЗ: третий вид, третий вид с прицелом, первый вид, первый вид с прицелом,
    // свободная камера.
    inline constexpr ViewState kViews[] =
    {
        {1.0, 0.0, "third"},
        {1.0, 1.0, "third with aim"},
        {0.0, 0.0, "first"},
        {0.0, 1.0, "first with aim"},
        {2.0, 0.0, "free"},
    };

    // Кривая пути отрезка из покоя (ТЗ, раздел 6).
    constexpr double curve(double _s)
    {
        return _s * _s * (3.0 - 2.0 * _s);
    }

    // Вход кадра: поза головы, шаг времени, цели view и aim.
    inline CameraInput makeInput(const osg::Matrixd& _eyes, double _dt, double _view = 1.0, double _aim = 0.0)
    {
        CameraInput input;
        input.eyes = _eyes;
        input.dt = _dt;
        input.view_target = _view;
        input.aim_target = _aim;

        return input;
    }

    // Риг с конфигурацией. Неверная конфигурация - провал теста; возвращается риг по умолчанию.
    inline CameraRig makeRig(const CameraConfig& _config = CameraConfig{})
    {
        std::expected<CameraRig, ConfigError> created = CameraRig::create(_config);
        if (created.has_value())
            return std::move(*created);

        ADD_FAILURE() << "configuration rejected: " << created.error().field << " " << created.error().reason;

        return std::move(CameraRig::create(CameraConfig{})).value();
    }

    // Наибольшая разница элементов матриц.
    inline double matrixDifference(const osg::Matrixd& _a, const osg::Matrixd& _b)
    {
        double worst = 0.0;
        for (int row = 0; row < 4; ++row)
        {
            for (int column = 0; column < 4; ++column)
                worst = std::max(worst, std::abs(_a(row, column) - _b(row, column)));
        }

        return worst;
    }

    // Наибольшая разница блоков поворота: первых трёх строк и столбцов.
    inline double rotationDifference(const osg::Matrixd& _a, const osg::Matrixd& _b)
    {
        double worst = 0.0;
        for (int row = 0; row < 3; ++row)
        {
            for (int column = 0; column < 3; ++column)
                worst = std::max(worst, std::abs(_a(row, column) - _b(row, column)));
        }

        return worst;
    }

    // Побитое равенство матриц.
    inline bool sameMatrix(const osg::Matrixd& _a, const osg::Matrixd& _b)
    {
        return std::memcmp(_a.ptr(), _b.ptr(), 16 * sizeof(double)) == 0;
    }

    inline bool sameVector(const osg::Vec3d& _a, const osg::Vec3d& _b)
    {
        return _a[0] == _b[0] && _a[1] == _b[1] && _a[2] == _b[2];
    }

    // Ни в одном элементе выхода нет NaN или Inf.
    inline bool finiteOutput(const CameraOutput& _output)
    {
        for (int row = 0; row < 4; ++row)
        {
            for (int column = 0; column < 4; ++column)
            {
                if (!std::isfinite(_output.pose(row, column)))
                    return false;
            }
        }

        return std::isfinite(_output.fovy) && std::isfinite(_output.sensitivity) && std::isfinite(_output.weapon_fov);
    }

    inline bool sameChannel(const ScalarTransitionState& _a, const ScalarTransitionState& _b)
    {
        return _a.value == _b.value && _a.velocity == _b.velocity && _a.target == _b.target
            && _a.start_value == _b.start_value && _a.start_velocity == _b.start_velocity
            && _a.duration == _b.duration && _a.elapsed == _b.elapsed && _a.active == _b.active;
    }

    // Имя первого поля, которым состояния различаются; nullptr, если равны все поля.
    inline const char* stateDifference(const CameraState& _a, const CameraState& _b)
    {
        if (_a.version != _b.version) return "version";
        if (_a.config_fingerprint != _b.config_fingerprint) return "config_fingerprint";
        if (!sameChannel(_a.view, _b.view)) return "view";
        if (!sameChannel(_a.aim, _b.aim)) return "aim";
        if (!sameChannel(_a.free_yaw, _b.free_yaw)) return "free_yaw";
        if (!sameChannel(_a.free_pitch, _b.free_pitch)) return "free_pitch";
        if (!sameChannel(_a.free_distance, _b.free_distance)) return "free_distance";
        if (_a.view_goal != _b.view_goal) return "view_goal";
        if (_a.arc_stretch != _b.arc_stretch) return "arc_stretch";
        if (_a.arc_decided != _b.arc_decided) return "arc_decided";
        if (_a.arc_enabled != _b.arc_enabled) return "arc_enabled";
        if (_a.arc_side != _b.arc_side) return "arc_side";
        if (!sameVector(_a.follow_spring.position, _b.follow_spring.position)) return "follow_spring.position";
        if (!sameVector(_a.follow_spring.velocity, _b.follow_spring.velocity)) return "follow_spring.velocity";
        if (!sameVector(_a.follow_spring.last_target, _b.follow_spring.last_target)) return "follow_spring.last_target";
        if (_a.spring_started != _b.spring_started) return "spring_started";
        if (_a.collision_limit != _b.collision_limit) return "collision_limit";
        if (_a.collision_target != _b.collision_target) return "collision_target";
        if (_a.hide_body != _b.hide_body) return "hide_body";
        if (_a.previous_pose_yaw_pitch != _b.previous_pose_yaw_pitch) return "previous_pose_yaw_pitch";
        if (!sameMatrix(_a.last_eyes, _b.last_eyes)) return "last_eyes";
        if (!sameMatrix(_a.last_pose, _b.last_pose)) return "last_pose";
        if (_a.last_yaw_pitch != _b.last_yaw_pitch) return "last_yaw_pitch";
        if (_a.last_tan_half_fov != _b.last_tan_half_fov) return "last_tan_half_fov";
        if (_a.has_last != _b.has_last) return "has_last";
        if (!sameMatrix(_a.earlier_pose, _b.earlier_pose)) return "earlier_pose";
        if (_a.earlier_yaw_pitch != _b.earlier_yaw_pitch) return "earlier_yaw_pitch";
        if (_a.earlier_tan_half_fov != _b.earlier_tan_half_fov) return "earlier_tan_half_fov";
        if (_a.has_earlier != _b.has_earlier) return "has_earlier";
        if (_a.last_step != _b.last_step) return "last_step";

        const PanelTransitionState& p = _a.panel;
        const PanelTransitionState& q = _b.panel;
        if (!sameMatrix(p.target_pose, q.target_pose)) return "panel.target_pose";
        if (p.segment_duration != q.segment_duration) return "panel.segment_duration";
        if (p.active != q.active) return "panel.active";
        if (p.returning_to_character != q.returning_to_character) return "panel.returning_to_character";

        for (std::size_t i = 0; i < p.channels.size(); ++i)
        {
            if (!sameChannel(p.channels[i], q.channels[i])) return "panel.channels";
            if (p.previous_targets[i] != q.previous_targets[i]) return "panel.previous_targets";
            if (p.target_velocity[i] != q.target_velocity[i]) return "panel.target_velocity";
        }

        if (_a.free_camera.active != _b.free_camera.active) return "free_camera.active";
        if (!sameVector(_a.free_camera.position, _b.free_camera.position)) return "free_camera.position";
        if (_a.free_camera.yaw != _b.free_camera.yaw) return "free_camera.yaw";
        if (_a.free_camera.pitch != _b.free_camera.pitch) return "free_camera.pitch";
        if (_a.free_camera.fovy != _b.free_camera.fovy) return "free_camera.fovy";

        return nullptr;
    }

    // Имя поля выхода, которым выходы различаются; nullptr, если равны все поля.
    inline const char* outputDifference(const CameraOutput& _a, const CameraOutput& _b)
    {
        if (!sameMatrix(_a.pose, _b.pose)) return "pose";
        if (_a.fovy != _b.fovy) return "fovy";
        if (_a.sensitivity != _b.sensitivity) return "sensitivity";
        if (_a.weapon_fov != _b.weapon_fov) return "weapon_fov";
        if (_a.hide_body != _b.hide_body) return "hide_body";
        if (_a.collision_error != _b.collision_error) return "collision_error";
        if (_a.input_error != _b.input_error) return "input_error";
        if (_a.moving != _b.moving) return "moving";

        return nullptr;
    }

    // Для EXPECT_PRED_FORMAT2(test::PoseIs, actual, expected): позы побитово равны.
    inline testing::AssertionResult PoseIs(const char* _actual_expr, const char* _expected_expr,
                                           const osg::Matrixd& _actual, const osg::Matrixd& _expected)
    {
        if (sameMatrix(_actual, _expected))
            return testing::AssertionSuccess();

        return testing::AssertionFailure()
               << _actual_expr << " differs from " << _expected_expr << ": the largest element difference is "
               << matrixDifference(_actual, _expected) << ", bitwise equality expected";
    }

    // Для EXPECT_PRED_FORMAT3(test::VecNear, actual, expected, tolerance): вектор не дальше tolerance
    // от ожидаемого.
    inline testing::AssertionResult VecNear(const char* _actual_expr, const char* _expected_expr,
                                            const char* _tolerance_expr,
                                            const osg::Vec3d& _actual, const osg::Vec3d& _expected,
                                            double _tolerance)
    {
        const double distance = (_actual - _expected).length();
        if (distance <= _tolerance)
            return testing::AssertionSuccess();

        return testing::AssertionFailure()
               << _actual_expr << " = (" << _actual[0] << ", " << _actual[1] << ", " << _actual[2]
               << ") is " << distance << " away from " << _expected_expr << " = ("
               << _expected[0] << ", " << _expected[1] << ", " << _expected[2]
               << "), tolerance " << _tolerance_expr << " = " << _tolerance;
    }

    // Для EXPECT_PRED_FORMAT2(test::StateIs, actual, expected): состояния равны по всем полям.
    inline testing::AssertionResult StateIs(const char* _actual_expr, const char* _expected_expr,
                                            const CameraState& _actual, const CameraState& _expected)
    {
        const char* field = stateDifference(_actual, _expected);
        if (field == nullptr)
            return testing::AssertionSuccess();

        return testing::AssertionFailure() << _actual_expr << " differs from " << _expected_expr << " in " << field;
    }

    // Для EXPECT_PRED_FORMAT2(test::OutputIs, actual, expected): выходы равны по всем полям.
    inline testing::AssertionResult OutputIs(const char* _actual_expr, const char* _expected_expr,
                                             const CameraOutput& _actual, const CameraOutput& _expected)
    {
        const char* field = outputDifference(_actual, _expected);
        if (field == nullptr)
            return testing::AssertionSuccess();

        if (std::string_view(field) == "pose")
            return testing::AssertionFailure() << _actual_expr << " differs from " << _expected_expr
                                               << " in pose: the largest element difference is "
                                               << matrixDifference(_actual.pose, _expected.pose);

        return testing::AssertionFailure() << _actual_expr << " differs from " << _expected_expr << " in " << field;
    }

    // Один кадр стенда: выход рига и его состояние после шага.
    struct Step
    {
        CameraOutput    output;
        CameraState     state;
    };

    // Результат прогона: последний кадр и счётчики.
    struct Run
    {
        Step            last;
        int             frames = 0;         // всего кадров
        int             moving = 0;          // кадров с активным переходом
    };

    // Риг на стенде. В каждом кадре проверяется непрерывность view и aim (ТЗ, критерий 3): изменение
    // за кадр не превышает предел скорости параметра. Проверка снимается там, где значение меняется
    // скачком по смыслу операции, - у телепорта.
    class Stand
    {
    public:
        explicit Stand(const CameraConfig& _config = CameraConfig{})
            : rig_(makeRig(_config))
        {
        }

        CameraRig&          rig()
        {
            return rig_;
        }

        const CameraRig&    rig() const
        {
            return rig_;
        }

        // Один кадр стенда.
        Step                step(const CameraInput& _input);
        Step                step(const osg::Matrixd& _eyes, double _dt, double _view = 1.0, double _aim = 0.0);

        // Ведёт риг к целям, пока идёт переход, и ещё несколько спокойных кадров после него.
        Run                 settle(const osg::Matrixd& _eyes, double _dt, double _view = 1.0, double _aim = 0.0,
                                   int _rest = 4);

        // Восстанавливает снимок: значение могло измениться скачком, непрерывность проверяется заново.
        void                restore(const CameraState& _state);

        // Снимает или возвращает проверку непрерывности.
        void                watch(bool _on)
        {
            watch_ = _on;
        }

        // Наибольшая скорость параметра по всем стендам и число проверенных кадров.
        static double       worstViewRate()
        {
            return worst_view_rate_;
        }

        static double       worstAimRate()
        {
            return worst_aim_rate_;
        }

        static std::int64_t watchedFrames()
        {
            return watched_frames_;
        }

    private:

        CameraRig       rig_;
        bool            watch_ = true;
        bool            started_ = false;   // в предыдущем кадре значения уже запоминались
        double          previous_view_ = 0.0;
        double          previous_aim_ = 0.0;

        static inline double      worst_view_rate_ = 0.0;
        static inline double      worst_aim_rate_ = 0.0;
        static inline std::int64_t watched_frames_ = 0;
    };

    inline Step Stand::step(const CameraInput& _input)
    {
        Step result;
        result.output = rig_.update(_input);
        result.state = rig_.save();

        if (watch_)
        {
            if (started_ && _input.dt > 0.0)
            {
                const double dt = std::min(_input.dt, CameraConfig{}.max_dt);
                const double view_rate = std::abs(result.state.view.value - previous_view_) / dt;
                const double aim_rate = std::abs(result.state.aim.value - previous_aim_) / dt;

                worst_view_rate_ = std::max(worst_view_rate_, view_rate);
                worst_aim_rate_ = std::max(worst_aim_rate_, aim_rate);
                ++watched_frames_;

                EXPECT_LE(view_rate, kSpeedLimit + 1e-6) << "view units per second";
                EXPECT_LE(aim_rate, kSpeedLimit + 1e-6) << "aim units per second";
            }

            started_ = true;
            previous_view_ = result.state.view.value;
            previous_aim_ = result.state.aim.value;
        }

        return result;
    }

    inline Step Stand::step(const osg::Matrixd& _eyes, double _dt, double _view, double _aim)
    {
        return step(makeInput(_eyes, _dt, _view, _aim));
    }

    inline Run Stand::settle(const osg::Matrixd& _eyes, double _dt, double _view, double _aim, int _rest)
    {
        Run run;
        int quiet = 0;

        // Цель принимается в первом кадре, переход начинается со следующего.
        for (; run.frames < 1000000 && quiet <= _rest; ++run.frames)
        {
            run.last = step(_eyes, _dt, _view, _aim);
            quiet = run.last.output.moving ? 0 : quiet + 1;
            run.moving += run.last.output.moving ? 1 : 0;
        }

        return run;
    }

    inline void Stand::restore(const CameraState& _state)
    {
        EXPECT_TRUE(rig_.restore(_state).has_value());
        started_ = false;
    }

    // Кадры до конца текущего перехода: риг получает один и тот же вход. Переход должен уже идти -
    // иначе первый же кадр считается спокойным.
    inline int runUntilStill(Stand& _stand, const CameraInput& _input, int _limit = 4000)
    {
        int moving = 0;
        for (int frame = 0; frame < _limit; ++frame)
        {
            if (!_stand.step(_input).output.moving)
                return moving;

            ++moving;
        }

        return moving;
    }

    inline int runUntilStill(Stand& _stand, const osg::Matrixd& _eyes, double _dt, double _view = 1.0, double _aim = 0.0,
                             int _limit = 4000)
    {
        return runUntilStill(_stand, makeInput(_eyes, _dt, _view, _aim), _limit);
    }

    // Канал, который идёт из значения _value со скоростью _speed к цели _target по отрезку длительности _duration.
    inline void setMoving(ScalarTransitionState& _channel, double _value, double _speed, double _target, double _duration)
    {
        _channel.value = _value;
        _channel.velocity = _speed;
        _channel.target = _target;
        _channel.start_value = _value;
        _channel.start_velocity = _speed;
        _channel.duration = _duration;
        _channel.elapsed = 0.0;
        _channel.active = true;
    }

    // Значение на отрезке в доле пути _s; _push - произведение длительности и начальной скорости.
    inline double segmentValue(double _from, double _target, double _push, double _s)
    {
        return _from + (_target - _from) * curve(_s) + _push * (_s * (1.0 - _s) * (1.0 - _s));
    }

    // Доля пути, где траектория, выходящая изнутри диапазона, впервые достигает границы _bound: _up -
    // верхней, иначе нижней. Траектория должна сначала идти к границе. Момент ищется сеткой и бисекцией
    // независимо от решателя.
    inline double firstCrossing(double _from, double _target, double _push, double _bound, bool _up)
    {
        const auto beyond = [&](double _s)
            {
                const double value = segmentValue(_from, _target, _push, _s);
                return _up ? value >= _bound : value <= _bound;
            };

        constexpr int     steps = 100000;

        double low = 0.0;
        double high = 1.0 / double(steps);
        while (high <= 1.0 && !beyond(high))
        {
            low = high;
            high += 1.0 / double(steps);
        }

        for (int iteration = 0; iteration < 100; ++iteration)
        {
            const double middle = 0.5 * (low + high);
            if (beyond(middle))
                high = middle;
            else
                low = middle;
        }

        return 0.5 * (low + high);
    }

    // Стена: вертикальная плоскость x = wall. Сфера радиуса _radius касается её, когда её центр доходит
    // до x = wall - _radius. Персонаж стоит к стене лицом или спиной, поэтому луч к камере идёт вдоль x.
    struct Wall
    {
        double          x = 1.0;            // положение плоскости, м
        bool            on = true;

        double cast(const osg::Vec3d& _from, const osg::Vec3d& _to, double _radius) const
        {
            const double length = (_to - _from).length();
            if (!on || _to[0] <= _from[0])
                return length;                  // стены нет или камера от неё удаляется

            const double touch = x - _radius;
            if (_from[0] >= touch)
                return 0.0;                     // сфера в точке глаз уже пересекает стену

            return (touch - _from[0]) / (_to[0] - _from[0]) * length;
        }
    };

    // Проверка препятствий по стене.
    inline CollisionCast castOf(Wall& _wall)
    {
        return [&_wall](const osg::Vec3d& _from, const osg::Vec3d& _to, double _radius)
            {
                return _wall.cast(_from, _to, _radius);
            };
    }

    // Измеренные величины: gtest перехватывает вывод тестов, поэтому они печатаются в main после прогона.
    inline std::vector<std::string>& notes()
    {
        static std::vector<std::string> value;
        return value;
    }

    inline void note(const std::string& _line)
    {
        notes().push_back(_line);
    }
}
