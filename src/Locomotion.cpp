#include "StdAfx.h"
#include "character/Locomotion.h"


namespace character
{
    namespace
    {

    constexpr double      two_pi = 2.0 * std::numbers::pi;

    // Крупный шаг времени делится на части не длиннее этой: скорость и азимут меняются в пределах
    // части линейно, а перемещение берётся через середину части.
    constexpr double      max_step = 1.0 / 60.0;      // с

    osg::Vec3d   polar(double _speed, double _azimuth)
    {
        return {_speed * std::cos(_azimuth), 0.0, _speed * std::sin(_azimuth)};
    }

    }

    double  gait_speed(Gait _gait, const LocomotionConfig& _config)
    {
        switch (_gait)
        {
        case Gait::slow:    return _config.slow_speed;
        case Gait::run:     return _config.run_speed;
        case Gait::sprint:  return _config.sprint_speed;
        default:            return _config.walk_speed;
        }
    }

    double  transition_time(EUnitMovementStatus _action, const LocomotionConfig& _config)
    {
        switch (_action)
        {
        case EUnitMovementStatus::move_crouch: return _config.crouch_transition;
        case EUnitMovementStatus::move_prone:  return _config.prone_transition;
        default:             return _config.stand_transition;
        }
    }

    Gait  clamped_gait(Gait _gait, EUnitMovementStatus _action)
    {
        switch (_action)
        {
        case EUnitMovementStatus::move_prone:
            return Gait::slow;
        case EUnitMovementStatus::move_crouch:
            return _gait == Gait::run || _gait == Gait::sprint ? Gait::walk : _gait;
        default:
            return _gait;
        }
    }

    Locomotion::Locomotion(const LocomotionConfig& _config)
        : config_(_config)
    {
    }

    osg::Vec3d  LocomotionState::velocity() const
    {
        return polar(speed, azimuth);
    }

    LocomotionState  Locomotion::plan(const LocomotionState& _from, double _dt, const osg::Vec3d& _direction
                                     , double _speed) const
    {
        LocomotionState to = _from;

        if (!(_dt > 0.0))
            return to;

        // Взяты только горизонтальные составляющие: движение идёт по полу.
        const double length = std::hypot(_direction.x, _direction.z);
        const bool moving = length > 0.0;

        // Длина не важна: по диагонали скорость та же, что и прямо.
        const double course = moving ? std::atan2(_direction.z / length, _direction.x / length) : _from.azimuth;
        const double delta = std::remainder(course - _from.azimuth, two_pi);

        // Радиус: к желаемой скорости, если идти, иначе к нулю. Поворот шире wide_turn_angle сперва
        // гасит скорость - разворот тогда происходит на месте, на нуле.
        const bool wide = moving && _from.speed > 0.0 && std::abs(delta) > config_.wide_turn_angle;
        const bool snap = moving && !wide && _from.speed < config_.snap_speed;
        const double target = !moving || wide ? 0.0 : _speed;
        const double rate = target > _from.speed ? config_.acceleration : config_.deceleration;
        to.speed = target > _from.speed
                   ? std::min(target, _from.speed + rate * _dt)
                   : std::max(target, _from.speed - rate * _dt);

        // Угол: ниже snap_speed азимут меняется сразу; иначе поворот по кратчайшей дуге,
        // ограниченный turn_rate и поперечным ускорением turn_acceleration / speed.
        if (snap)
            to.azimuth = course;
        else if (moving && !wide)
        {
            const double omega = std::min(config_.turn_rate, config_.turn_acceleration / std::max(_from.speed, 1e-9));
            to.azimuth = _from.azimuth + std::clamp(delta, -omega * _dt, omega * _dt);
        }

        // Оборот не накапливается: разность углов читается напрямую, без приведения по модулю.
        to.azimuth = std::remainder(to.azimuth, two_pi);
        return to;
    }

    const LocomotionState& Locomotion::state(double _dt, const osg::Vec3d& _direction, double _speed_part, EUnitMovementStatus _action)
    {
        // Переход положения: запрос другого положения начинает переход - скорость линейно гаснет
        // до нуля за время из конфигурации. Запрос, вернувшийся к текущему положению, отменяет
        // начатый переход; другой запрос - перезапускает его от текущей скорости.
        if (_action != action_)
        {
            if (transition_left_ > 0.0 && _action == transition_to_)
                ;                                   // тот же переход продолжается
            else
            {
                transition_time_ = transition_time(_action, config_);
                transition_from_ = state_.speed;
                transition_left_ = transition_time_;
                transition_to_ = _action;
            }
        }
        else if (transition_left_ > 0.0)
            transition_left_ = 0.0;                 // запрос вернулся - переход отменён

        if (_dt > 0.0)
        {
            state_.b_pause = transition_left_ > 0.0;
            if (state_.b_pause)
            {
                // Скорость линейно гаснет до нуля за время перехода; азимут не меняется - тело
                // меняет позу, а не поворачивается. На нуле положение переключается, и дальше
                // подшаги идут через plan как обычно.
                const double used = std::min(_dt, transition_left_);
                const double left = transition_left_ - used;
                // Завершение с относительным допуском: накопление вычитаний оставляет хвост
                // то плюс, то минус, и точное сравнение с 0.0 его не поймало бы. Допуск -
                // микроскопная доля длительности перехода, на скорости не сказывается.
                const bool done = left <= transition_time_ * 1e-9;
                state_.speed = done ? 0.0 : transition_from_ * left / transition_time_;
                transition_left_ = done ? 0.0 : left;
                if (done)
                    action_ = transition_to_;
            }
            else
            {
                const LocomotionState from = state_;
                state_ = plan(from, _dt, _direction, _speed_part);
            }

        }
        return state_;
    }

    osg::Vec3d  Locomotion::step(double _dt, const osg::Vec3d& _direction, Gait _gait, EUnitMovementStatus _action)
    {
        osg::Vec3d travel;

        if (!(_dt > 0.0))
            return travel;



        const int parts = std::max(1, int(std::ceil(_dt / max_step)));
        const double h = _dt / double(parts);

        for (int i = 0; i < parts; ++i)
        {
            // Походка, доступная в текущем положении: спринт пригнувшись - это шаг, лежа -
            // ползком. Пересчитывается на каждом подшаге: положение могло переключиться внутри кадра.
            const double target_speed = gait_speed(clamped_gait(_gait, action_), config_);

            // plan - что движение позволяет за этот подшаг; смещение считается из его результата:
            // скорость и азимут в середине подшага. Если азимут прыгнул сразу (скорость ниже
            // snap_speed), смещение берётся вдоль нового азимута: тело сначала довернулось.
            const LocomotionState from = state_;
            const LocomotionState& to = state(h, _direction, target_speed, _action);
            if (to.b_pause)
            {
                travel += polar(state_.speed, state_.azimuth) * h;
            }
            else
            {
                const bool jumped = std::abs(to.azimuth - from.azimuth) > config_.turn_rate * h + 1e-9;
                travel += polar((from.speed + to.speed) * 0.5
                              , jumped ? to.azimuth : from.azimuth + (to.azimuth - from.azimuth) * 0.5) * h;
            }
        }

        return travel;
    }

    void  Locomotion::stop()
    {
        state_.speed = 0.0;
        transition_left_ = 0.0;                    // телепорт обрывает и переход положения
    }

    EUnitMovementStatus  Locomotion::action() const
    {
        return action_;
    }

    double  Locomotion::speed() const
    {
        return state_.speed;
    }

    double  Locomotion::azimuth() const
    {
        return state_.azimuth;
    }

    osg::Vec3d  Locomotion::velocity() const
    {
        return state_.velocity();
    }

}   // namespace character
