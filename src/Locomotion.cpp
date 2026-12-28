#include "character/Locomotion.h"

#include <algorithm>
#include <cmath>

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
        return osg::Vec3d(_speed * std::cos(_azimuth), 0.0, _speed * std::sin(_azimuth));
    }

    }

    double  gait_speed(Gait _gait, const LocomotionConfig& _config)
    {
        switch (_gait)
        {
        case Gait::run:     return _config.run_speed;
        case Gait::sprint:  return _config.sprint_speed;
        default:            return _config.walk_speed;
        }
    }

    Locomotion::Locomotion(const LocomotionConfig& _config)
        : config_(_config)
    {
    }

    osg::Vec3d  Locomotion::step(double _dt, const osg::Vec3d& _direction, Gait _gait)
    {
        osg::Vec3d travel;

        if (!(_dt > 0.0))
            return travel;

        // Взяты только горизонтальные составляющие: движение идёт по полу.
        const double length = std::hypot(_direction.x, _direction.z);
        const bool moving = length > 0.0;

        // Длина не важна: по диагонали скорость та же, что и прямо.
        const double course = moving ? std::atan2(_direction.z / length, _direction.x / length) : azimuth_;

        const int parts = std::max(1, int(std::ceil(_dt / max_step)));
        const double dt = _dt / double(parts);

        for (int i = 0; i < parts; ++i)
        {
            // Угол: широкий поворот (шире wide_turn_angle) сперва гасит скорость до нуля,
            // на нуле разворачивает тело на месте и только потом разгоняет. Ниже snap_speed
            // (и без широкого поворота) азимут меняется сразу.
            const double delta = std::remainder(course - azimuth_, two_pi);
            if (!moving)
                wide_ = false;
            else if (wide_)
            {
                if (speed_ == 0.0)
                {
                    azimuth_ = course;         // на нуле тело разворачивается на месте
                    wide_ = false;
                }
            }
            else if (speed_ >= config_.snap_speed && std::abs(delta) > config_.wide_turn_angle)
                wide_ = true;
            const bool snap = moving && !wide_ && speed_ < config_.snap_speed;
            if (snap)
                azimuth_ = course;

            const double previous_speed = speed_;
            const double previous_azimuth = azimuth_;

            // Радиус: к скорости походки, если идти, иначе к нулю; широкий поворот - к нулю.
            const double target = !moving || wide_ ? 0.0 : gait_speed(_gait, config_);
            const double rate = target > speed_ ? config_.acceleration : config_.deceleration;
            if (target > speed_)
                speed_ = std::min(target, speed_ + rate * dt);
            else
                speed_ = std::max(target, speed_ - rate * dt);

            // В пределах wide_turn_angle поворот по кратчайшей дуге. Поперечное ускорение
            // speed * omega ограничено: на бегу разворот не такой крутой, как шагом.
            if (moving && !snap && !wide_)
            {
                const double omega = std::min(config_.turn_rate, config_.turn_acceleration / std::max(speed_, 1e-9));
                azimuth_ += std::clamp(delta, -omega * dt, omega * dt);
            }

            // Перемещение за часть - скорость в её середине.
            travel += polar((previous_speed + speed_) * 0.5, previous_azimuth + (azimuth_ - previous_azimuth) * 0.5) * dt;
        }

        // Оборот не накапливается: разность углов читается напрямую, без приведения по модулю.
        azimuth_ = std::remainder(azimuth_, two_pi);
        return travel;
    }

    void  Locomotion::stop()
    {
        speed_ = 0.0;
        wide_ = false;
    }

    double  Locomotion::speed() const
    {
        return speed_;
    }

    double  Locomotion::azimuth() const
    {
        return azimuth_;
    }

    osg::Vec3d  Locomotion::velocity() const
    {
        return polar(speed_, azimuth_);
    }

}   // namespace character
