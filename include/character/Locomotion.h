#ifndef LOCOMOTION__H_
#define LOCOMOTION__H_

#include <numbers>

#include <osg/Vec3d>

namespace character
{
    // Походка: с какой скоростью игрок просит идти. Шаг - обычная ходьба, бег и спринт - быстрее.
    enum class Gait
    {
        walk,
        run,
        sprint
    };

    // Настройки разгона и поворота в плоскости пола.
    struct LocomotionConfig
    {
        double          walk_speed = 1.4;      // м/с, шаг человека (5 км/ч)
        double          run_speed = 3.0;       // м/с, бег (11 км/ч)
        double          sprint_speed = 6.0;    // м/с, спринт (22 км/ч)

        double          acceleration = 2;//4.0;    // м/с², набор скорости
        double          deceleration = 2;//9.0;    // м/с², сброс скорости: тормозит человек быстрее, чем разгоняется

        double          turn_rate = 6.283185307179586;      // рад/с, скорость поворота азимута (360°/с)
        double          turn_acceleration = 12.0;          // м/с², поперечное ускорение: на скорости поворот
                                                        // замедляется до turn_acceleration / speed
        double          snap_speed = 0.5;                  // м/с: ниже этой скорости азимут меняется сразу
        double          wide_turn_angle = std::numbers::pi / 2.0;   // рад: поворот шире - сперва остановка
    };

    // Скорость шага по походке.
    double      gait_speed(Gait _gait, const LocomotionConfig& _config);

    // Состояние передвижения: радиус и угол в полярных координатах пола.
    struct LocomotionState
    {
        double          speed = 0.0;           // м/с, радиус
        double          azimuth = 0.0;         // рад, угол: 0 - вдоль +X, положительный - к +Z

        osg::Vec3d      velocity() const;      // м/с, в осях проекта
    };

    // Скорость передвижения в полярных координатах: радиус - скорость в м/с, угол - азимут движения
    // в плоскости пола (0 - вдоль +X, положительный - к +Z, как Character::yaw). За шаг времени радиус
    // меняется к скорости походки не быстрее acceleration / deceleration, а угол поворачивается к
    // желаемому направлению: в пределах wide_turn_angle - по кратчайшей дуге с ограничением
    // поперечного ускорения turn_acceleration, скорость при этом не меняется; шире - сперва
    // остановка, разворот на месте и разгон; ниже snap_speed азимут меняется сразу. Без направления
    // скорость сбрасывается до нуля, азимут сохраняется - тело остаётся повёрнутым туда же.
    class Locomotion
    {
    public:
        Locomotion() = default;
        explicit Locomotion(const LocomotionConfig& _config);

        // Что движение позволяет за _dt из состояния _from при желаемом направлении и желаемой
        // скорости _speed (м/с - походка переводится в неё вызывающим через gait_speed): скорость
        // меняется к _speed (или к нулю без направления и при повороте шире wide_turn_angle) не
        // быстрее acceleration / deceleration, азимут поворачивается по кратчайшей дуге не быстрее
        // turn_rate и не быстрее, чем позволяет поперечное ускорение turn_acceleration / speed, а
        // ниже snap_speed меняется сразу. Память о широком повороте не хранится: он узнаётся по
        // скорости и углу самого состояния.
        LocomotionState plan(const LocomotionState& _from, double _dt, const osg::Vec3d& _direction
                            , double _speed) const;

        // Продвигает состояние на _dt одним вызовом plan и возвращает его - для вызывающих,
        // которым нужно состояние, но не нужно перемещение. Кадр на подшаги не делится: шаг
        // времени берите не длиннее 1/60 с, иначе ограничение поперечного ускорения возьмётся
        // из скорости в начале интервала.
        const LocomotionState& state(double _dt, const osg::Vec3d& _direction, double _speed_part);

        // Шаг времени: кадр делится на подшаги не длиннее 1/60 с, на каждом вызывается plan, а
        // смещение берётся из его результата - скорость и азимут в середине подшага (если азимут
        // прыгнул сразу, смещение - вдоль нового азимута). Возвращает перемещение за шаг в осях
        // проекта; нулевое направление - никуда не идти.
        osg::Vec3d  step(double _dt, const osg::Vec3d& _direction, Gait _gait);

        // Останавливает сразу, без торможения (телепорт, обрыв ввода). Азимут сохраняется.
        void        stop();

        double          speed() const;         // м/с, радиус
        double          azimuth() const;       // рад, в пределах от -180 до 180°
        osg::Vec3d      velocity() const;      // м/с, в осях проекта

    private:

        LocomotionConfig   config_;
        LocomotionState    state_;             // текущее состояние: радиус и угол
    };

}   // namespace character

#endif
