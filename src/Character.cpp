#include "character/Character.h"
#include "character/ModelParts.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

#include "character/Frame.h"
#include <osg/mathCompat.h>

namespace character
{
    namespace
    {

    // Наклон головы не дальше 89° от горизонта: у полюса рыскание теряет смысл.
    constexpr double      head_pitch_limit = 89.0;   // град

    constexpr double      rad_in_deg = std::numbers::pi / 180.0;
    constexpr double      deg_in_rad = 180.0 / std::numbers::pi;
    constexpr double      two_pi = 2.0 * std::numbers::pi;

    // Отступ от края пола, ближе которого персонаж не подходит: до угла руки 0.46 м от точки
    // стояния, поэтому с таким отступом тело целиком остаётся на полу при любом повороте.
    // Ружьё у плеча (дуло в 1,03 м впереди) при этом может выступать за край.
constexpr double      floor_margin = 0.5;     // м

// Предел ходьбы по горизонтали: пол - квадрат со стороной 2 * _half_size вокруг начала координат.
// Пол меньше отступа не даёт ходить: персонаж остаётся в начале координат.
double      floor_limit(double _half_size)
{
    return std::max(_half_size - floor_margin, 0.0);
}

    // Проекция взгляда камеры на пол короче этой - камера смотрит вертикально.
    constexpr double      vertical_look = 0.001;

    // Правая рука поворачивается вокруг плечевого сустава. Сустав на 2 пикселя ниже верха руки:
    // поднятая рука не выступает ни над плечом, ни за спину.
    const osg::Vec3d       right_shoulder {0.0, 22.0, 6.0};      // пиксель, в осях персонажа

    // Ружьё у плеча лежит на поднятом предплечье: приклад перед правым плечом, ось ствола чуть ниже
    // глаз, ружьё сбоку от головы, а не перед лицом.
    const osg::Vec3d       shoulder_butt {2.3, 26.4, 5.5};       // пиксель, начало ружья

    // Ружьё за спиной лежит плашмя, правой стороной к спине: приклад у правого бедра, дуло над
    // левым плечом. Середина ружья - напротив спины, чуть выше её середины и чуть левее: дуло
    // проходит сбоку от головы, а не за ней. Сама правая сторона (полуширина 0,7 пикселя) не
    // доходит до спины 0,25 пикселя, чтобы не спорить с ней за глубину.
    constexpr double      back_tilt = 45.0;     // град, наклон ружья от вертикали
    const osg::Vec3d       back_middle {-2.95, 19.0, -0.25};     // пиксель, середина ружья

    // Половина длины ружья: расстояние от начала до его середины вдоль ствола.
    constexpr double      rifle_half_length = 8.25;      // пиксель

    }


    void Character::update(double _dt, const osg::Vec3d& _direction, Gait _gait, EUnitMovementStatus _action)
    {
        // Ноги всегда на уровне пола: персонаж стоит на полу при любой его высоте.
        position[1] = floor_height;

        // Скорость набирается, сбрасывается и разворачивается постепенно; тело смотрит по азимуту
        // движения, в том числе после остановки.
        position += locomotion.step(_dt, _direction, _gait, _action);
        yaw = locomotion.azimuth();

        // Не сходить с пола по горизонтали (высота уже прижата к floor_height выше).
    const double limit = floor_limit(floor_half_size);
    position[0] = std::clamp(position[0], -limit, limit);
    position[2] = std::clamp(position[2], -limit, limit);
    }

    void Character::turn_head(double _yaw, double _pitch)
    {
        head_yaw += _yaw;
        head_pitch = std::clamp(head_pitch + _pitch, -head_pitch_limit * rad_in_deg, head_pitch_limit * rad_in_deg);

        // Оборот не накапливается: разность углов читается напрямую, без приведения по модулю.
        head_yaw = std::remainder(head_yaw, two_pi);
    }

    osg::Matrixd Character::head() const
    {
        // Точка глаз - на оси тела над точкой стояния: поворот корпуса её не смещает. Высота
        // глаз следует за позой: стойка на колене опускает голову на shin_height, лёжа глаза
        // на вертикальной голове. Взгляд не следует за корпусом: камера вращается вокруг
        // персонажа, а не поворачивается с ним.
        const double eye_px = locomotion.action() == EUnitMovementStatus::move_crouch ? 28.5 - shin_height
                            : locomotion.action() == EUnitMovementStatus::move_prone  ? 4.5
                            : 28.5;
        return osg::matrixFromEuler(position[0], position[1] + eye_px * pixel, position[2]
                                     , head_yaw * deg_in_rad, head_pitch * deg_in_rad, 0.0);
    }

    osg::Matrixd Character::frame() const
    {
        const double sin_yaw = std::sin(yaw);
        const double cos_yaw = std::cos(yaw);

        // При положительном yaw перед (местный +X) уходит вправо, к +Z.
        return make_frame({cos_yaw, 0.0, sin_yaw}, {0.0, 1.0, 0.0}, {-sin_yaw, 0.0, cos_yaw}, position);
    }

    osg::Matrixd Character::right_arm_frame() const
    {
        const EUnitMovementStatus pose = locomotion.action();
        if (pose == EUnitMovementStatus::move_prone)
        {
            // Лежа лицом вниз с ружьём у плеча: рука поднята вертикально вверх от плеча и достаёт
            // до приклада; без ружья рука лежит вдоль тела к стопам.
            if (rifle == RifleMode::at_shoulder)
                return make_frame({0.0, 0.0, 1.0}, {0.0, -1.0, 0.0}, {1.0, 0.0, 0.0}
                                , osg::Vec3d(-2.0, 2.0, 6.0) * pixel);
            return make_frame({0.0, -1.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}
                            , osg::Vec3d(-2.0, 2.0, 6.0) * pixel);
        }

        // Стойка на колене опускает верх на shin_height: плечо и приклад следом.
        const double drop = pose == EUnitMovementStatus::move_crouch ? shin_height : 0.0;
        const osg::Vec3d shoulder = right_shoulder - osg::Vec3d(0.0, drop, 0.0);
        if (rifle == RifleMode::at_shoulder)
        {
            // Рука поднята горизонтально: её ось «вниз, к кисти» (-Y) повёрнута вперёд, к +X.
            return make_frame({0.0, 1.0, 0.0}, {-1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, shoulder * pixel);
        }

        return make_frame({1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, shoulder * pixel);
    }

    osg::Matrixd Character::rifle_frame() const
    {
        const EUnitMovementStatus pose = locomotion.action();
        if (pose == EUnitMovementStatus::move_prone)
        {
            // Лежа лицом вниз: за спиной ружьё лежит сверху вдоль тела, ствол к стопам; у плеча -
            // в руках вертикальной головы, ствол вперёд.
            return rifle == RifleMode::on_back
                 ? make_frame({-1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, -1.0}
                             , osg::Vec3d(-2.0, 4.5, 6.0) * pixel)
                 : make_frame({1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}
                             , osg::Vec3d(0.0, 4.5, 6.0) * pixel);
        }

        const double drop = pose == EUnitMovementStatus::move_crouch ? shin_height : 0.0;
        if (rifle == RifleMode::at_shoulder)
        {
            // У плеча ружьё не повёрнуто относительно персонажа: ствол вперёд, прицел вверх.
            return make_frame({1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}
                            , (shoulder_butt - osg::Vec3d(0.0, drop, 0.0)) * pixel);
        }

        // За спиной: к дулу - вверх и влево, правая сторона ружья - к спине (+X персонажа), верх -
        // перпендикулярно стволу в плоскости спины.
        const double tilt = back_tilt * rad_in_deg;
        const osg::Vec3d to_muzzle(0.0, std::cos(tilt), -std::sin(tilt));
        const osg::Vec3d to_back(1.0, 0.0, 0.0);

        return make_frame(to_muzzle, to_back ^ to_muzzle, to_back
                        , (back_middle - osg::Vec3d(0.0, drop, 0.0) - to_muzzle * rifle_half_length) * pixel);
    }

    void Character::toggle_rifle()
    {
        rifle = rifle == RifleMode::on_back ? RifleMode::at_shoulder : RifleMode::on_back;
    }

    std::array<RiflePart, 10> rifle_parts()
    {
        return {{
            // Приклад: деревянный, с тёмной накладкой на заднем торце.
            {{ 0.125, -1.80, 0.0}, { 0.25, 1.90, 1.20}, RifleMaterial::steel_dark},
            {{ 3.125, -1.80, 0.0}, { 5.75, 1.90, 1.20}, RifleMaterial::wood},

            // Шейка ложи и спусковая скоба под ней.
            {{ 6.80, -1.65, 0.0}, { 1.60, 1.60, 1.10}, RifleMaterial::wood},
            {{ 6.80, -2.60, 0.0}, { 1.40, 0.30, 0.40}, RifleMaterial::steel_dark},

            // Цевьё, ствольная коробка и ствол.
            {{ 9.60, -1.075, 0.0}, { 4.00, 1.35, 1.10}, RifleMaterial::wood},
            {{ 7.50, -0.175, 0.0}, { 3.80, 1.55, 1.40}, RifleMaterial::steel},
            {{ 12.95, 0.0, 0.0}, { 7.10, 0.90, 0.90}, RifleMaterial::steel},

            // Прицелы: целик на ствольной коробке - два столбика с прорезью по оси ствола, мушка у дула.
            // Их верхушки на одной высоте, 1,05 пикселя над осью ствола: по ним идёт прицельная линия.
            {{ 8.90, 0.825, 0.25}, { 0.60, 0.45, 0.20}, RifleMaterial::steel_dark},
            {{ 8.90, 0.825, -0.25}, { 0.60, 0.45, 0.20}, RifleMaterial::steel_dark},
            {{ 16.05, 0.75, 0.0}, { 0.50, 0.60, 0.30}, RifleMaterial::steel_dark},
        }};
    }

    osg::Vec3d move_direction(const osg::Matrixd& _camera, bool _forward, bool _back, bool _left, bool _right)
    {
        // Оси камеры в осях проекта - строки матрицы поворота (как в make_camera).
        // Для движения берутся их проекции на пол.
        osg::Vec3d forward(_camera(0, 0), 0.0, _camera(0, 2));
        osg::Vec3d right(_camera(2, 0), 0.0, _camera(2, 2));

        // Камера смотрит вертикально: у взгляда нет проекции на пол, и «вперёд» для игрока -
        // это верх экрана, то есть ось «вверх» камеры.
        if (forward.length2() < vertical_look * vertical_look)
            forward = osg::Vec3d(_camera(1, 0), 0.0, _camera(1, 2));

        forward.normalize();
        right.normalize();

        return forward * double(int(_forward) - int(_back)) + right * double(int(_right) - int(_left));
    }

}   // namespace character
