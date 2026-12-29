#ifndef PLAYER__H_
#define PLAYER__H_

#include <expected>
#include <optional>

#include <osg/Matrixd>
#include <osg/Vec3d>

#include "character/Character.h"
#include "character/WeaponModel.h"
#include "CameraRig.h"

namespace character
{
    // Вид камеры, привязанной к персонажу.
    enum class ViewMode
    {
        first_person,
        third_person,
        orbit
    };

    // Цель вида для CameraInput::view_target.
    constexpr double   view_target(ViewMode _view)
    {
        return _view == ViewMode::first_person ? 0.0 : _view == ViewMode::third_person ? 1.0 : 2.0;
    }

    // Настройки игрока: камера и обработка ввода. CameraConfig::eye_offset_aim задаётся моделью оружия
    // (WeaponModel::sight_offset): в прицеле первого вида камера приходит к прицелу ружья.
    struct PlayerConfig
    {
        CameraConfig    camera;
        double          floor_height = 0.0;           // м, высота пола (y): персонаж встаёт на неё до первого шага камеры

        double          look_sensitivity = 0.0025;    // рад на пиксель движения мыши с зажатой кнопкой поворота
        double          zoom_step = 0.5;              // м на щелчок колеса (колесо от себя - камера ближе)
        LocomotionConfig locomotion;                  // скорости шага, бега и спринта, разгон и поворот
    };

    // Что игрок требует за кадр. Только числа и флаги: приложение само читает клавиатуру и мышь.
    struct PlayerInput
    {
        double                              dt = 0.02;           // с

        // Движение персонажа относительно камеры (в свободной камере - движение самой камеры).
        bool                                move_forward = false;
        bool                                move_back = false;
        bool                                move_left = false;
        bool                                move_right = false;
        double                              move_up = 0.0;       // свободная камера: E(+1)/Q(-1)
        Gait                                gait = Gait::walk;    // походка: ползком, шаг, бег или спринт
        EUnitMovementStatus                 action = EUnitMovementStatus::move_stand; // положение: стоя, пригнувшись или лежа

        // Мышь. look_* - движение в пикселях (x вправо, y вниз) за кадр, пока зажата кнопка поворота;
        // в первом и третьем виде оно поворачивает голову, на орбите - саму орбиту. mouse_* - сырое
        // движение мыши за кадр для свободной камеры (чувствительность - в CameraConfig).
        double                              look_dx = 0.0;
        double                              look_dy = 0.0;
        double                              mouse_dx = 0.0;
        double                              mouse_dy = 0.0;
        double                              wheel = 0.0;         // щелчков за кадр; орбитальная камера

        bool                                aim = false;         // прицел
        std::optional<ViewMode>             view;                // выбран вид; закрывает свободную камеру
        bool                                free_camera = false; // нажата клавиша свободной камеры
        bool                                toggle_rifle = false;    // нажата клавиша переноса ружья
        std::optional<osg::Vec3d>           teleport_to;         // точка стояния: персонаж сразу встаёт туда, ноги - на высоте пола

        CollisionCast                       cast;                // препятствия для камеры; пусто - их нет
    };

    // Результат кадра - выход камеры.
    using PlayerOutput = CameraOutput;

    // Игрок: персонаж с оружием и прикреплённая к нему камера, с логикой кадра между ними.
    // За кадр: выбор вида и свободной камеры, поворот головы мышью, перенос ружья, телепорт, ходьба
    // относительно камеры, шаг решателя камеры. В свободной камере персонаж неподвижен (ТЗ, 1.1):
    // WASD и мышь двигают камеру.
    class Player
    {
    public:
        // Игрок стоит в начале координат, камера - в третьем виде за спиной. Иначе - какое поле
        // конфигурации неверно.
        static std::expected<Player, ConfigError>  create(const PlayerConfig& _config);

        // Шаг кадра: персонаж - по вводу, затем камера - по позе его головы после движения.
        PlayerOutput    update(const PlayerInput& _input);

        Character&              character();
        const Character&        character() const;
        const WeaponModel&      weapon() const;
        CameraRig&              rig();
        const CameraRig&        rig() const;
        PlayerOutput            output() const;             // выход последнего кадра (до первого шага - стартовый)

        ViewMode                view() const;
        bool                    free_camera() const;

        // Высота пола (y): персонаж сразу встаёт на неё (глаза скачком), update держит ноги на этом
        // уровне. Высоту, известную до создания игрока, задавайте в PlayerConfig - тогда скачка нет.
        void                    set_floor_height(double _height);

    private:

        explicit Player(const PlayerConfig& _config, CameraRig&& _rig);

        PlayerConfig    config_;
        Character       character_;
        WeaponModel     weapon_;
        CameraRig       rig_;
        ViewMode        view_ = ViewMode::third_person;
        bool            free_ = false;
        PlayerOutput    output_;
        CameraInput     input_;                // ввод решателя камеры: часть полей живёт между кадрами
    };

}   // namespace character

#endif
