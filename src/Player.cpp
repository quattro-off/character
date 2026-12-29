#include "character/Player.h"


namespace character
{

Player::Player(const PlayerConfig& _config, CameraRig&& _rig)
    : config_(_config)
    , rig_(std::move(_rig))
{
    // Персонаж стоит в начале координат на высоте пола - до первого шага камеры: иначе камера
    // догоняла бы голову, поднявшуюся на пол, и её успевал бы подтянуть пол.

    character_.floor_height = _config.floor_height;
    character_.locomotion = Locomotion(_config.locomotion);
    character_.position = osg::Vec3d(0.0, _config.floor_height, 0.0);
}

std::expected<Player, ConfigError>  Player::create(const PlayerConfig& _config)
{
    CameraConfig camera = _config.camera;
    camera.eye_offset_aim = WeaponModel().sight_offset();

    std::expected<CameraRig, ConfigError> created = CameraRig::create(camera);
    if (!created)
        return std::unexpected(created.error());

    Player player(_config, std::move(*created));

    // Выход первого кадра нужен до цикла: персонаж ходит относительно камеры.
    player.update(PlayerInput{});
    return player;
}


PlayerOutput  Player::update(const PlayerInput& _input)
{
    const bool was_free = free_;

    // Цифры выбирают вид; свободная камера закрывается. Клавиша свободной камеры включает её.
    if (_input.view)
    {
        view_ = *_input.view;
        free_ = false;
    }

    if (_input.free_camera)
        free_ = true;

    // Выход из свободной камеры (ТЗ, 5.10): камера возвращается к позе и полю зрения связанного
    // режима поездкой, без скачка. С этого момента свободная камера закрыта для ввода.
    if (was_free && !free_)
        rig_.follow(view_target(view_), _input.aim ? 1.0 : 0.0);

    CameraInput& input = input_;

    if (!free_)
    {
        // Мышь поворачивает голову персонажа, а на орбите - саму орбиту. Чувствительность -
        // множитель из предыдущего кадра.
        const double yaw = _input.look_dx * config_.look_sensitivity * output_.sensitivity;
        const double pitch = -_input.look_dy * config_.look_sensitivity * output_.sensitivity;

        if (rig_.save().view_goal == view_target(ViewMode::orbit))
        {
            input.free_yaw_delta = yaw;
            input.free_pitch_delta = pitch;
        }
        else
        {
            input.free_yaw_delta = 0.0;
            input.free_pitch_delta = 0.0;
            character_.turn_head(yaw, pitch);
        }

        // Телепорт: переходы завершаются на месте, камера сразу встаёт относительно новой позы головы.
        if (_input.teleport_to)
        {
            character_.position = *_input.teleport_to;
            character_.position[1] = character_.floor_height;
            rig_.teleport(character_.head());
        }

        // Ружьё - за спиной или у плеча: переносится сразу, без анимации.
        if (_input.toggle_rifle)
            character_.toggle_rifle();

        // WASD двигает персонажа относительно камеры: W и S - от неё и к ней, A и D - влево и вправо.
        // Скорость и разворот - плавные, в Character::locomotion.
        character_.update(_input.dt
                        , move_direction(output_.pose
                                          , _input.move_forward, _input.move_back
                                          , _input.move_left, _input.move_right)
                        , _input.gait, _input.action);

        input.move_forward = 0.0;
        input.move_right = 0.0;
        input.move_up = 0.0;
        input.mouse_delta = osg::Vec3d();
        input.free_distance_delta = -_input.wheel * config_.zoom_step;
    }
    else
    {
        // В свободной камере персонаж полностью неподвижен (ТЗ, 1.1): WASD/QE двигают камеру,
        // сырое движение мыши уходит решателю. Набранная скорость сбрасывается: вернувшись из
        // свободной камеры, персонаж не продолжает ехать.
        character_.locomotion.stop();
        input.free_yaw_delta = 0.0;
        input.free_pitch_delta = 0.0;
        input.free_distance_delta = 0.0;
        input.move_forward = double(int(_input.move_forward) - int(_input.move_back));
        input.move_right = double(int(_input.move_right) - int(_input.move_left));
        input.move_up = _input.move_up;
        input.mouse_delta = osg::Vec3d(_input.mouse_dx, _input.mouse_dy, 0.0);
    }

    // Шаг решателя: голова персонажа после его движения, цели - из ввода.
    input.eyes = character_.head();
    input.view_target = view_target(view_);
    input.aim_target = _input.aim ? 1.0 : 0.0;
    input.free_camera = free_;
    input.dt = _input.dt;
    input.cast = _input.cast;

    output_ = rig_.update(input);
    return output_;
}

Character&  Player::character()
{
    return character_;
}

const Character&  Player::character() const
{
    return character_;
}

const WeaponModel&  Player::weapon() const
{
    return weapon_;
}

CameraRig&  Player::rig()
{
    return rig_;
}

const CameraRig&  Player::rig() const
{
    return rig_;
}

PlayerOutput  Player::output() const
{
    return output_;
}

ViewMode  Player::view() const
{
    return view_;
}

bool  Player::free_camera() const
{
    return free_;
}

void  Player::set_floor_height(double _height)
{
    character_.floor_height = _height;
    character_.position[1] = _height;
}

}   // namespace character
