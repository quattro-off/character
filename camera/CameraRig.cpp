#include "StdAfx.h"
#include "CameraRig.h"
#include <osg/mathCompat.h>

namespace character
{
    namespace
    {

    constexpr double    pi = std::numbers::pi;
    constexpr double    two_pi = 2.0 * pi;
    constexpr double    rad_in_deg = pi / 180.0;           // radians in one degree
    constexpr double    deg_in_rad = 180.0 / pi;           // degrees in one radian
    constexpr double    no_limit = std::numeric_limits<double>::infinity();

    // Spring decay over one halflife: 1.678 is the root of the equation (1 + x)*e^(-x) = 1/2.
    constexpr double    spring_decay_per_halflife = 1.6783469900166605;

    // A remaining difference of offset limits smaller than this value is cleared at once and taken exactly.
    constexpr double    collision_snap = 0.001;            // m

    // A collision check result exceeding the segment length within this margin is rounding, not an error.
    constexpr double    cast_tolerance = 1e-6;             // m

    // The camera must be this far (horizontally) from the eye point before the detour arc is decided:
    // standing in the eye point, it has no direction to the eye yet.
    constexpr double    arc_signal = 1e-6;                 // m

    // Channel initial speed cap: fraction of the range (units) per second per unit of duration.
    constexpr double    speed_cap = 1.5;

    // view values.
    constexpr double    first_person = 0.0;
    constexpr double    third_person = 1.0;
    constexpr double    free_camera = 2.0;

    // aim values.
    constexpr double    aim_off = 0.0;
    constexpr double    aim_on = 1.0;

    // Pose ride channels: there is no roll channel, the orientation is two-angle (TZ, 5.7).
    constexpr std::size_t     channel_x = 0;
    constexpr std::size_t     channel_y = 1;
    constexpr std::size_t     channel_z = 2;
    constexpr std::size_t     channel_yaw = 3;
    constexpr std::size_t     channel_pitch = 4;
    constexpr std::size_t     channel_tan = 5;

    using Channels = std::array<double, PanelTransitionState::channel_count>;

    // The desired camera placement from the current channel values, before the collision check.
    struct Placement
    {
        osg::Vec3d     position;        // m
        osg::Vec3d     position_unaimed;    // m: the same position without the shift to the sight point
        YawPitch       look;            // rad: the camera orientation - yaw and pitch, no roll
        osg::Matrixd   pose;
        double         tan_half_fov = 0.0;
    };

    bool finite_matrix(const osg::Matrixd& _m)
    {
        for (int row = 0; row < 4; ++row)
        {
            for (int column = 0; column < 4; ++column)
            {
                if (!std::isfinite(_m(row, column)))
                    return false;
            }
        }

        return true;
    }

    // The angle difference reduced to the range (-180, 180].
    double wrap_angle(double _angle)
    {
        double turned = std::fmod(_angle + pi, two_pi);
        if (turned < 0.0)
            turned += two_pi;

        return turned == 0.0 ? pi : turned - pi;
    }

    // The segment path curve (section 6): the share of the path to the target at time share _s.
    double curve(double _s)
    {
        return _s * _s * (3.0 - 2.0 * _s);
    }

    double fov_from_tangent(double _tan_half_fov)
    {
        return 2.0 * std::atan(_tan_half_fov) * deg_in_rad;
    }

    template <std::size_t size>
    bool any_active(const std::array<ScalarTransitionState, size>& _channels)
    {
        for (const ScalarTransitionState& channel : _channels)
        {
            if (channel.active)
                return true;
        }

        return false;
    }

    // Stops the channel at a value: the value equals the target, velocity is zero.
    void rest(ScalarTransitionState& _channel, double _value)
    {
        _channel.value = _value;
        _channel.target = _value;
        _channel.velocity = 0.0;
        _channel.elapsed = _channel.duration;
        _channel.active = false;
    }

    // An inactive channel outside the range stops at the nearest bound.
    // An active one is handled by the solver the same way - by the inside-frame crossing rule.
    void rest_within(ScalarTransitionState& _channel, const ScalarBounds& _bounds)
    {
        if (_channel.active || (_bounds.minimum <= _channel.value && _channel.value <= _bounds.maximum))
            return;

        rest(_channel, std::clamp(_channel.value, _bounds.minimum, _bounds.maximum));
    }

    // Starts a channel segment toward the target. A completed segment's old target is reset: the solver does not
    // restart the segment when the new target matches the installed one, and after stopping on a bound such
    // a target stays unreached. An active segment's target is left alone: the same target does not restart it.
    ScalarTransitionResult restart(ScalarTransitionState& _channel, double _target, double _duration, double _max_initial_speed)
    {
        if (!_channel.active)
            _channel.target = _channel.value;

        return ScalarTransition::set_target(_channel, _target, _duration, _max_initial_speed);
    }

    ScalarBounds pitch_bounds(const CameraConfig& _config)
    {
        const double limit = _config.free_pitch_limit * rad_in_deg;

        return ScalarBounds{-limit, limit};
    }

    ScalarBounds distance_bounds(const CameraConfig& _config)
    {
        return ScalarBounds{_config.free_min_distance, _config.free_max_distance};
    }

    // The pitch bounds of the independent free camera (TZ, 1.1): the limit is strictly below 90 degrees.
    ScalarBounds free_camera_pitch_bounds(const CameraConfig& _config)
    {
        const double limit = _config.free_camera_pitch_limit * rad_in_deg;

        return ScalarBounds{-limit, limit};
    }

    // The smallest of the view and aim durations: sets the cap on the carried speed (5.4).
    double min_duration(const CameraConfig& _config)
    {
        return std::min({_config.view_duration, _config.aim_in_duration, _config.aim_out_duration});
    }

    // One spring step (section 6). The target is treated as moving uniformly inside the step - from last_target to _target.
    void step_spring(SpringState& _spring, const osg::Vec3d& _target, double _dt, double _halflife)
    {
        if (!(_halflife > 0.0))
        {
            // The spring is off: the led point takes the target, velocity is zero.
            _spring.position = _target;
            _spring.velocity = osg::Vec3d();
            _spring.last_target = _target;
            return;
        }

        const double omega = spring_decay_per_halflife / _halflife;
        const double decay = std::exp(-omega * _dt);

        osg::Vec3d position;
        osg::Vec3d velocity;
        for (int axis = 0; axis < 3; ++axis)
        {
            const double from = _spring.last_target[axis];
            const double speed = (_target[axis] - from) / _dt;
            const double y = _spring.position[axis] - from + 2.0 * speed / omega;
            const double y_velocity = _spring.velocity[axis] - speed;
            const double push = (y_velocity + y * omega) * _dt;

            position[axis] = _target[axis] - 2.0 * speed / omega + (y + push) * decay;
            velocity[axis] = (y_velocity - push * omega) * decay + speed;
        }

        _spring.position = position;
        _spring.velocity = velocity;
        _spring.last_target = _target;
    }

    // Spherical interpolation of unit directions. For opposite directions the rotation axis is _axis.
    osg::Vec3d slerp_direction(const osg::Vec3d& _from, const osg::Vec3d& _to, double _part, const osg::Vec3d& _axis)
    {
        if (_part <= 0.0)
            return _from;
        if (_part >= 1.0)
            return _to;

        const double cosine = std::clamp(_from * _to, -1.0, 1.0);

        if (cosine < -1.0 + 1e-12)
            return _from * std::cos(pi * _part) + (_axis ^ _from) * std::sin(pi * _part);

        if (cosine > 1.0 - 1e-12)
            return _from + (_to - _from) * _part;

        const double angle = std::acos(cosine);
        const double sine = std::sin(angle);

        return _from * (std::sin((1.0 - _part) * angle) / sine) + _to * (std::sin(_part * angle) / sine);
    }

    double arm_length(const CameraConfig& _config, double _aim)
    {
        return _config.arm_length * (1.0 - _aim) + _config.arm_length_aim * _aim;
    }

    double node_length(const CameraConfig& _config, double _aim)
    {
        return (_config.shoulder * (1.0 - _aim) + _config.shoulder_aim * _aim).length();
    }

    // The tangent of half the field of view (section 6): linear in tan(fov/2) over each view stretch.
    double fov_tangent(const CameraState& _state, const CameraConfig& _config)
    {
        const double view = _state.view.value;
        const double aim = _state.aim.value;

        const double first = std::tan(_config.fov_first * 0.5 * rad_in_deg);
        const double first_aim = std::tan(_config.fov_first_aim * 0.5 * rad_in_deg);
        const double third = std::tan(_config.fov_third * 0.5 * rad_in_deg);
        const double third_aim = std::tan(_config.fov_third_aim * 0.5 * rad_in_deg);
        const double third_mix = (1.0 - aim) * third + aim * third_aim;

        if (view > third_person)
        {
            const double part = view - third_person;
            const double orbit = std::tan(_config.fov_free * 0.5 * rad_in_deg);

            return (1.0 - part) * third_mix + part * orbit;
        }

        const double first_mix = (1.0 - aim) * first + aim * first_aim;

        return view * third_mix + (1.0 - view) * first_mix;
    }

    // The mouse sensitivity multiplier (section 6): the ratio of the current tan(fov/2) to the tan(fov/2) of the view without aiming.
    double sensitivity_of(const CameraState& _state, const CameraConfig& _config, double _tan_half_fov)
    {
        const double view = _state.view.value;
        const double third = std::tan(_config.fov_third * 0.5 * rad_in_deg);

        if (view > third_person)
        {
            const double part = view - third_person;
            const double orbit = std::tan(_config.fov_free * 0.5 * rad_in_deg);

            return _tan_half_fov / ((1.0 - part) * third + part * orbit);
        }

        const double first = std::tan(_config.fov_first * 0.5 * rad_in_deg);

        return _tan_half_fov / (view * third + (1.0 - view) * first);
    }

    // The shift of the first-person camera to the sight point of the weapon (F-5): the weapon stays where it is
    // relative to the character, and the camera moves from the eye point to its sights. The offset is given in
    // the character frame and taken linearly in aim; toward third person it fades out with the first-person placement.
    osg::Vec3d aim_shift(const CameraState& _state, const CameraConfig& _config, const LookFrame& _frame)
    {
        const osg::Vec3d& offset = _config.eye_offset_aim;

        return (_frame.forward * offset[0] + _frame.up * offset[1] + _frame.right * offset[2])
               * (_state.aim.value * (1.0 - std::min(_state.view.value, third_person)));
    }

    // The camera placement without the shift to the sight point (F-5) for the frame the last output was built
    // for: the channel values have not stepped yet, so they are that frame's. The shift is not a departure
    // from the eye point - neither for the detour arc nor for hiding the body.
    osg::Vec3d camera_unaimed(const CameraState& _state, const CameraConfig& _config, const osg::Matrixd& _pose, const YawPitch& _look)
    {
        const osg::Vec3d& offset = _config.eye_offset_aim;
        if (_state.panel.active || (offset[0] == 0.0 && offset[1] == 0.0 && offset[2] == 0.0))
            return _pose.getTrans();

        return _pose.getTrans() - aim_shift(_state, _config, lookFrameFromYawPitch(_look[yaw_index], _look[pitch_index]));
    }

    // The detour arc decision for the current placement (5.3). A_t is the look direction projected onto the
    // horizontal plane; A_d is the direction from the camera pose of the previous frame to the eye point,
    // projected the same way - the way the camera is heading. The arc is used while the look agrees with that
    // heading, otherwise the offset pulls straight back. Standing in the eye point, the camera has no
    // direction yet: there is no decision until it leaves the point. The shift to the sight point (F-5)
    // does not count as leaving it.
    struct ArcDecision
    {
        bool        enabled;
        int         side;
    };

    std::optional<ArcDecision> decide_arc(const CameraState& _state, const CameraConfig& _config, const osg::Matrixd& _eyes,
                                          const YawPitch& _look)
    {
        const osg::Vec3d eyes = _eyes.getTrans();
        const osg::Vec3d camera = camera_unaimed(_state, _config, _state.last_pose, _look);
        const osg::Vec3d path_dir(eyes[0] - camera[0], 0.0, eyes[2] - camera[2]);

        if (!(path_dir * path_dir > arc_signal * arc_signal))
            return std::nullopt;

        const osg::Vec3d look_dir(_eyes(0, 0), 0.0, _eyes(0, 2));
        if (!(look_dir * path_dir > 0.0))
            return ArcDecision{false, 1};

        return ArcDecision{true, select_arc_side(look_dir, path_dir)};
    }

    // Takes the pending decision while a view segment of the stretch runs; until it is taken the offset pulls
    // straight back. Called every frame: a segment that starts in the eye point gets its decision in the
    // first frame when the camera has left the point.
    void latch_arc(CameraState& _state, const CameraConfig& _config, const osg::Matrixd& _eyes, const YawPitch& _look)
    {
        if (!_state.view.active || !_state.arc_stretch || _state.arc_decided)
            return;

        const std::optional<ArcDecision> decision = decide_arc(_state, _config, _eyes, _look);
        if (!decision)
            return;

        _state.arc_enabled = decision->enabled;
        _state.arc_side = decision->side;
        _state.arc_decided = true;
    }

    // The decision belongs to one view segment: the next one takes its own.
    void release_arc(CameraState& _state)
    {
        _state.arc_stretch = false;
        _state.arc_decided = false;
        _state.arc_enabled = false;
    }

    // The desired camera placement: formulas 5.3 and 5.6. The camera takes only the yaw and pitch of the look:
    // its orientation is level, and the character frame is built from the two angles (R-14). The roll of the
    // head pose, if any, is dropped.
    Placement place(const CameraState& _state, const CameraConfig& _config, const osg::Matrixd& _eyes, const YawPitch& _look)
    {
        const double view = _state.view.value;
        const double aim = _state.aim.value;

        const osg::Vec3d eyes = _eyes.getTrans();
        const LookFrame frame = lookFrameFromYawPitch(_look[yaw_index], _look[pitch_index]);

        // The shift of the first-person camera to the sight point of the weapon (F-5), by the current aim.
        const osg::Vec3d to_sight = aim_shift(_state, _config, frame);

        // The led follow point (5.5): the lag is removed toward first person and toward the free camera.
        const double lag = view <= third_person ? view : free_camera - view;
        const osg::Vec3d led = eyes + (_state.follow_spring.position - eyes) * lag;

        // The node and offset - linearly between the no-aim and aim positions.
        const osg::Vec3d node = _config.shoulder * (1.0 - aim) + _config.shoulder_aim * aim;
        const osg::Vec3d node_world = frame.forward * node[0] + frame.up * node[1] + frame.right * node[2];
        const double arm = arm_length(_config, aim);

        Placement placement;

        if (view <= third_person)
        {
            // The stretch from first person to third: C = E + v*[S(a) + L(a)*d(v)].
            // The detour arc (5.3): the offset leaves the eye point sideways, around the character, and turns
            // to the straight one by the third person. The gate and the side come from the decision latched
            // for the running view segment; with no arc the offset pulls straight back.
            const osg::Vec3d& right = frame.right;
            osg::Vec3d arc = -frame.forward;
            if (_state.arc_enabled)
                arc = right * _state.arc_side;

            const osg::Vec3d direction = slerp_direction(arc, -frame.forward, view, right);

            placement.position_unaimed = led + (node_world + direction * arm) * view;
            placement.position = placement.position_unaimed + to_sight;   // in first person - the sight point of the weapon
            placement.look = _look;                // between first and third person the orientation is the look, without blending
        }
        else
        {
            // The stretch from third person to the free camera: angles go toward the channel angles, the offset - toward the orbit distance.
            const double part = view - third_person;
            const double yaw = _look[yaw_index] + part * wrap_angle(_state.free_yaw.value - _look[yaw_index]);
            const double pitch = _look[pitch_index] + part * (_state.free_pitch.value - _look[pitch_index]);
            const double length = arm + part * (_state.free_distance.value - arm);

            placement.position = led + node_world * (1.0 - part) - lookDirection(yaw, pitch) * length;
            placement.position_unaimed = placement.position;
            placement.look = YawPitch{yaw, pitch};
        }

        // The orientation is built from yaw and pitch only: no view has roll.
        placement.pose = cameraPoseFromYawPitch(placement.position, placement.look[yaw_index], placement.look[pitch_index]);
        placement.tan_half_fov = fov_tangent(_state, _config);

        return placement;
    }

    // Obstacles (5.8). Updates the offset limit and returns the actual offset length - no more than the desired one.
    // The limit is finite only while contact lowered it: then it is released smoothly. While there are no obstacles,
    // the limit is infinite and the offset equals the desired one - view transitions, aim, and the free camera distance
    // are not slowed down by recovery after an obstacle.
    double resolve_collision(CameraState& _state, const CameraConfig& _config, const CollisionCast& _cast,
                             const osg::Vec3d& _eyes, const osg::Vec3d& _desired, double _dt, bool& _error)
    {
        const osg::Vec3d offset = _desired - _eyes;
        const double wanted = offset.length();

        double contact = wanted;
        if (_cast)
        {
            contact = _cast(_eyes, _desired, _config.collision_radius);
            if (!std::isfinite(contact) || contact < 0.0 || contact > wanted + cast_tolerance)
            {
                // Callback error: for a safe result the frame is treated as contact at the eye point.
                contact = 0.0;
                _error = true;
            }
            else
            {
                contact = std::min(contact, wanted);
            }
        }

        const bool hit = contact < wanted;
        const double safe = hit ? std::max(0.0, contact - _config.collision_margin) : wanted;

        double limit = _state.collision_limit;
        if (hit && safe < limit)
        {
            // Contact closer than the limit: pull in within the same frame.
            limit = safe;
        }
        else if (std::isfinite(limit))
        {
            // The limit was lowered by contact: it grows smoothly - toward the smaller of the desired and safe lengths.
            const double goal = std::min(wanted, safe);
            if (!(_config.collision_release_halflife > 0.0))
                limit = goal;
            else
                limit += (goal - limit) * (1.0 - std::pow(2.0, -_dt / _config.collision_release_halflife));

            if (std::abs(goal - limit) < collision_snap)
                limit = goal;

            // The limit reached the desired length: the obstacle no longer confines the camera.
            if (limit >= wanted)
                limit = no_limit;
        }

        _state.collision_limit = limit;
        _state.collision_target = safe;

        return std::isfinite(limit) ? limit : wanted;
    }

    // The six channel values for a pose. The yaw is taken nearest to the previous target: the channel makes no extra turns.
    Channels channel_values(const osg::Vec3d& _position, const YawPitch& _look, double _tan_half_fov, const Channels& _previous)
    {
        YawPitch look = _look;
        look[yaw_index] -= two_pi * std::round((look[yaw_index] - _previous[channel_yaw]) / two_pi);

        return Channels{_position[0], _position[1], _position[2], look[yaw_index], look[pitch_index], _tan_half_fov};
    }

    Channels pose_values(const osg::Matrixd& _pose, const YawPitch& _look, double _tan_half_fov)
    {
        const osg::Vec3d position = _pose.getTrans();

        return Channels{position[0], position[1], position[2], _look[yaw_index], _look[pitch_index], _tan_half_fov};
    }

    // The pose ride duration (5.10): by the larger of the time costs for the path and the turn, within the configured bounds.
    // The turn is the larger of the yaw and pitch differences; the yaw difference is already by the shortest way.
    double panel_duration(const CameraConfig& _config, const Channels& _from, const Channels& _to)
    {
        const osg::Vec3d offset(_to[channel_x] - _from[channel_x], _to[channel_y] - _from[channel_y], _to[channel_z] - _from[channel_z]);
        const double turn = std::max(std::abs(_to[channel_yaw] - _from[channel_yaw]), std::abs(_to[channel_pitch] - _from[channel_pitch]));

        const double seconds = std::max(offset.length() / _config.panel_speed, turn / (_config.panel_angular_speed * rad_in_deg));

        return std::clamp(seconds, _config.panel_min_duration, _config.panel_max_duration);
    }

    // The remaining path of a pose ride channel that counts as zero (5.10): one tolerance per unit of measure.
    double panel_tolerance(std::size_t _channel, const CameraConfig& _config)
    {
        if (_channel <= channel_z)
            return _config.panel_position_tolerance;
        if (_channel <= channel_pitch)
            return _config.panel_angle_tolerance;
        return _config.panel_fov_tolerance;
    }

    // The values the pose ride segments start from (5.10): the current channel values while the ride is on; on entry -
    // the last actual pose, with the velocities of the last frame. On the first frame and after teleport() the velocities are zero.
    // On entry the previous targets are the same values: the yaw of a new target is taken nearest to them.
    Channels enter_panel(PanelTransitionState& _panel, const CameraState& _state)
    {
        Channels from;
        for (std::size_t i = 0; i < from.size(); ++i)
            from[i] = _panel.channels[i].value;

        if (!_panel.active)
        {
            from = pose_values(_state.last_pose, _state.last_yaw_pitch, _state.last_tan_half_fov);
            const Channels earlier = pose_values(_state.earlier_pose, _state.earlier_yaw_pitch, _state.earlier_tan_half_fov);
            const bool has_velocity = _state.has_last && _state.has_earlier && _state.last_step > 0.0;

            for (std::size_t i = 0; i < from.size(); ++i)
            {
                // The old target of a finished ride must not block the new segment.
                _panel.channels[i].value = from[i];
                _panel.channels[i].target = from[i];
                _panel.channels[i].velocity = has_velocity ? (from[i] - earlier[i]) / _state.last_step : 0.0;
            }

            _panel.previous_targets = from;
        }

        return from;
    }

    // New targets for all six channels with a common duration: segments start from the current values and velocities.
    void retarget_panel(PanelTransitionState& _panel, const Channels& _targets, double _duration, double _stop_duration,
                        const CameraConfig& _config)
    {
        for (std::size_t i = 0; i < _targets.size(); ++i)
        {
            ScalarTransitionState& channel = _panel.channels[i];

            // On a segment with a moving target the channel velocity is the velocity relative to the target plus the target velocity.
            const double relative = channel.velocity;
            const double share = channel.active ? curve(std::clamp(channel.elapsed / channel.duration, 0.0, 1.0)) : 0.0;
            channel.velocity = relative + _panel.target_velocity[i] * share;
            _panel.target_velocity[i] = 0.0;

            // The remaining path within the tolerance of the channel's unit counts as zero (5.10): the target goes
            // through the angle extraction and may differ from the channel value by rounding. At rest the channel is
            // already at the target; at a nonzero velocity a zero remaining path is a braking segment.
            if (std::abs(_targets[i] - channel.value) <= panel_tolerance(i, _config))
            {
                if (channel.velocity == 0.0)
                {
                    rest(channel, _targets[i]);
                    continue;
                }

                const ScalarTransitionResult result = ScalarTransition::set_target(channel, _targets[i], _stop_duration, no_limit);
                if (result != ScalarTransitionResult::advanced && result != ScalarTransitionResult::completed)
                    channel.velocity = relative;
                continue;
            }

            ScalarTransition::set_target(channel, _targets[i], _duration, no_limit);
        }

        _panel.previous_targets = _targets;
        _panel.segment_duration = _duration;
    }

    // How much is left on the shortest of the active segments; 0 if there are none.
    double remaining_time(const std::array<ScalarTransitionState, PanelTransitionState::channel_count>& _channels)
    {
        double remaining = 0.0;
        for (const ScalarTransitionState& channel : _channels)
        {
            if (!channel.active)
                continue;

            const double left = channel.duration - channel.elapsed;
            remaining = remaining > 0.0 ? std::min(remaining, left) : left;
        }

        return remaining;
    }

    // An upper bound on the camera path length on the stretch from third person to the free camera (section 6).
    double swing_estimate(const CameraState& _state, const CameraConfig& _config, const YawPitch& _look)
    {
        const double arm = arm_length(_config, _state.aim.value);
        const double radius = _state.free_distance.value;
        const double turn = std::abs(wrap_angle(_state.free_yaw.value - _look[0]));
        const double tilt = std::abs(_state.free_pitch.value - _look[1]);

        return std::max(radius, arm) * (turn + tilt) + std::abs(radius - arm) + node_length(_config, _state.aim.value);
    }

    // Starts the next view segment: to the target or to the value 1 if the target lies on the other side of it.
    void start_view_stretch(CameraState& _state, const CameraConfig& _config, const osg::Matrixd& _eyes, const YawPitch& _look)
    {
        const double from = _state.view.value;
        const double goal = _state.view_goal;

        // The value 1 is always the end of a segment.
        double end = goal;
        if (from != third_person && (from < third_person) != (goal < third_person))
            end = third_person;

        // The detour arc belongs to the stretch from first person to third person (5.3).
        const bool stretch = from <= third_person && end <= third_person;

        if (end == from)
        {
            // Braking segment: the target is already reached, velocity is still nonzero.
            // The camera keeps the arc it goes by.
            if (_state.view.velocity != 0.0)
                restart(_state.view, end, _config.view_stop_duration, speed_cap / min_duration(_config));

            return;
        }

        // Every new segment takes a fresh decision; the pending one is taken by latch_arc() later.
        if (stretch)
        {
            _state.arc_stretch = true;
            _state.arc_decided = false;
            _state.arc_enabled = false;
        }
        else
        {
            release_arc(_state);
        }

        // A segment on the stretch from third person to the free camera runs slower than one view_duration:
        // its duration is no less than the path estimate divided by the camera speed on that path.
        double per_unit = _config.view_duration;
        if (from > third_person || end > third_person)
            per_unit = std::max(_config.view_duration, swing_estimate(_state, _config, _look) / _config.free_swing_speed);

        restart(_state.view, end, per_unit * std::abs(end - from), speed_cap / min_duration(_config));

        if (stretch)
            latch_arc(_state, _config, _eyes, _look);
    }

    // Entering the free camera (5.6): the channels take the current camera placement.
    void start_free_camera(CameraState& _state, const CameraConfig& _config, const YawPitch& _look)
    {
        double yaw = _look[0];
        double pitch = _look[1];
        double distance = arm_length(_config, _state.aim.value);

        if (_state.panel.active)
        {
            // The panel drives the camera: its pose is the current placement.
            const osg::Vec3d position(_state.panel.channels[channel_x].value, _state.panel.channels[channel_y].value,
                                      _state.panel.channels[channel_z].value);
            yaw = _state.panel.channels[channel_yaw].value;
            pitch = _state.panel.channels[channel_pitch].value;
            distance = (position - _state.last_eyes.getTrans()).length();
        }

        const ScalarBounds pitch_range = pitch_bounds(_config);
        const ScalarBounds distance_range = distance_bounds(_config);

        rest(_state.free_yaw, yaw);
        rest(_state.free_pitch, std::clamp(pitch, pitch_range.minimum, pitch_range.maximum));
        rest(_state.free_distance, std::clamp(distance, distance_range.minimum, distance_range.maximum));
    }

    void set_view_goal(CameraState& _state, const CameraConfig& _config, double _target, const osg::Matrixd& _eyes, const YawPitch& _look)
    {
        if (!std::isfinite(_target))
            return;

        const double goal = std::clamp(_target, first_person, free_camera);
        const bool changed = goal != _state.view_goal;

        if (changed)
        {
            if (goal == free_camera && _state.view_goal != free_camera)
                start_free_camera(_state, _config, _look);

            _state.view_goal = goal;
        }

        // The segment to the new target starts at once; the next stretch - when the previous one is completed.
        if (_state.view.active && !changed)
            return;
        if (!_state.view.active && _state.view.value == goal)
            return;

        start_view_stretch(_state, _config, _eyes, _look);
    }

    void set_aim_goal(CameraState& _state, const CameraConfig& _config, double _target)
    {
        if (!std::isfinite(_target))
            return;

        const double goal = std::clamp(_target, aim_off, aim_on);
        if (!_state.aim.active && _state.aim.value == goal)
            return;                                 // the target is reached
        if (_state.aim.active && goal == _state.aim.target)
            return;                                 // the same target does not restart the segment

        // The duration follows the direction of motion; at zero remaining path - the braking one.
        const double path = std::abs(goal - _state.aim.value);
        const double per_unit = goal >= _state.aim.value ? _config.aim_in_duration : _config.aim_out_duration;

        restart(_state.aim, goal, path > 0.0 ? per_unit * path : _config.aim_stop_duration, speed_cap / min_duration(_config));
    }

    // Adds the increment to the free camera channel target (5.6).
    void step_free(ScalarTransitionState& _channel, double _delta, double _per_unit, double _stop_duration,
                   std::optional<ScalarBounds> _bounds, bool _wrapped)
    {
        if (_delta == 0.0 || !std::isfinite(_delta))
            return;

        double target = _channel.target + _delta;
        if (_bounds)
            target = std::clamp(target, _bounds->minimum, _bounds->maximum);   // a target that went past the limit stays on the bound

        if (_wrapped)
        {
            // Only the difference is normalized: the angle state itself stays continuous and unwrapped.
            const double difference = target - _channel.value;
            if (std::abs(difference) > pi)
                target = _channel.value + wrap_angle(difference);
        }

        if (target == _channel.target)
            return;

        const double path = std::abs(target - _channel.value);

        restart(_channel, target, path > 0.0 ? _per_unit * path : _stop_duration, speed_cap / _per_unit);
    }

    // The horizontal basis from the free camera yaw (TZ, 6): the look projected onto the floor
    // and its right side. The pitch does not tilt either axis, so the WASD movement stays horizontal.
    void free_camera_basis(double _yaw, osg::Vec3d& _forward, osg::Vec3d& _right)
    {
        const double sin_yaw = std::sin(_yaw);
        const double cos_yaw = std::cos(_yaw);

        _forward = osg::Vec3d(cos_yaw, 0.0, sin_yaw);
        _right = osg::Vec3d(-sin_yaw, 0.0, cos_yaw);
    }

    // Direct movement and turning of the independent free camera (TZ, 1.1): linear motion at the
    // configured speed with no acceleration, no inertia and no lag; the summed direction is
    // normalized, so a diagonal is no faster than one axis. The mouse turns yaw and pitch within
    // the pitch limit; roll is never stored and stays zero.
    void step_free_camera(CameraState& _state, const CameraConfig& _config, const CameraInput& _input, double _dt)
    {
        FreeCameraState& camera = _state.free_camera;

        const double sensitivity = _config.free_camera_mouse_sensitivity;
        camera.yaw += _input.mouse_delta.x * sensitivity;

        const ScalarBounds pitch = free_camera_pitch_bounds(_config);
        camera.pitch = std::clamp(camera.pitch - _input.mouse_delta.y * sensitivity, pitch.minimum, pitch.maximum);

        osg::Vec3d forward;
        osg::Vec3d right;
        free_camera_basis(camera.yaw, forward, right);

        const osg::Vec3d direction(forward * _input.move_forward + right * _input.move_right
                                   + osg::Vec3d(0.0, _input.move_up, 0.0));

        const double length = direction.length();
        if (length > 0.0)
            camera.position += direction * (_config.free_camera_move_speed * _dt / length);
    }

    // Entering the independent free camera (TZ, 1.1): the initial pose is the current actual camera pose; the field
    // of view takes free_camera_fov at once and stays until the exit. The pose ride is cancelled; the character camera
    // keeps its own state and the character itself is not touched.
    void enter_free_camera(CameraState& _state, const CameraConfig& _config, const osg::Matrixd& _eyes, const YawPitch& _look)
    {
        FreeCameraState& camera = _state.free_camera;
        const ScalarBounds pitch = free_camera_pitch_bounds(_config);

        if (_state.has_last)
        {
            camera.position = _state.last_pose.getTrans();
            camera.yaw = _state.last_yaw_pitch[yaw_index];
            camera.pitch = std::clamp(_state.last_yaw_pitch[pitch_index], pitch.minimum, pitch.maximum);
        }
        else
        {
            // Before the first output: the eye pose.
            camera.position = _eyes.getTrans();
            camera.yaw = _look[yaw_index];
            camera.pitch = std::clamp(_look[pitch_index], pitch.minimum, pitch.maximum);
        }

        camera.fovy = _config.free_camera_fov;
        camera.active = true;
        _state.panel.active = false;
        _state.panel.returning_to_character = false;
    }

    // The ride back to the character (TZ, 5.10): an explicit new target - the pose computed from the character states
    // at this moment; after that the target moves by the moving-target rule, without restarting the segments. The
    // segments start from the current values and velocities.
    void start_return(CameraState& _state, const CameraConfig& _config, const osg::Matrixd& _eyes, const YawPitch& _look)
    {
        PanelTransitionState& panel = _state.panel;

        const Channels from = enter_panel(panel, _state);
        const Placement goal = place(_state, _config, _eyes, _look);
        const Channels to = channel_values(goal.position, goal.look, goal.tan_half_fov, panel.previous_targets);

        retarget_panel(panel, to, panel_duration(_config, from, to), _config.panel_stop_duration, _config);

        panel.active = true;
        panel.returning_to_character = true;
        panel.target_pose = goal.pose;
    }

    // Leaving the independent free camera (TZ, 1.1, 5.10): control returns to the character camera by a ride to its
    // pose and field of view, so nothing jumps. From this moment the free camera is closed for input: movement and
    // mouse no longer drive it. The character state is not touched.
    void leave_free_camera(CameraState& _state, const CameraConfig& _config, const osg::Matrixd& _eyes, const YawPitch& _look)
    {
        start_return(_state, _config, _eyes, _look);
        _state.free_camera.active = false;
    }

    // The pose ride inside the free camera ends (TZ, 5.10, 1.1): the reached pose becomes the free camera state.
    // On a cancel by direct input the channels hold the pose reached so far, on a completed ride - the target.
    // The field of view is not touched: it is fixed in the mode. There is no roll to take: it stays zero.
    void absorb_panel_into_free_camera(CameraState& _state, const CameraConfig& _config)
    {
        PanelTransitionState& panel = _state.panel;
        const ScalarBounds pitch = free_camera_pitch_bounds(_config);

        FreeCameraState& camera = _state.free_camera;
        camera.position = osg::Vec3d(panel.channels[channel_x].value, panel.channels[channel_y].value,
                                     panel.channels[channel_z].value);
        camera.yaw = panel.channels[channel_yaw].value;
        camera.pitch = std::clamp(panel.channels[channel_pitch].value, pitch.minimum, pitch.maximum);

        panel.active = false;
        panel.returning_to_character = false;
    }

    void step_panel(CameraState& _state, const CameraConfig& _config, const osg::Matrixd& _eyes, const YawPitch& _look, double _dt)
    {
        PanelTransitionState& panel = _state.panel;

        if (panel.returning_to_character)
        {
            // Moving target (5.10): the character pose is substituted into the segment formula every frame.
            // Segments are not restarted - the start, initial velocity, and duration stay as they were.
            const Placement goal = place(_state, _config, _eyes, _look);
            const Channels targets = channel_values(goal.position, goal.look, goal.tan_half_fov, panel.previous_targets);
            const double remaining = remaining_time(panel.channels);

            for (std::size_t i = 0; i < targets.size(); ++i)
            {
                ScalarTransitionState& channel = panel.channels[i];
                panel.target_velocity[i] = channel.active ? (targets[i] - panel.previous_targets[i]) / _dt : 0.0;

                // The remaining path within the tolerance of the channel's unit counts as zero (5.10).
                if (!channel.active && std::abs(targets[i] - channel.value) > panel_tolerance(i, _config))
                {
                    // The channel already arrived but the target moved: it catches up by the end of the ride.
                    if (remaining > 0.0)
                        ScalarTransition::set_target(channel, targets[i], std::max(remaining, _dt), no_limit);
                    else
                        channel.value = targets[i];
                }

                channel.target = targets[i];
            }

            panel.previous_targets = targets;
            panel.target_pose = goal.pose;
        }

        for (ScalarTransitionState& channel : panel.channels)
            ScalarTransition::update(channel, _dt);
    }

    // The time step for the current segments and spring. New targets are accepted after it.
    void step_time(CameraState& _state, const CameraConfig& _config, const osg::Matrixd& _eyes, const YawPitch& _look, double _dt)
    {
        const osg::Vec3d eyes = _eyes.getTrans();

        // Following: the spring is updated every frame, even when its result is not used.
        if (!_state.spring_started)
        {
            _state.follow_spring = SpringState{eyes, osg::Vec3d(), eyes};
            _state.spring_started = true;
        }
        step_spring(_state.follow_spring, eyes, _dt, _config.follow_position_halflife);

        // A ride to a GUI pose holds the character camera: its channels keep their values and targets until the ride is over.
        if (_state.panel.active && !_state.panel.returning_to_character)
        {
            step_panel(_state, _config, _eyes, _look, _dt);
            return;
        }

        ScalarTransition::update(_state.view, _dt, ScalarBounds{first_person, free_camera});
        ScalarTransition::update(_state.aim, _dt, ScalarBounds{aim_off, aim_on});
        ScalarTransition::update(_state.free_yaw, _dt);
        ScalarTransition::update(_state.free_pitch, _dt, pitch_bounds(_config));
        ScalarTransition::update(_state.free_distance, _dt, distance_bounds(_config));

        // The view segment is over: so is the detour arc decision taken for it.
        if (!_state.view.active)
            release_arc(_state);

        // The range may have changed with the configuration or a snapshot.
        rest_within(_state.free_pitch, pitch_bounds(_config));
        rest_within(_state.free_distance, distance_bounds(_config));

        // The ride back to the character (5.10): the character camera keeps its own transitions, and the ride target is
        // its pose, recomputed every frame. Leaving the free camera toward another view is one motion, not a ride to the
        // previous pose followed by the view transition.
        if (_state.panel.active)
            step_panel(_state, _config, _eyes, _look, _dt);
    }

    // New targets: they affect the output from the next frame.
    void accept_targets(CameraState& _state, const CameraConfig& _config, const osg::Matrixd& _eyes, const YawPitch& _look,
                        const CameraInput& _input)
    {
        set_view_goal(_state, _config, _input.view_target, _eyes, _look);
        set_aim_goal(_state, _config, _input.aim_target);

        // The independent free camera mode is separated from the character camera: the orbit
        // channel increments do not act while it is on.
        if (_state.free_camera.active)
            return;

        // The orbit camera channel increments act while the view target is the orbit camera or view is above 1.
        if (_state.view_goal != free_camera && !(_state.view.value > third_person))
            return;

        step_free(_state.free_yaw, _input.free_yaw_delta, _config.free_turn_duration, _config.free_yaw_stop_duration, std::nullopt, true);
        step_free(_state.free_pitch, _input.free_pitch_delta, _config.free_turn_duration, _config.free_pitch_stop_duration, pitch_bounds(_config), false);
        step_free(_state.free_distance, _input.free_distance_delta, _config.free_zoom_duration, _config.free_distance_stop_duration, distance_bounds(_config), false);
    }

    // A transition is running: a segment of the current mode is active - the six channels of a pose ride, or view, aim,
    // and, on the free camera stretch, its channels.
    bool moving(const CameraState& _state)
    {
        if (_state.panel.active)
            return any_active(_state.panel.channels);

        if (_state.free_camera.active)
            return false;                      // the free camera moves directly: no segments run in it

        return _state.view.active || _state.aim.active
            || (_state.view.value > third_person
                && (_state.free_yaw.active || _state.free_pitch.active || _state.free_distance.active));
    }

    // The frame output from the state. Besides a zero-step frame it updates the offset limit and the hide-body flag.
    CameraOutput evaluate(CameraState& _state, const CameraConfig& _config, const osg::Matrixd& _eyes, const YawPitch& _look,
                          double _dt, const CollisionCast& _cast, bool _changes, YawPitch& _angles, double& _tan_half_fov)
    {
        CameraOutput output;
        output.weapon_fov = _config.weapon_fov;

        const osg::Vec3d eyes = _eyes.getTrans();
        osg::Vec3d position;
        osg::Vec3d unaimed;               // the same position without the shift to the sight point (F-5)
        _angles = _state.last_yaw_pitch;

        if (_state.panel.active)
        {
            // The pose ride drives the camera; obstacles are not checked.
            const PanelTransitionState& panel = _state.panel;
            const bool riding = any_active(panel.channels);

            // The field of view of the ride target: free_camera_fov. Inside the independent free camera it is the
            // value fixed at entry, and the ride does not change it.
            const double fovy = _state.free_camera.active ? _state.free_camera.fovy : _config.free_camera_fov;

            if (panel.returning_to_character && !riding)
            {
                // The last frame of the return: the target pose itself is output - bit-for-bit equal to the state solver's output.
                const Placement goal = place(_state, _config, _eyes, _look);

                if (_changes)
                {
                    _state.panel.active = false;
                    _state.panel.returning_to_character = false;
                }

                output.pose = goal.pose;
                output.fovy = fov_from_tangent(goal.tan_half_fov);
                output.sensitivity = sensitivity_of(_state, _config, goal.tan_half_fov);
                _tan_half_fov = goal.tan_half_fov;
                _angles = goal.look;
            }
            else if (!riding)
            {
                // The trip to the given pose is over: that pose itself is output, with the fixed field of view.
                output.pose = panel.target_pose;
                output.fovy = fovy;
                output.sensitivity = 1.0;
                _tan_half_fov = std::tan(fovy * 0.5 * rad_in_deg);
                _angles = YawPitch{panel.channels[channel_yaw].value, panel.channels[channel_pitch].value};
            }
            else
            {
                // The position changes along a straight line in world coordinates, the orientation - by yaw and pitch.
                const ScalarTransitionState* const channel = panel.channels.data();

                output.pose = cameraPoseFromYawPitch(osg::Vec3d(channel[channel_x].value, channel[channel_y].value,
                                                                channel[channel_z].value),
                                        channel[channel_yaw].value, channel[channel_pitch].value);
                output.fovy = _state.free_camera.active ? fovy : fov_from_tangent(channel[channel_tan].value);
                output.sensitivity = 1.0;
                _tan_half_fov = channel[channel_tan].value;
                _angles = YawPitch{channel[channel_yaw].value, channel[channel_pitch].value};
            }

            position = output.pose.getTrans();
            unaimed = position;
        }
        else if (_state.free_camera.active)
        {
            // The independent free camera (TZ, 1.1): the pose is built from the state directly.
            // Roll is always zero, the field of view is fixed, obstacles are not checked.
            const FreeCameraState& camera = _state.free_camera;

            output.pose = cameraPoseFromYawPitch(camera.position, camera.yaw, camera.pitch);
            output.fovy = camera.fovy;
            output.sensitivity = 1.0;
            _tan_half_fov = std::tan(camera.fovy * 0.5 * rad_in_deg);
            _angles = YawPitch{camera.yaw, camera.pitch};
            position = output.pose.getTrans();
            unaimed = position;
        }
        else
        {
            const Placement placement = place(_state, _config, _eyes, _look);
            const osg::Vec3d offset = placement.position - eyes;
            const double wanted = offset.length();

            // The actual offset does not exceed the limit; on a zero-step frame the limit does not change.
            double limit = _state.collision_limit;
            if (_changes)
                limit = resolve_collision(_state, _config, _cast, eyes, placement.position, _dt, output.collision_error);
            else if (!(limit < wanted))
                limit = wanted;

            position = limit < wanted ? eyes + offset * (limit / wanted) : placement.position;

            // The shift to the sight point (F-5) is not a departure from the eye point: the body hides by the
            // distance from the same placement without it.
            unaimed = limit < wanted ? eyes + (placement.position_unaimed - eyes) * (limit / wanted) : placement.position_unaimed;

            output.pose = placement.pose;
            output.pose.setTrans(position);
            output.fovy = fov_from_tangent(placement.tan_half_fov);
            output.sensitivity = sensitivity_of(_state, _config, placement.tan_half_fov);
            _tan_half_fov = placement.tan_half_fov;
            _angles = placement.look;
        }

        output.moving = moving(_state);

        // Hiding the body (5.9): two thresholds keep visibility from flickering.
        // The independent free camera is separated from the character: the frozen character is shown.
        if (_state.free_camera.active)
            output.hide_body = false;
        else
        {
            const double distance = (unaimed - eyes).length();
            if (_changes)
            {
                if (distance < _config.hide_body_on_distance)
                    _state.hide_body = true;
                else if (distance > _config.hide_body_off_distance)
                    _state.hide_body = false;
            }
            output.hide_body = _state.hide_body;
        }

        return output;
    }

    // The fingerprint of a configuration (TZ, section 7): FNV-1a over the configuration as a sequence of
    // 64-bit words. Every field is a double or a three-component vector of doubles, so the object carries no
    // padding; the assertions guard it - a field of another type needs its own handling here. A zero is
    // normalized first, so -0.0 and 0.0 are one setting.
    constexpr std::size_t    config_double_count = 50;      // 41 doubles and three vectors of three doubles
    static_assert(sizeof(osg::Vec3d) == 3 * sizeof(double), "osg::Vec3d is expected to be three doubles");
    static_assert(sizeof(CameraConfig) == config_double_count * sizeof(double),
                  "CameraConfig is expected to consist of doubles and vectors of doubles; update config_double_count for a new field");

    std::uint64_t fingerprint_of(const CameraConfig& _config)
    {
        std::array<double, config_double_count> words {};
        static_assert(sizeof(words) == sizeof(CameraConfig));
        std::memcpy(words.data(), &_config, sizeof(words));

        std::uint64_t hash = 1469598103934665603ull;
        for (const double word : words)
        {
            const double normalized = word + 0.0;           // -0.0 becomes +0.0; NaN is rejected by validate()
            std::uint64_t bits = 0;
            std::memcpy(&bits, &normalized, sizeof(bits));

            for (int shift = 0; shift < 64; shift += 8)
            {
                hash ^= (bits >> shift) & 0xffu;
                hash *= 1099511628211ull;
            }
        }

        return hash;
    }

    }

    // Detour arc side from the azimuth rule (TZ, 5.3). See CameraRig.h.
    int select_arc_side(const osg::Vec3d& _look_dir, const osg::Vec3d& _path_dir)
    {
        // The side is the sign of the Y component of the cross product; parallel
        // directions carry no lateral signal and keep the stable side (+1).
        const double cross_y = _look_dir[2] * _path_dir[0] - _look_dir[0] * _path_dir[2];
        return cross_y >= 0.0 ? 1 : -1;
    }


    std::expected<void, ConfigError> CameraConfig::validate() const
    {
        const auto fail = [](const char* _field, const char* _reason) -> std::expected<void, ConfigError>
            {
                return std::unexpected(ConfigError{_field, _reason});
            };

        struct Field
        {
            double          value;
            const char*     name;
        };

        // Durations, speeds, radii, margins, and the remaining-path tolerances of the pose ride:
        // they serve as divisors or physical constraints.
        const Field positive[] = {
            {view_duration, "view_duration"},
            {view_stop_duration, "view_stop_duration"},
            {aim_in_duration, "aim_in_duration"},
            {aim_out_duration, "aim_out_duration"},
            {aim_stop_duration, "aim_stop_duration"},
            {free_turn_duration, "free_turn_duration"},
            {free_zoom_duration, "free_zoom_duration"},
            {free_yaw_stop_duration, "free_yaw_stop_duration"},
            {free_pitch_stop_duration, "free_pitch_stop_duration"},
            {free_distance_stop_duration, "free_distance_stop_duration"},
            {free_swing_speed, "free_swing_speed"},
            {free_camera_move_speed, "free_camera_move_speed"},
            {collision_radius, "collision_radius"},
            {panel_speed, "panel_speed"},
            {panel_angular_speed, "panel_angular_speed"},
            {panel_min_duration, "panel_min_duration"},
            {panel_max_duration, "panel_max_duration"},
            {panel_stop_duration, "panel_stop_duration"},
            {panel_position_tolerance, "panel_position_tolerance"},
            {panel_angle_tolerance, "panel_angle_tolerance"},
            {panel_fov_tolerance, "panel_fov_tolerance"},
            {max_dt, "max_dt"},
        };
        for (const Field& field : positive)
        {
            if (!(std::isfinite(field.value) && field.value > 0.0))
                return fail(field.name, "must be finite and positive");
        }

        // Halflife times, the margin and the mouse sensitivity may be zero: this disables the
        // corresponding smoothing or the mouse rotation.
        const Field nonnegative[] = {
            {follow_position_halflife, "follow_position_halflife"},
            {collision_release_halflife, "collision_release_halflife"},
            {collision_margin, "collision_margin"},
            {free_camera_mouse_sensitivity, "free_camera_mouse_sensitivity"},
        };
        for (const Field& field : nonnegative)
        {
            if (!(std::isfinite(field.value) && field.value >= 0.0))
                return fail(field.name, "must be finite and not negative");
        }

        const Field finite[] = {
            {arm_length, "arm_length"},
            {arm_length_aim, "arm_length_aim"},
            {shoulder[0], "shoulder"},
            {shoulder[1], "shoulder"},
            {shoulder[2], "shoulder"},
            {shoulder_aim[0], "shoulder_aim"},
            {shoulder_aim[1], "shoulder_aim"},
            {shoulder_aim[2], "shoulder_aim"},
            {eye_offset_aim[0], "eye_offset_aim"},
            {eye_offset_aim[1], "eye_offset_aim"},
            {eye_offset_aim[2], "eye_offset_aim"},
            {hide_body_on_distance, "hide_body_on_distance"},
            {hide_body_off_distance, "hide_body_off_distance"},
        };
        for (const Field& field : finite)
        {
            if (!std::isfinite(field.value))
                return fail(field.name, "must be finite");
        }

        const Field degrees[] = {
            {fov_first, "fov_first"},
            {fov_first_aim, "fov_first_aim"},
            {fov_third, "fov_third"},
            {fov_third_aim, "fov_third_aim"},
            {fov_free, "fov_free"},
            {free_camera_fov, "free_camera_fov"},
            {weapon_fov, "weapon_fov"},
        };
        for (const Field& field : degrees)
        {
            if (!(field.value > 0.0 && field.value < 180.0))
                return fail(field.name, "must be between 0 and 180 degrees");
        }

        if (!(collision_margin <= collision_radius))
            return fail("collision_margin", "must not exceed collision_radius");
        if (!(free_pitch_limit > 0.0 && free_pitch_limit < 90.0))
            return fail("free_pitch_limit", "must be between 0 and 90 degrees");
        if (!(free_camera_pitch_limit > 0.0 && free_camera_pitch_limit < 90.0))
            return fail("free_camera_pitch_limit", "must be between 0 and 90 degrees");
        if (!(free_min_distance > 0.0 && free_min_distance <= free_max_distance))
            return fail("free_min_distance", "must be positive and not greater than free_max_distance");
        if (!(panel_min_duration <= panel_max_duration))
            return fail("panel_min_duration", "must not be greater than panel_max_duration");
        if (!(hide_body_on_distance < hide_body_off_distance))
            return fail("hide_body_off_distance", "must be greater than hide_body_on_distance");

        return {};
    }

    CameraRig::CameraRig(const CameraConfig& _config)
        : config_(_config)
        , config_fingerprint_(fingerprint_of(_config))
    {
        // The start is third person without aiming, without motion.
        rest(state_.view, third_person);
        state_.view_goal = third_person;
    }

    std::expected<CameraRig, ConfigError> CameraRig::create(const CameraConfig& _config)
    {
        const std::expected<void, ConfigError> valid = _config.validate();
        if (!valid)
            return std::unexpected(valid.error());

        return CameraRig(_config);
    }

    CameraOutput CameraRig::update(const CameraInput& _input)
    {
        CameraOutput output = output_;
        output.collision_error = false;
        output.input_error = false;

        // Invalid time step or head pose: the state is not changed, the output repeats the previous one.
        if (!std::isfinite(_input.dt) || _input.dt < 0.0 || !finite_matrix(_input.eyes))
        {
            output.input_error = true;
            output_ = output;

            return output;
        }

        const double dt = std::min(_input.dt, config_.max_dt);
        CameraState& state = state_;
        const bool changes = dt > 0.0;

        // The look angles (5.7): only the yaw and pitch of the head pose, from its forward row; the yaw is continuous
        // relative to the previous frame's one. The roll of the head pose is dropped.
        const YawPitch look = yawPitchFromLook(_input.eyes, state.previous_pose_yaw_pitch[yaw_index]);

        if (changes)
        {
            // The independent free camera mode (TZ, 1.1): the entry takes the current actual camera
            // pose; the exit returns control to the character camera. Neither touches the character.
            if (_input.free_camera != state.free_camera.active)
            {
                if (_input.free_camera)
                    enter_free_camera(state, config_, _input.eyes, look);
                else
                    leave_free_camera(state, config_, _input.eyes, look);
            }

            if (state.free_camera.active && state.panel.active)
            {
                // Direct input during the pose ride: the ride is cancelled and the camera continues
                // from the pose it had reached - the movement is not held up by the ride (TZ, 1.1, 5.10).
                const bool riding = _input.move_forward != 0.0 || _input.move_right != 0.0
                    || _input.move_up != 0.0 || _input.mouse_delta.x != 0.0 || _input.mouse_delta.y != 0.0;
                if (riding)
                    absorb_panel_into_free_camera(state, config_);
            }

            // The pending detour arc decision of the running view segment (5.3): the camera pose of the previous frame.
            latch_arc(state, config_, _input.eyes, look);

            step_time(state, config_, _input.eyes, look, dt);

            if (state.free_camera.active)
            {
                step_free_camera(state, config_, _input, dt);

                // The ride ended on its own: its target pose becomes the free camera state (TZ, 5.10).
                if (state.panel.active && !any_active(state.panel.channels))
                    absorb_panel_into_free_camera(state, config_);
            }
        }

        YawPitch angles {};
        double tan_half_fov = 0.0;
        output = evaluate(state, config_, _input.eyes, look, dt, _input.cast, changes, angles, tan_half_fov);

        if (changes)
        {
            // The actual output is remembered: pose ride segments start from it, and their velocities come
            // from the difference of two frames.
            state.earlier_pose = state.last_pose;
            state.earlier_yaw_pitch = state.last_yaw_pitch;
            state.earlier_tan_half_fov = state.last_tan_half_fov;
            state.has_earlier = state.has_last;

            state.last_pose = output.pose;
            state.last_yaw_pitch = angles;
            state.last_tan_half_fov = tan_half_fov;
            state.has_last = true;
            state.last_eyes = _input.eyes;
            state.last_step = dt;
            state.previous_pose_yaw_pitch = look;

            accept_targets(state, config_, _input.eyes, look, _input);

            // Targets are accepted: in the frame where one view segment ended and the next started, the transition continues.
            output.moving = moving(state);
        }

        output_ = output;

        return output;
    }

    void CameraRig::set_panel_target(const osg::Matrixd& _pose)
    {
        if (!finite_matrix(_pose))
            return;

        CameraState& state = state_;
        PanelTransitionState& panel = state.panel;
        const Channels from = enter_panel(panel, state);

        // The target angles (5.10): from the forward row of the pose, the yaw by the shortest way from the start one.
        // The roll of the pose is dropped. Inside the independent free camera the target is a free camera pose:
        // its pitch stays within the free camera limit.
        YawPitch target = yawPitchFromLook(_pose, from[channel_yaw]);
        if (state.free_camera.active)
        {
            const ScalarBounds pitch = free_camera_pitch_bounds(config_);
            target[pitch_index] = std::clamp(target[pitch_index], pitch.minimum, pitch.maximum);
        }

        // The target field of view is free_camera_fov (5.10). Inside the free camera it is the value fixed at entry:
        // the ride does not change it.
        const double fovy = state.free_camera.active ? state.free_camera.fovy : config_.free_camera_fov;
        const osg::Vec3d position = _pose.getTrans();
        const Channels to{position[0], position[1], position[2], target[yaw_index], target[pitch_index],
                          std::tan(fovy * 0.5 * rad_in_deg)};

        retarget_panel(panel, to, panel_duration(config_, from, to), config_.panel_stop_duration, config_);

        // The target pose is the two-angle one: the position of the given pose, its yaw and the limited pitch.
        panel.target_pose = cameraPoseFromYawPitch(position, target[yaw_index], target[pitch_index]);
        panel.active = true;
        panel.returning_to_character = false;
    }

    void CameraRig::follow(double _view, double _aim)
    {
        CameraState& state = state_;
        PanelTransitionState& panel = state.panel;
        const YawPitch look = state.previous_pose_yaw_pitch;

        // The view and aim targets change at once, but while the pose ride is running their values do not replace its pose.
        set_view_goal(state, config_, _view, state.last_eyes, look);
        set_aim_goal(state, config_, _aim);

        if (panel.active && panel.returning_to_character)
            return;                                         // the ride back is already going
        if (!panel.active && !state.free_camera.active)
            return;

        // Return to the character (5.10). The independent free camera is closed from this moment: input no longer
        // drives it, and the ride carries the camera to the pose and field of view of the character camera.
        start_return(state, config_, state.last_eyes, look);
        state.free_camera.active = false;
    }

    void CameraRig::teleport(const osg::Matrixd& _eyes)
    {
        if (!finite_matrix(_eyes))
            return;

        CameraState& state = state_;

        // All segments complete with zero velocity; targets are kept and bounded by the ranges.
        state.view_goal = std::clamp(state.view_goal, first_person, free_camera);
        rest(state.view, state.view_goal);
        rest(state.aim, std::clamp(state.aim.target, aim_off, aim_on));

        const ScalarBounds pitch_range = pitch_bounds(config_);
        const ScalarBounds distance_range = distance_bounds(config_);
        rest(state.free_yaw, state.free_yaw.target);
        rest(state.free_pitch, std::clamp(state.free_pitch.target, pitch_range.minimum, pitch_range.maximum));
        rest(state.free_distance, std::clamp(state.free_distance.target, distance_range.minimum, distance_range.maximum));
        release_arc(state);

        // The panel mode is cancelled, except for the independent free camera: it is detached from the
        // character (TZ, 1.1), so its pose ride goes on - cancelling it would snap the camera back to
        // the pose before the ride.
        if (!state.free_camera.active)
        {
            state.panel.active = false;
            state.panel.returning_to_character = false;
        }

        // The spring led point - exactly at the new eye point, velocity zero.
        const osg::Vec3d eyes = _eyes.getTrans();
        state.follow_spring = SpringState{eyes, osg::Vec3d(), eyes};
        state.spring_started = true;
        state.last_eyes = _eyes;
        state.previous_pose_yaw_pitch = yawPitchFromLook(_eyes, state.previous_pose_yaw_pitch[yaw_index]);

        // The output is built from the saved targets and the new head pose. The offset limit is reset to the desired length
        // of the current view: the collision check itself runs in the next update().
        state.collision_limit = no_limit;
        state.collision_target = no_limit;

        YawPitch angles {};
        double tan_half_fov = 0.0;
        output_ = evaluate(state, config_, _eyes, state.previous_pose_yaw_pitch, 0.0, CollisionCast(), true, angles, tan_half_fov);

        // Hiding the body is recomputed at once from the new target pose; the independent free
        // camera keeps showing the frozen character.
        if (state.free_camera.active)
            output_.hide_body = false;
        else
        {
            state.hide_body = (output_.pose.getTrans() - eyes).length() < config_.hide_body_on_distance;
            output_.hide_body = state.hide_body;
        }

        state.last_pose = output_.pose;
        state.last_yaw_pitch = angles;
        state.last_tan_half_fov = tan_half_fov;
        state.has_last = true;

        // The velocities for the next panel entry are undefined.
        state.has_earlier = false;
    }

    std::expected<void, ConfigError> CameraRig::set_config(const CameraConfig& _config)
    {
        const std::expected<void, ConfigError> valid = _config.validate();
        if (!valid)
            return valid;

        config_ = _config;
        config_fingerprint_ = fingerprint_of(config_);

        // A channel outside the new range: an inactive one stops at the nearest bound at once,
        // an active one - in the next update(), by the crossing rule.
        rest_within(state_.free_pitch, pitch_bounds(config_));
        rest_within(state_.free_distance, distance_bounds(config_));

        // The free camera pitch stays within the new limit. Its field of view does not: free_camera_fov is taken at
        // entry, so the new value applies from the next entry into the mode (TZ, 1.1).
        const ScalarBounds camera_pitch = free_camera_pitch_bounds(config_);
        state_.free_camera.pitch = std::clamp(state_.free_camera.pitch, camera_pitch.minimum, camera_pitch.maximum);

        return {};
    }

    CameraOutput CameraRig::state() const
    {
        return output_;
    }

    CameraState CameraRig::save() const
    {
        // The copy names the configuration it was taken under: restore() refuses a snapshot of another one.
        CameraState state = state_;
        state.config_fingerprint = config_fingerprint_;
        return state;
    }

    std::expected<void, RestoreError> CameraRig::restore(const CameraState& _state)
    {
        if (_state.version != CameraState::current_version)
            return std::unexpected(RestoreError::version);
        if (_state.config_fingerprint != config_fingerprint_)
            return std::unexpected(RestoreError::config);

        // Segments are not recomputed and velocities are not zeroed: the output is rebuilt from the restored state.
        state_ = _state;

        YawPitch angles {};
        double tan_half_fov = 0.0;
        output_ = evaluate(state_, config_, state_.last_eyes, state_.previous_pose_yaw_pitch, 0.0, CollisionCast(), false, angles, tan_half_fov);

        return {};
    }

}   // namespace character
