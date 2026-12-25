#include "StdAfx.h"
#include "ScalarTransition.h"

namespace character
{
    namespace
    {

    // Accuracy of finding the boundary crossing moment: half the interval after this many bisections.
    constexpr int       bisection_steps = 60;

    // The path share closer to which the segment is considered completed: time steps are summed with rounding
    // error, and the accumulated time may fall short of the duration by a few ulp.
    constexpr double    completion_epsilon = 1e-9;

    // The segment basis functions: h gives the path to the target, g - motion along the initial velocity.
    double h(double _s)
    {
        return _s * _s * (3.0 - 2.0 * _s);
    }

    double g(double _s)
    {
        return _s * (1.0 - _s) * (1.0 - _s);
    }

    double h_derivative(double _s)
    {
        return 6.0 * _s * (1.0 - _s);
    }

    double g_derivative(double _s)
    {
        return (1.0 - _s) * (1.0 - 3.0 * _s);
    }

    bool finite_state(const ScalarTransitionState& _state)
    {
        return std::isfinite(_state.value) && std::isfinite(_state.velocity) && std::isfinite(_state.target)
            && std::isfinite(_state.start_value) && std::isfinite(_state.start_velocity)
            && std::isfinite(_state.duration) && std::isfinite(_state.elapsed);
    }

    // Completes the channel: the value equals the target, velocity is zero.
    ScalarTransitionResult complete(ScalarTransitionState& _state, double _target)
    {
        _state.target = _target;
        _state.value = _target;
        _state.velocity = 0.0;
        _state.elapsed = _state.duration;
        _state.active = false;
        return ScalarTransitionResult::completed;
    }

    // The value and velocity on the segment at path share _s.
    double value_at(const ScalarTransitionState& _state, double _s)
    {
        return _state.start_value + (_state.target - _state.start_value) * h(_s) + _state.duration * _state.start_velocity * g(_s);
    }

    double velocity_at(const ScalarTransitionState& _state, double _s)
    {
        return ((_state.target - _state.start_value) * h_derivative(_s) + _state.duration * _state.start_velocity * g_derivative(_s)) / _state.duration;
    }

    // The path share on the monotone segment [_from, _to] where the trajectory equals the bound _bound.
    double bisect(const ScalarTransitionState& _state, double _from, double _to, double _bound)
    {
        double low = _from;
        double high = _to;
        const bool rising = value_at(_state, _to) >= value_at(_state, _from);

        for (int i = 0; i < bisection_steps; ++i)
        {
            const double middle = 0.5 * (low + high);
            const bool beyond = rising ? value_at(_state, middle) > _bound : value_at(_state, middle) < _bound;

            if (beyond)
                high = middle;
            else
                low = middle;
        }

        return low;
    }

    struct Crossing
    {
        double          at;         // path share where the trajectory first leaves the range
        double          bound;      // the bound it reached
    };

    // The first boundary crossing on the path stretch from _from to _to. The trajectory derivative is a
    // quadratic; its roots inside the stretch divide it into monotone parts, so leaving the bound
    // is visible at the ends of each part. This also catches a way out with a return inside within one frame.
    std::optional<Crossing> crossing(const ScalarTransitionState& _state, double _from, double _to, const ScalarBounds& _bounds)
    {
        const double start_value = value_at(_state, _from);
        if (start_value > _bounds.maximum)
            return Crossing{_from, _bounds.maximum};
        if (start_value < _bounds.minimum)
            return Crossing{_from, _bounds.minimum};

        const double path = _state.target - _state.start_value;
        const double push = _state.duration * _state.start_velocity;

        std::array<double, 4> points {_from, _to, 0.0, 0.0};
        std::size_t count = 2;

        const double quadratic = 3.0 * push - 6.0 * path;
        const double linear = 6.0 * path - 4.0 * push;
        if (std::abs(quadratic) < 1e-300)
        {
            if (linear != 0.0)
                points[count++] = -push / linear;
        }
        else
        {
            const double discriminant = linear * linear - 4.0 * quadratic * push;
            if (discriminant >= 0.0)
            {
                const double root = std::sqrt(discriminant);
                points[count++] = (-linear - root) / (2.0 * quadratic);
                points[count++] = (-linear + root) / (2.0 * quadratic);
            }
        }

        std::sort(points.begin(), points.begin() + static_cast<std::ptrdiff_t>(count));

        for (std::size_t i = 0; i + 1 < count; ++i)
        {
            const double from = std::max(points[i], _from);
            const double to = std::min(points[i + 1], _to);
            if (!(to > from))
                continue;

            const double start = value_at(_state, from);
            const double end = value_at(_state, to);
            const bool rising = end >= start;

            if (rising && end > _bounds.maximum)
                return Crossing{bisect(_state, from, to, _bounds.maximum), _bounds.maximum};
            if (!rising && end < _bounds.minimum)
                return Crossing{bisect(_state, from, to, _bounds.minimum), _bounds.minimum};
        }

        return std::nullopt;
    }

    }

    ScalarTransitionResult ScalarTransition::set_target(ScalarTransitionState& _state, double _target, double _duration, double _max_initial_speed)
    {
        if (!finite_state(_state) || !std::isfinite(_target) || !std::isfinite(_duration) || std::isnan(_max_initial_speed))
            return ScalarTransitionResult::invalid_input;
        if (!(_duration > 0.0) || !(_max_initial_speed >= 0.0))
            return ScalarTransitionResult::invalid_input;

        if (_target == _state.target)
            return ScalarTransitionResult::unchanged;

        if (_target == _state.value && _state.velocity == 0.0)
            return complete(_state, _target);

        _state.start_value = _state.value;
        _state.start_velocity = std::clamp(_state.velocity, -_max_initial_speed, _max_initial_speed);
        _state.target = _target;
        _state.duration = _duration;
        _state.elapsed = 0.0;
        _state.active = true;
        return ScalarTransitionResult::advanced;
    }

    ScalarTransitionResult ScalarTransition::update(ScalarTransitionState& _state, double _dt, std::optional<ScalarBounds> _bounds)
    {
        if (!std::isfinite(_dt))
            return ScalarTransitionResult::invalid_input;
        if (_dt == 0.0)
            return ScalarTransitionResult::unchanged;
        if (!(_dt > 0.0) || !finite_state(_state))
            return ScalarTransitionResult::invalid_input;
        if (_bounds && (!std::isfinite(_bounds->minimum) || !std::isfinite(_bounds->maximum) || _bounds->minimum > _bounds->maximum))
            return ScalarTransitionResult::invalid_input;
        if (!_state.active)
            return ScalarTransitionResult::unchanged;
        if (!(_state.duration > 0.0))
            return ScalarTransitionResult::invalid_input;

        // A target outside the range is clamped to the range.
        if (_bounds)
            _state.target = std::clamp(_state.target, _bounds->minimum, _bounds->maximum);

        const double from = std::clamp(_state.elapsed / _state.duration, 0.0, 1.0);
        const double elapsed = std::min(_state.elapsed + _dt, _state.duration);
        double to = elapsed / _state.duration;
        if (to >= 1.0 - completion_epsilon)
            to = 1.0;                     // the segment end, short of a few ulp of time

        // The first boundary crossing inside the step: the value stops exactly on it,
        // velocity is zero, and the rest of the step for this channel is discarded.
        if (_bounds)
        {
            const std::optional<Crossing> hit = crossing(_state, from, to, *_bounds);
            if (hit)
            {
                _state.value = hit->bound;
                _state.velocity = 0.0;
                _state.elapsed = hit->at * _state.duration;
                _state.active = false;
                return ScalarTransitionResult::boundary_hit;
            }
        }

        if (to >= 1.0)
        {
            _state.value = _state.target;
            _state.velocity = 0.0;
            _state.elapsed = _state.duration;
            _state.active = false;
            return ScalarTransitionResult::completed;
        }

        _state.elapsed = elapsed;
        _state.value = value_at(_state, to);
        _state.velocity = velocity_at(_state, to);
        return ScalarTransitionResult::advanced;
    }

}   // namespace character
