#ifndef SCALAR_TRANSITION__H_
#define SCALAR_TRANSITION__H_

#include <optional>

namespace character
{
    // State of one scalar channel: the quantity travels to the target along a segment, preserving velocity.
    // A plain copyable structure without hidden clocks or global state: it can be saved
    // and restored in the middle of a segment.
    struct ScalarTransitionState
    {
        double value{};
        double velocity{};           // in quantity units per second
        double target{};
        double start_value{};        // value at the start of the current segment
        double start_velocity{};     // velocity at the start of the current segment, already capped
        double duration{};           // s
        double elapsed{};            // s
        bool active{};
    };

    // Channel range. Passed to the solver at every update(): the solver itself knows nothing about channel ranges.
    struct ScalarBounds
    {
        double minimum;
        double maximum;
    };

    enum class ScalarTransitionResult
    {
        unchanged,      // nothing to do: no active segment, the target is the same, or the time step is zero
        advanced,       // the segment was started or advanced
        completed,      // the segment was completed: the value equals the target exactly, velocity is zero
        boundary_hit,   // the trajectory reached the range boundary for the first time inside the step
        invalid_input   // invalid input; state was not changed
    };

    // Solver of one scalar quantity (TZ, 5.4.1). Knows nothing about the camera, character, or raylib:
    // the segment duration and the initial speed cap are chosen by the calling code.
    class ScalarTransition
    {
    public:
        // New target. A target equal to the already installed one does not restart the segment. The segment starts
        // from the current value and velocity; the initial velocity is capped by _max_initial_speed.
        // If the target coincides with the value at zero velocity, the segment completes at once; at nonzero
        // velocity a positive braking duration is needed.
        static ScalarTransitionResult  set_target(ScalarTransitionState& _state, double _target, double _duration, double _max_initial_speed);

        // Time step. For a bounded channel the whole continuous trajectory over the step is checked:
        // at the first crossing of the boundary the value stops exactly on it, and the rest of the step is discarded.
        // A target outside the range is clamped first. The target may move: the calling code
        // updates it before the call, and the formulas give motion relative to the current target.
        static ScalarTransitionResult  update(ScalarTransitionState& _state, double _dt, std::optional<ScalarBounds> _bounds = std::nullopt);
    };

}   // namespace character


#endif
