#ifndef CAMERA_ANGLES__H_
#define CAMERA_ANGLES__H_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>

#include <osg/Matrixd>
#include <osg/Vec3d>

#include <osg/mathCompat.h>

namespace character
{
    // Camera angles (TZ, 5.7 and R-14). The camera model has exactly two angular degrees of
    // freedom, yaw and pitch. Roll is not stored, not passed between states, not blended in
    // transitions and cannot be set by the mouse or the GUI. Effects of the camera layer (shake,
    // weapon inertia) are added to the solver output outside of it and never reach these functions.
    //
    // Convention of mathCompat.h: X - forward, Y - up, Z - right; the camera axes are the first
    // three rows of the pose matrix; zero orientation looks along +X with +Y up. A positive yaw
    // turns the look direction from +X toward +Z, a positive pitch lifts it toward +Y.
    // All angles here are radians. mathCompat.h takes and returns degrees, so the conversion
    // stays inside these functions: the solver channels keep radians.
    //
    // The general three-angle functions of mathCompat.h (matrixFromEuler() with roll,
    // eulerFromMatrix(), eulerDegFromMatrixPrev()) are meant for the skeleton. The camera does
    // not use their decomposition: a look matrix gives up only its forward row.

    // Yaw and pitch of a camera orientation, radians: [yaw_index] - yaw (continuous, unwrapped),
    // [pitch_index] - pitch.
    using YawPitch = std::array<double, 2>;

    constexpr std::size_t   yaw_index = 0;
    constexpr std::size_t   pitch_index = 1;

    // The horizontal projection of the look direction is shorter than this value inside the
    // singular zone around the poles (TZ, 5.7): there the yaw is undefined and keeps its previous value.
    constexpr double        yaw_pitch_singular_zone = 2e-6;

    // The axes of a look in the character frame (TZ, 5.3): forward - along the look, up - the world
    // vertical perpendicular to it, right - perpendicular to both. The roll of this frame is zero.
    struct LookFrame
    {
        osg::Vec3d     forward;
        osg::Vec3d     up;
        osg::Vec3d     right;
    };

    // The look direction of a camera with the angles _yaw and _pitch: the same formula as the
    // first row of matrixFromEuler() (TZ, section 6).
    inline osg::Vec3d lookDirection(double _yaw, double _pitch)
    {
        return osg::Vec3d(std::cos(_pitch) * std::cos(_yaw), std::sin(_pitch), std::cos(_pitch) * std::sin(_yaw));
    }

    // The frame of a look with the angles _yaw and _pitch.
    inline LookFrame lookFrameFromYawPitch(double _yaw, double _pitch)
    {
        LookFrame frame;
        frame.forward = lookDirection(_yaw, _pitch);
        frame.right = osg::Vec3d(-std::sin(_yaw), 0.0, std::cos(_yaw));
        frame.up = frame.right ^ frame.forward;
        return frame;
    }

    // The camera pose from a position and two angles in radians: the only way the camera
    // orientation is built. The angles go to matrixFromEuler() in degrees with zero roll, so the
    // third angular degree of freedom is not opened.
    inline osg::Matrixd cameraPoseFromYawPitch(const osg::Vec3d& _position, double _yaw, double _pitch)
    {
        constexpr double    deg_in_rad = 180.0 / std::numbers::pi;

        return osg::matrixFromEuler(_position[0], _position[1], _position[2],
                                    _yaw * deg_in_rad, _pitch * deg_in_rad, 0.0);
    }

    // Yaw and pitch of the look matrix _look. Only its forward row (row 0) is read: the roll of the
    // matrix is dropped and does not reach the angles. The pitch is in [-90, +90] degrees. The yaw
    // is continuous: the value returned is the one nearest to _previous_yaw, so a look that crosses
    // +-180 degrees gives no jump. Inside the singular zone the horizontal projection of the look
    // direction is degenerate: the yaw keeps _previous_yaw, and the pitch is rounded to exactly
    // +90 or -90 degrees by the sign of the forward row's vertical component.
    inline YawPitch yawPitchFromLook(const osg::Matrixd& _look, double _previous_yaw)
    {
        constexpr double    pi = std::numbers::pi;
        constexpr double    two_pi = 2.0 * pi;

        const double sin_pitch = std::clamp(_look(0, 1), -1.0, 1.0);
        const double horizontal = std::hypot(_look(0, 0), _look(0, 2));

        if (horizontal < yaw_pitch_singular_zone)
            return YawPitch{_previous_yaw, sin_pitch >= 0.0 ? 0.5 * pi : -0.5 * pi};

        double yaw = std::atan2(_look(0, 2), _look(0, 0));
        yaw -= two_pi * std::round((yaw - _previous_yaw) / two_pi);

        return YawPitch{yaw, std::asin(sin_pitch)};
    }

}   // namespace character


#endif
