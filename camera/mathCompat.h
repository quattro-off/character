#pragma once

// Small additions to osgMath that the library itself does not provide.
// All functions operate on osgMath types and preserve the behavior of
// the project's former math:
//   normalize - makes a quaternion unit (the Quat class of this fork
//     has no normalize() of its own);
//   fromToRotation - the minimal rotation from one direction to another
//     with a controllable axis for opposite directions (needed by the
//     solver's steering step: a hinge axis must be the hinge's axis);
//   quatFromMatrix - a quaternion from a matrix in the notation of
//     osgMath, as the skeleton loader keeps the node matrix and as
//     makeRotate writes it (the rows of the rotation block are the bone
//     axes); the rotation block of that matrix may be multiplied by a
//     scale or contain a reflection - as with skeleton leaves; the stock
//     Matrixd::getRotate() does not survive scale or reflection;
//   quatFromEuler / eulerFromQuat - Euler angles to a quaternion and
//     back (yaw around Z, pitch around the new Y, roll around the new
//     X - the same angles as in JointLimits; when the yaw and roll axes
//     coincide, the whole rotation is assigned to yaw);
//   positionFromMatrix / positionToMatrix / matrixFromQuat - the
//     translation of a matrix and a rotation matrix from a quaternion;
//   isFinite / isValid - numeric checks that account for more than NaN,
//     also rejecting infinity (Vec3d::valid() only catches NaN);
//   operator<< - Vec3d output to a stream (in osgMath formatting goes
//     through fmt).

#include <osg/Matrixd>
#include <osg/Matrixf>
#include <osg/Quatd>
#include <osg/Vec3d>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <numbers>

namespace osg
{

// The part shared with the host project's own mathCompat.h (3dScene: source/mathCompat.h,
// core/mathCompat.h). Identical definitions of the same inline function may not meet in one
// translation unit, so the shared functions are written once per translation unit: whichever
// of the two headers comes first defines them.
#ifndef CHARACTER_MATHCOMPAT_CORE
#define CHARACTER_MATHCOMPAT_CORE

/* All vector components are finite (NaN and infinity are rejected). */
inline bool isFinite(const Vec3d& v)
{
    return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

/* The quaternion is valid: components are finite and the length is nonzero. */
inline bool isValid(const Quatd& q)
{
    return std::isfinite(q[0]) && std::isfinite(q[1]) &&
           std::isfinite(q[2]) && std::isfinite(q[3]) &&
           q.length() > std::numeric_limits<double>::epsilon();
}


/* Makes the quaternion unit length; a zero quaternion is left unchanged. */
inline void normalize(Quatd& q)
{
    const Quatd::value_type norm = q.length();
    if (norm > 0.0) [[likely]]
    {
        const Quatd::value_type inv = 1.0/norm;
        q[0] *= inv;
        q[1] *= inv;
        q[2] *= inv;
        q[3] *= inv;
    }

}

/* Minimal rotation taking direction from to direction to. The result is
 *  written to rotation; the lengths of the vectors do not matter.
 *  When the directions are exactly opposite, the axis is ambiguous and
 *  preferredAxis is used with its component along the directions removed;
 *  if nothing perpendicular is left (the axis is zero or parallel to the
 *  directions), the world axis most perpendicular to from is taken.
 *  Returns false when one of the directions is zero, no rotation is
 *  needed (the directions coincide) or no axis exists; rotation is then
 *  not changed. */
inline bool fromToRotation(const Vec3d& from, const Vec3d& to,
                           Quatd& rotation,
                           const Vec3d& preferredAxis = Vec3d())
{
    const double fromLength = from.length();
    const double toLength = to.length();
    if (fromLength < 1e-12 || toLength < 1e-12) return false;

    const Vec3d f = from / fromLength;
    const Vec3d t = to / toLength;
    const double cosAngle = std::clamp(f * t, -1.0, 1.0);

    // The directions practically coincide.
    if (cosAngle > 1.0 - 1e-12) return false;

    // The rotation axis is perpendicular to both directions, and its
    // length equals the sine of the angle. Near 180 degrees the axis
    // direction is lost in noise.
    Vec3d axis = f ^ t;
    double sinAngle = axis.length();

    if (sinAngle < 1e-12)
    {
            // Opposite directions: the component of preferredAxis perpendicular
        // to them is taken.
        axis = preferredAxis - f * (f * preferredAxis);

        if (axis.length() < 1e-6)
        {
            // A stable fallback: the world axis along which from has the smallest
        // component, i.e. the most perpendicular to it.
            const double fx = std::abs(f.x);
            const double fy = std::abs(f.y);
            const double fz = std::abs(f.z);
            const Vec3d basis = (fx <= fy && fx <= fz) ? Vec3d(1, 0, 0)
                                  : (fy <= fz) ? Vec3d(0, 1, 0)
                                               : Vec3d(0, 0, 1);
            axis = f ^ basis;
        }

        sinAngle = 0.0;
    }
    else
    {
        axis = axis / sinAngle;
    }

    const double axisLength = axis.length();
    if (axisLength < 1e-12) return false;

    rotation = Quatd(std::atan2(sinAngle, cosAngle), axis / axisLength);
    return isValid(rotation);
}

/* The same without an output parameter; on failure - an identity rotation. */
inline Quatd fromToRotation(const Vec3d& from, const Vec3d& to)
{
    Quatd rotation;
    fromToRotation(from, to, rotation);
    return rotation;
}

/* Translation of a matrix: the last row, as osgMath stores it. */
inline Vec3d positionFromMatrix(const Matrixd& mat)
{
    return mat.getTrans();
}

/* Writes the translation into the last row of a matrix. */
inline void positionToMatrix(Matrixf& mat, const Vec3d& point)
{
    mat.setTrans(point);
}

/* Writes the translation into the last row of a matrix. */
inline void positionToMatrix(Matrixd& mat, const Vec3d& point)
{
    mat.setTrans(point);
}

/* Rotation matrix of the quaternion in the notation of osgMath (what
makeRotate writes); the translation of mat is kept. */
inline void matrixFromQuat(Matrixf& mat, Quatd orientation)
{
    normalize(orientation);
    auto l_ = osg::positionFromMatrix(mat);
    mat.makeRotate(orientation);
    osg::positionToMatrix(mat, l_);
}

/* Rotation matrix of the quaternion in the notation of osgMath (what
   makeRotate writes); the translation of mat is kept. */
inline void matrixFromQuat(Matrixd& mat, Quatd orientation)
{
    normalize(orientation);
    auto l_ = osg::positionFromMatrix(mat);
    mat.makeRotate(orientation);
    osg::positionToMatrix(mat, l_);
}

/* Rotation quaternion from a matrix in the notation of osgMath: a 4x4
 * matrix with the translation in the last row, as the skeleton loader
 * keeps the node matrix (it transposes the matrix of the file) and as
 * makeRotate writes it - the rows of the rotation block are the bone
 * axes. Taken in the column-vector notation of the file, the rotation
 * block may be multiplied by a uniform scale or contain a reflection
 * (such blocks occur in skeleton leaves *Nub): the block is normalized
 * by the mean length of its rows and the result is made unit; for a
 * degenerate matrix it is the identity rotation. */
inline Quatd quatFromMatrix(const Matrixd& mat)
{
    // The rotation block of the file (column-vector notation): its column c
    // is the image of the bone axis c. In the matrix of osgMath the same
    // numbers lie transposed - the axes are the rows - so the indices are
    // swapped here; what follows is written for the block of the file.
    const double b00 = mat(0, 0), b01 = mat(1, 0), b02 = mat(2, 0);
    const double b10 = mat(0, 1), b11 = mat(1, 1), b12 = mat(2, 1);
    const double b20 = mat(0, 2), b21 = mat(1, 2), b22 = mat(2, 2);

    const double norm0 = std::sqrt(b00 * b00 + b01 * b01 + b02 * b02);
    const double norm1 = std::sqrt(b10 * b10 + b11 * b11 + b12 * b12);
    const double norm2 = std::sqrt(b20 * b20 + b21 * b21 + b22 * b22);
    const double scale = (norm0 + norm1 + norm2) / 3.0;

    if (!(scale > 1e-12))
        return Quatd();

    const double r00 = b00 / scale, r01 = b01 / scale, r02 = b02 / scale;
    const double r10 = b10 / scale, r11 = b11 / scale, r12 = b12 / scale;
    const double r20 = b20 / scale, r21 = b21 / scale, r22 = b22 / scale;

    Quatd q;
    const double trace = r00 + r11 + r22;
    if (trace > 0.0)
    {
        const double s = std::sqrt(trace + 1.0) * 2;   // s = 4 * qw
        q.w() = 0.25 * s;
        q.x() = (r21 - r12) / s;
        q.y() = (r02 - r20) / s;
        q.z() = (r10 - r01) / s;
    }
    else if ((r00 > r11) && (r00 > r22))
    {
        const double s = std::sqrt(1.0 + r00 - r11 - r22) * 2;   // s = 4 * qx
        q.w() = (r21 - r12) / s;
        q.x() = 0.25 * s;
        q.y() = (r01 + r10) / s;
        q.z() = (r02 + r20) / s;
    }
    else if (r11 > r22)
    {
        const double s = std::sqrt(1.0 + r11 - r00 - r22) * 2;   // s = 4 * qy
        q.w() = (r02 - r20) / s;
        q.x() = (r01 + r10) / s;
        q.y() = 0.25 * s;
        q.z() = (r12 + r21) / s;
    }
    else
    {
        const double s = std::sqrt(1.0 + r22 - r00 - r11) * 2;   // s = 4 * qz
        q.w() = (r10 - r01) / s;
        q.x() = (r02 + r20) / s;
        q.y() = (r12 + r21) / s;
        q.z() = 0.25 * s;
    }

    // A matrix not close to a rotation may yield a non-numeric result.
    if (!isValid(q))
        return Quatd();

    normalize(q);
    return q;
}

/* Quaternion from Euler angles (radians): yaw - rotation around Z, then
 * pitch - around the new Y axis, then roll - around the new X axis (along
 * the bone, i.e. twisting - the same angles as in JointLimits).
 * Positive yaw takes the bone end toward +Y, positive pitch toward -Z,
 * so the signs match the JointLimits ranges. */
inline Quatd quatFromEuler(double yaw, double pitch, double roll)
{
    const double cy = std::cos(yaw * 0.5),   sy = std::sin(yaw * 0.5);
    const double cp = std::cos(pitch * 0.5), sp = std::sin(pitch * 0.5);
    const double cr = std::cos(roll * 0.5),  sr = std::sin(roll * 0.5);

    // The product Quatd(roll, X) * Quatd(pitch, Y) * Quatd(yaw, Z)
    // (in osgMath "left first, then right"), folded into a formula.
    // The Quatd constructor takes (x, y, z, w).
    return Quatd(cy * cp * sr - sy * sp * cr,   // x
                 cy * sp * cr + sy * cp * sr,   // y
                 sy * cp * cr - cy * sp * sr,   // z
                 cy * cp * cr + sy * sp * sr);  // w
}

/* Euler angles from a quaternion, the inverse of quatFromEuler: the
 * components of the result are (yaw, pitch, roll). The quaternion is
 * normalized first. Ranges: yaw and roll in (-pi, pi], pitch in [-pi/2, pi/2]. */
inline Vec3d eulerFromQuat(const Quatd& q)
{
    Quatd unit = q;
    normalize(unit);

    const double sinPitch = std::clamp(2.0 * (unit.w() * unit.y() - unit.z() * unit.x()),
                                       -1.0, 1.0);

    if (std::abs(sinPitch) > 1.0 - 1e-12)
    {
        // The yaw and roll axes coincide (gimbal lock): only their
        // difference (yaw - roll) is defined at pitch = +pi/2 or their
        // sum (yaw + roll) at pitch = -pi/2; the whole rotation is
        // assigned to yaw, twisting is counted as zero.
        const double yaw = sinPitch > 0.0 ? 2.0 * std::atan2(-unit.x(), unit.y())
                                          : 2.0 * std::atan2(unit.z(), unit.w());
        return Vec3d(yaw, std::copysign(std::numbers::pi / 2.0, sinPitch), 0.0);
    }

    const double pitch = std::asin(sinPitch);
    const double yaw   = std::atan2(2.0 * (unit.w() * unit.z() + unit.x() * unit.y()),
                                    1.0 - 2.0 * (unit.y() * unit.y() + unit.z() * unit.z()));
    const double roll  = std::atan2(2.0 * (unit.w() * unit.x() + unit.y() * unit.z()),
                                    1.0 - 2.0 * (unit.x() * unit.x() + unit.y() * unit.y()));
    return Vec3d(yaw, pitch, roll);
}

/* The same with separate output parameters. */
inline void eulerFromQuat(const Quatd& q, double& yaw, double& pitch, double& roll)
{
    const Vec3d angles = eulerFromQuat(q);
    yaw   = angles.x;
    pitch = angles.y;
    roll  = angles.z;
}

/* Vector output to a stream. */
inline std::ostream& operator<<(std::ostream& os, const Vec3d& v)
{
    return os << "(" << v.x << ", " << v.y << ", " << v.z << ")";
}

#endif   // CHARACTER_MATHCOMPAT_CORE

/* The pose from a position (m) and Euler angles (degrees): yaw, then pitch, then roll. The first
 * row of the matrix is the "forward" axis: (cos(pitch)*cos(yaw), sin(pitch), cos(pitch)*sin(yaw));
 * positive yaw turns right, pitch lifts the nose up, roll banks right. Computed
 * through quatFromEuler() (a different axis frame: X - forward, Y - right, Z - up): it is
 * given (yaw, -pitch, -roll), then rows and columns are swapped Y <-> Z. */
inline Matrixd matrixFromEuler(double x, double y, double z, double yaw, double pitch, double roll)
{
    constexpr double rad_in_deg = std::numbers::pi / 180.0;

    const Quatd rotation = quatFromEuler(yaw * rad_in_deg, -pitch * rad_in_deg, -roll * rad_in_deg);
    const Matrixd turned(rotation);

    constexpr int column_of_axis[3] = {0, 2, 1};

    Matrixd pos;
    for (int column = 0; column < 3; ++column)
    {
        pos(0, column) = turned(0, column_of_axis[column]);      // forward
        pos(1, column) = turned(2, column_of_axis[column]);      // up
        pos(2, column) = turned(1, column_of_axis[column]);      // right
    }

    pos(3, 0) = pos(0, 3) = pos(1, 3) = pos(2, 3) = 0.0;
    pos(3, 3) = 1.0;
    pos.setTrans(Vec3d(x, y, z));

    return pos;
}

/* Euler angles (degrees) from a matrix: the inverse of matrixFromEuler(). The matrix is
 * moved into the quatFromEuler() axis frame by swapping rows and columns (Y <-> Z); the
 * angles there are (yaw, -pitch, -roll), so the signs are restored. Ranges: yaw and roll +/-180,
 * pitch +/-90. */
inline void eulerFromMatrix(const Matrixd& m, double& yaw, double& pitch, double& roll)
{
    constexpr int project_axis_of_axis[3] = {0, 2, 1};

    Matrixd turned;
    for (int row = 0; row < 3; ++row)
        for (int column = 0; column < 3; ++column)
            turned(row, column) = m(project_axis_of_axis[row], project_axis_of_axis[column]);

    const Vec3d angles = eulerFromQuat(quatFromMatrix(turned));
    constexpr double deg_in_rad = 180.0 / std::numbers::pi;

    yaw   = angles.x * deg_in_rad;
    pitch = -angles.y * deg_in_rad;
    roll  = -angles.z * deg_in_rad;
}

inline Vec3d eulerFromMatrix(const Matrixd& m)
{
    double yaw, pitch, roll;
    eulerFromMatrix(m, yaw, pitch, roll);
    return Vec3d(yaw, pitch, roll);
}

inline Vec3d eulerDegFromMatrixPrev(const Matrixd& pose, const Vec3d& _previous)
{
    constexpr double    singular_zone = 2e-6;
    const Matrixd matrix = pose;

    // The first row is the "forward" axis: (cos(pitch)*cos(yaw), sin(pitch), cos(pitch)*sin(yaw)).
    const double sin_pitch = std::clamp(matrix(0, 1), -1.0, 1.0);
    const double cos_pitch = std::sqrt(std::max(0.0, 1.0 - sin_pitch * sin_pitch));

    if (cos_pitch < singular_zone)
    {
        const bool top = sin_pitch >= 0.0;

        // The quantity defined at the pole is read from the "up" axis (row 1) and "right" axis (row 2):
        // yaw - roll at +90, yaw + roll at -90.
        const double sum = top ? RadiansToDegrees(std::atan2(-matrix(2, 0) - matrix(1, 2), matrix(2, 2) - matrix(1, 0)))
                               : RadiansToDegrees(std::atan2(matrix(1, 2), matrix(1, 0)));
        const double yaw = _previous[0];

        return {yaw, top ? 90.0 : -90.0, top ? yaw - sum : sum - yaw};
    }

    // Outside the zone the representation is unique: each angle is unwrapped toward the nearest previous one.
    Vec3d angles;
    eulerFromMatrix(pose, angles.x, angles.y, angles.z);

    for (int i = 0; i < 3; ++i)
        angles[i] -= 360.0 * std::round((angles[i] - _previous[i]) / 360.0);

    return angles;
}


} // namespace osg
