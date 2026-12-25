#include "StdAfx.h"
#include "Collision.h"

namespace character
{
    namespace
    {

    // Tolerance for comparing path shares: rounding error, not a way past the segment.
    constexpr double    share_epsilon = 1e-12;

    // Path shares between which the condition holds. The second one may be infinite.
    struct Span
    {
        double          first;
        double          last;
    };

    // The first moment when the sphere passes both horizontally (_horizontal) and vertically (_vertical).
    // No such moment exists on the segment - nullopt.
    std::optional<double> first_contact(const Span& _horizontal, const Span& _vertical)
    {
        const double contact = std::max(_horizontal.first, _vertical.first);

        if (contact > std::min(_horizontal.last, _vertical.last) + share_epsilon || contact > 1.0 + share_epsilon)
            return std::nullopt;

        return std::clamp(contact, 0.0, 1.0);
    }

    // Path shares between which a sphere of radius _sphere intersects vertically with the vertical
    // segment [_low, _top]: its bottom is no higher than _top, and its top is no lower than _low. A plane is
    // the degenerate segment [_top, _top], a cylinder - [0, _top]. If the sphere cannot be at that height - nullopt.
    std::optional<Span> height_window(const osg::Vec3d& _from, const osg::Vec3d& _to, double _low, double _top, double _sphere)
    {
        const double bottom = _from[1] - _sphere;
        const double climb = _to[1] - _from[1];
        const double under = _low - 2.0 * _sphere;              // the sphere bottom at which its top is at level _low

        Span span {0.0, 1.0};

        if (bottom > _top)
        {
            if (!(climb < 0.0))
                return std::nullopt;                        // the sphere is above and does not descend

            span.first = (_top - bottom) / climb;
        }
        else if (bottom + climb > _top)
            span.last = (_top - bottom) / climb;

        if (bottom < under)
        {
            if (!(climb > 0.0))
                return std::nullopt;                        // the sphere is below and does not rise

            span.first = std::max(span.first, (under - bottom) / climb);
        }
        else if (bottom + climb < under)
            span.last = std::min(span.last, (under - bottom) / climb);

        return span;
    }

    }


    double floor_contact(const osg::Vec3d& _from, const osg::Vec3d& _to, double _radius, double _size, double _floor_y)
    {
        const osg::Vec3d path = _to - _from;
        const double length = path.length();
        const double half = _size * 0.5;

        // Horizontal: path shares between which the sphere center projects inside the floor square.
        Span square {0.0, 1.0};

        for (const int axis : {0, 2})
        {
            if (path[axis] == 0.0)
            {
                if (std::abs(_from[axis]) > half)
                    return length;                          // miss: along this axis the path is off the floor

                continue;
            }

            const double near = (-half - _from[axis]) / path[axis];
            const double far = (half - _from[axis]) / path[axis];

            square.first = std::max(square.first, std::min(near, far));
            square.last = std::min(square.last, std::max(near, far));
        }

        // Vertical: the floor plane at height _floor_y - the degenerate segment [_floor_y, _floor_y].
        const std::optional<Span> window = height_window(_from, _to, _floor_y, _floor_y, _radius);
        if (!window)
            return length;

        const std::optional<double> contact = first_contact(square, *window);
        return contact ? *contact * length : length;
    }


    double terrain_contact(const osg::Vec3d& _from, const osg::Vec3d& _to, double _top, double _radius)
    {
        const osg::Vec3d path = _to - _from;
        const double length = path.length();

        // Vertical: the surface - the degenerate height segment [_top, _top].
        const std::optional<Span> window = height_window(_from, _to, _top, _top, _radius);
        if (!window)
            return length;

        const std::optional<double> contact = first_contact(Span{ 0.0, 1.0 }, window.value());
        return contact ? *contact * length : length;
    }

    double obstacles_contact(const osg::Vec3d& _from, const osg::Vec3d& _to, const osg::Vec3d& _axis,
                            double _radius, double _height, double _sphere, double _floor_y)
    {
        const osg::Vec3d path = _to - _from;
        const double length = path.length();
        const double reach = _radius + _sphere;

        // Horizontal: the sphere center path against the circle of radius reach around the axis.
        const osg::Vec3d start(_from[0] - _axis[0], 0.0, _from[2] - _axis[2]);
        const osg::Vec3d across(path[0], 0.0, path[2]);
        const double quadratic = across * across;
        const double linear = 2.0 * (start * across);
        const double constant = start * start - reach * reach;
        const double discriminant = linear * linear - 4.0 * quadratic * constant;

        // Path shares of entering and leaving the circle. Starting inside - entry at zero.
        Span circle {0.0, std::numeric_limits<double>::infinity()};

        if (quadratic > 0.0)
        {
            if (discriminant < 0.0 && constant > 0.0)
                return length;                               // miss: start outside, the circle is not crossed

            const double root = std::sqrt(std::max(0.0, discriminant));
            const double near = (-linear - root) / (2.0 * quadratic);
            const double far = (-linear + root) / (2.0 * quadratic);

            if (constant > 0.0)
            {
                circle.first = near;
                if (circle.first > 1.0 + share_epsilon)
                    return length;                           // contact beyond the segment end
            }

            // The exit is needed even when starting inside: the sphere may leave the circle earlier
            // than it descends to the cylinder height.
            circle.last = far;
        }
        else if (constant > 0.0)
            return length;                                   // miss: the path is vertical, start outside

        // Vertical: the cylinder from the floor at height _floor_y to _floor_y + _height.
        const std::optional<Span> window = height_window(_from, _to, _floor_y, _floor_y + _height, _sphere);
        if (!window)
            return length;

        const std::optional<double> contact = first_contact(circle, *window);
        return contact ? *contact * length : length;
    }

}   // namespace character
