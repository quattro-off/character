#ifndef COLLISION__H_
#define COLLISION__H_

#include <osg/Vec3d>

namespace character
{
    // Camera collision check (TZ, 5.8) on simple geometry: in the project axes
    // (X - forward, Y - up, Z - right), without raylib. A sphere of radius _radius travels along
    // the segment _from - _to. Each function returns the distance from _from to first contact, or the
    // segment length if there is no contact: the result is always in [0, |_to - _from|].

    double terrain_contact(const osg::Vec3d& _from, const osg::Vec3d& _to, double _top, double _radius);

    // Floor: a plane at height _floor_y in a square of side _size around the origin.
    // _floor_y = 0 - the plane y = 0.
    double  floor_contact(const osg::Vec3d& _from, const osg::Vec3d& _to, double _radius, double _size,
                         double _floor_y = 0.0);

    // Vertical cylinder: its axis passes through _axis, radius _radius, from the floor at height _floor_y
    // to _floor_y + _height. _floor_y = 0 - the cylinder from y = 0 to _height.
    double  obstacles_contact(const osg::Vec3d& _from, const osg::Vec3d& _to, const osg::Vec3d& _axis,
                             double _radius, double _height, double _sphere, double _floor_y = 0.0);

}   // namespace character


#endif
