// Препятствия для камеры на простой геометрии (ТЗ, 5.8): пол и вертикальный цилиндр. Аналитические случаи
// сверяются с независимой проверкой - сфера, идущая по отрезку мелкими шагами.

#include "Collision.h"

#include "testUtils.h"

#include <gtest/gtest.h>

#include <cmath>
#include <random>

namespace
{
    constexpr double    kRadius = 0.25;      // м, радиус сферы - collision_radius по умолчанию
    constexpr double    kSize = 20.0;        // м, сторона пола
    constexpr double    kReach = 0.5;        // м, радиус цилиндра
    constexpr double    kHeight = 2.0;       // м, высота цилиндра

    // Сетка независимой проверки: доля пути на один шаг.
    constexpr int       kSteps = 20000;

    double pick(std::mt19937_64& _rng, double _from, double _to)
    {
        return std::uniform_real_distribution<double>(_from, _to)(_rng);
    }

    // Касается ли сфера радиуса kRadius с центром в _centre пола - плоскости y = 0 внутри квадрата.
    bool over_floor(const osg::Vec3d& _centre)
    {
        return std::abs(_centre[1]) <= kRadius && std::abs(_centre[0]) <= kSize * 0.5 && std::abs(_centre[2]) <= kSize * 0.5;
    }

    // Касается ли она вертикального цилиндра с осью через _axis.
    bool in_cylinder(const osg::Vec3d& _centre, const osg::Vec3d& _axis)
    {
        const osg::Vec3d offset(_centre[0] - _axis[0], 0.0, _centre[2] - _axis[2]);
        return offset.length() <= kReach + kRadius && _centre[1] - kRadius <= kHeight && _centre[1] + kRadius >= 0.0;
    }

    // Начало шага сетки, на котором сфера впервые коснулась: касание лежит не раньше него и не позже
    // конца шага. -1, если касания нет.
    template <typename Shape>
    double sampled_contact(const osg::Vec3d& _from, const osg::Vec3d& _to, const Shape& _shape)
    {
        const osg::Vec3d path = _to - _from;

        for (int i = 0; i <= kSteps; ++i)
        {
            if (_shape(_from + path * (double(i) / kSteps)))
                return i == 0 ? 0.0 : double(i - 1) / kSteps;
        }

        return -1.0;
    }

}

// Пол: сфера останавливается над плоскостью y = 0 на радиус, пока точка касания в пределах пола.   // ТЗ, 5.8
TEST(Obstacles, FloorStopsSphereAbovePlane)
{
    struct Case
    {
        const char*     name;
        osg::Vec3d      from;
        osg::Vec3d      to;
        double          size;           // сторона пола, м
        double          expected;       // расстояние до касания, м
    };

    const Case cases[] = {
        {"straight down", {0.0, 1.6, 0.0}, {0.0, -2.0, 0.0}, kSize, 1.35},
        {"does not reach the floor", {0.0, 1.6, 0.0}, {0.0, 0.5, 0.0}, kSize, 1.1},
        {"slanted", {0.0, 1.6, 0.0}, {3.0, -1.0, 4.0}, kSize, std::sqrt(31.76) * 1.35 / 2.6},
        {"point of contact beside the floor", {0.0, 1.6, 0.0}, {9.0, -1.0, 0.0}, 2.0, std::sqrt(81.0 + 6.76)},
        {"starts touching", {0.0, 0.1, 0.0}, {0.0, 2.0, 0.0}, kSize, 0.0},
        {"starts below beside the floor", {5.0, 0.1, 0.0}, {5.0, 2.0, 0.0}, 2.0, 1.9},
        {"zero segment above the floor", {0.0, 1.6, 0.0}, {0.0, 1.6, 0.0}, kSize, 0.0},
        {"passes under the floor", {-5.0, -1.0, 0.0}, {5.0, -1.0, 0.0}, kSize, 10.0},
        {"rises to the plane from below", {0.0, -1.0, 0.0}, {0.0, 3.0, 0.0}, kSize, 0.75},
    };

    for (const Case& item : cases)
    {
        SCOPED_TRACE(item.name);

        EXPECT_NEAR(floor_contact(item.from, item.to, kRadius, item.size), item.expected, 1e-12);
    }
}

// Цилиндр: касание сбоку, сверху, изнутри; проход мимо, над цилиндром и под уровнем пола.   // ТЗ, 5.8
TEST(Obstacles, CylinderStopsSphereAtSideTopAndInside)
{
    const osg::Vec3d axis(5.0, 0.0, 0.0);

    struct Case
    {
        const char*     name;
        osg::Vec3d      from;
        osg::Vec3d      to;
        double          expected;       // расстояние до касания, м
    };

    const Case cases[] = {
        {"side", {0.0, 1.0, 0.0}, {8.0, 1.0, 0.0}, 4.25},
        {"misses sideways", {0.0, 1.0, 1.0}, {8.0, 1.0, 1.0}, 8.0},
        {"passes above", {0.0, 3.0, 0.0}, {8.0, 3.0, 0.0}, 8.0},
        {"descends onto the side", {0.0, 3.0, 0.0}, {8.0, 1.0, 0.0}, std::sqrt(68.0) * 4.25 / 8.0},
        {"lands on the top", {5.0, 3.0, 0.0}, {5.0, 1.0, 0.0}, 0.75},
        {"starts inside", {5.0, 1.0, 0.0}, {8.0, 1.0, 0.0}, 0.0},
        {"vertical beside the cylinder", {5.9, 3.0, 0.0}, {5.9, 1.0, 0.0}, 2.0},
        {"leaves the circle before coming down", {5.0, 3.0, 0.0}, {8.0, 2.0, 0.0}, std::sqrt(10.0)},
        {"ends exactly at the contact", {0.0, 1.0, 0.0}, {4.25, 1.0, 0.0}, 4.25},
        {"below the floor level", {0.0, -1.0, 0.0}, {8.0, -1.0, 0.0}, 8.0},
    };

    for (const Case& item : cases)
    {
        SCOPED_TRACE(item.name);

        EXPECT_NEAR(obstacles_contact(item.from, item.to, axis, kReach, kHeight, kRadius), item.expected, 1e-12);
    }
}

// Случайные отрезки: результат лежит на отрезке и совпадает с независимой проверкой сеткой.   // ТЗ, 5.8, 25
TEST(Obstacles, RandomSegmentsMatchSampledPath)
{
    std::mt19937_64 rng(25);

    for (int sample = 0; sample < 4000; ++sample)
    {
        SCOPED_TRACE(sample);

        const osg::Vec3d from(pick(rng, -12.0, 12.0), pick(rng, -1.0, 4.0), pick(rng, -12.0, 12.0));
        const osg::Vec3d to(pick(rng, -12.0, 12.0), pick(rng, -1.0, 4.0), pick(rng, -12.0, 12.0));
        const osg::Vec3d axis(pick(rng, -6.0, 6.0), 0.0, pick(rng, -6.0, 6.0));
        const double length = (to - from).length();

        const double floor_hit = floor_contact(from, to, kRadius, kSize);
        const double cylinder_hit = obstacles_contact(from, to, axis, kReach, kHeight, kRadius);
        const double floor_share = sampled_contact(from, to, over_floor);
        const double cylinder_share = sampled_contact(from, to, [&](const osg::Vec3d& _centre) { return in_cylinder(_centre, axis); });

        const auto check = [&](const char* _name, double _hit, double _share)
        {
            EXPECT_GE(_hit, 0.0) << _name;
            EXPECT_LE(_hit, length) << _name;

            if (_share < 0.0)
            {
                EXPECT_EQ(_hit, length) << _name << ": no contact expected";
                return;
            }

            EXPECT_GE(_hit, _share * length - 1e-9) << _name;
            EXPECT_LE(_hit, (_share + 1.0 / double(kSteps)) * length + 1e-9) << _name;
        };

        check("floor", floor_hit, floor_share);
        check("cylinder", cylinder_hit, cylinder_share);
    }
}
