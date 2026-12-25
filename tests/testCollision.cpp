// Препятствия (ТЗ, 5.8) и скрытие тела (ТЗ, 5.9): критерии 9, 10, 25.

#include "testUtils.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace
{
    // Персонаж стоит в начале координат лицом к -X: камера третьего вида уходит за спину, к +X.
    const osg::Matrixd kBackToWall = test::makePose(0.0, 1.6, 0.0, 180.0, 0.0, 0.0);
}

// Переход третий вид -> первый вид: флаг скрытия включается при view ≈ 0,10, камера не поднимается
// над точкой глаз (горизонтальная дуга, ТЗ 5.3), и расстояние до точки глаз не меньше радиуса головы
// (0,15 м) плюс половина диагонали ближней плоскости (0,09 м).   // ТЗ, критерий 9
TEST(Body, HiddenWhenCameraReachesHead)
{
    const CameraConfig config;
    const double step = config.view_duration / 1800.0;        // мелкий шаг: порог проходится с точностью до 0,001 view
    const osg::Vec3d eyes = test::kLevelHead.getTrans();

    test::Stand stand;
    stand.settle(test::kLevelHead, step);
    stand.step(test::kLevelHead, step, 0.0, 0.0);             // цель принята

    bool found = false;
    for (int frame = 0; frame < 4000; ++frame)
    {
        const test::Step s = stand.step(test::kLevelHead, step, 0.0, 0.0);
        if (!s.output.hide_body)
            continue;

        const osg::Vec3d camera = s.output.pose.getTrans();
        const double height = camera[1] - eyes[1];
        const double distance = (camera - eyes).length();

        test::note(std::format("body hidden at view {:.4f}: camera {:.4f} m above the eyes, {:.4f} m from them",
                               s.state.view.value, height, distance));
        EXPECT_NEAR(s.state.view.value, 0.10, 0.01);
        // Дуга не поднимается над персонажем (ТЗ 5.3): глаза на 1,6 м, персонаж на 1,8 м -
        // камера остаётся не выше макушки.
        EXPECT_LE(height, 0.2);
        EXPECT_GE(distance, 0.15 + 0.09);

        found = true;
        break;
    }

    EXPECT_TRUE(found);
}

// Обратный переход, первый вид -> третий вид: флаг скрытия меняется ровно один раз - тело возвращается,
// когда камера отошла от точки глаз дальше hide_body_off_distance.   // ТЗ, критерий 9
TEST(Body, FlagChangesOnceOnTheWayBack)
{
    const CameraConfig config;
    const double step = config.view_duration / 1800.0;
    const osg::Vec3d eyes = test::kLevelHead.getTrans();

    test::Stand stand;
    stand.settle(test::kLevelHead, step, 0.0, 0.0);
    ASSERT_TRUE(stand.rig().state().hide_body);

    stand.step(test::kLevelHead, step, 1.0, 0.0);             // цель принята

    int changes = 0;
    bool hidden = true;
    double shown_at = 0.0;
    for (int frame = 0; frame < 4000; ++frame)
    {
        const test::Step s = stand.step(test::kLevelHead, step, 1.0, 0.0);
        if (s.state.hide_body != hidden)
        {
            ++changes;
            shown_at = (s.output.pose.getTrans() - eyes).length();
        }

        hidden = s.state.hide_body;
    }

    EXPECT_FALSE(hidden);
    EXPECT_EQ(changes, 1);
    EXPECT_GT(shown_at, config.hide_body_off_distance);
}

// Стены: персонаж стоит спиной к стене, расстояние до стены не меньше collision_radius - ни в одном кадре
// расстояние от камеры до стены не меньше collision_radius - collision_margin.   // ТЗ, критерий 10
TEST(Walls, CameraKeepsClearance)
{
    const CameraConfig config;
    const double step = 1.0 / 60.0;
    const osg::Vec3d eyes = kBackToWall.getTrans();
    const double clearance = config.collision_radius - config.collision_margin;

    for (const double distance : {0.3, config.collision_radius})
    {
        SCOPED_TRACE(std::format("wall {:.2f} m behind the back", distance));

        test::Wall wall {distance, true};
        CameraInput input = test::makeInput(kBackToWall, step);
        input.cast = test::castOf(wall);

        test::Stand stand;
        bool clear = true;
        osg::Vec3d camera;
        for (int frame = 0; frame < 120; ++frame)
        {
            camera = stand.step(input).output.pose.getTrans();
            clear = clear && wall.x - camera[0] >= clearance - 1e-9;
        }

        EXPECT_TRUE(clear);

        // Сфера в точке глаз уже касается стены: камера остаётся в точке глаз.
        if (distance == config.collision_radius)
            EXPECT_TRUE(test::sameVector(camera, eyes));
    }
}

// Препятствие возникло - вынос укорачивается в тот же кадр; исчезло - возвращается, не превышая желаемой
// длины. Через 12 полураспадов остаток разницы не больше 2⁻¹² начальной; как только остаток меньше 1 мм,
// предел фиксируется точно на целевой длине и перестаёт сковывать камеру.   // ТЗ, критерий 10
TEST(Walls, PullInIsImmediateAndReleaseIsGradual)
{
    const CameraConfig config;
    const double step = 1.0 / 60.0;
    const osg::Vec3d eyes = kBackToWall.getTrans();

    // Желаемая длина выноса - без препятствий.
    test::Stand open;
    open.settle(kBackToWall, step);
    const osg::Vec3d desired = open.rig().state().pose.getTrans();
    const double wanted = (desired - eyes).length();

    test::Wall wall {1.0, false};
    CameraInput input = test::makeInput(kBackToWall, step);
    input.cast = test::castOf(wall);

    test::Stand stand;
    for (int frame = 0; frame < 10; ++frame)
        stand.step(input);

    // Стена возникла: втягивание в тот же кадр, до касания сферы минус отступ.
    wall.on = true;
    const test::Step pulled = stand.step(input);
    const osg::Vec3d direction = (desired - eyes) * (1.0 / wanted);
    const double expected = (wall.x - config.collision_radius) / direction[0] - config.collision_margin;

    EXPECT_NEAR((pulled.output.pose.getTrans() - eyes).length(), expected, 1e-9);
    EXPECT_FALSE(pulled.output.collision_error);

    // Стена исчезла: предел растёт к желаемой длине.
    wall.on = false;
    const double initial = wanted - pulled.state.collision_limit;

    double previous = pulled.state.collision_limit;
    bool sane = true;
    test::Step s = pulled;
    const int frames = 12 * int(std::lround(config.collision_release_halflife / step));
    for (int frame = 0; frame < frames; ++frame)
    {
        s = stand.step(input);
        // Восстановленный предел перестаёт сковывать камеру и становится бесконечным.
        const double limit = std::isfinite(s.state.collision_limit) ? s.state.collision_limit : wanted;
        const double target = s.state.collision_target;

        sane = sane && limit >= previous - 1e-12 && limit <= wanted + 1e-12
               && (limit == wanted || limit == target || target - limit >= 0.001 - 1e-12);
        previous = limit;
    }

    EXPECT_TRUE(sane);
    EXPECT_LE(wanted - previous, initial * std::pow(2.0, -12.0) + 1e-12);
    EXPECT_EQ(s.state.collision_limit, std::numeric_limits<double>::infinity());
    EXPECT_PRED_FORMAT3(test::VecNear, s.output.pose.getTrans(), desired, 1e-12);
}

// Персонаж пятится к стене: камера остаётся снаружи, а когда сфера в точке глаз касается стены -
// встаёт в точку глаз.   // ТЗ, критерий 10
TEST(Walls, WalkingBackwardsKeepsClearance)
{
    const CameraConfig config;
    const double step = 1.0 / 60.0;
    const double clearance = config.collision_radius - config.collision_margin;

    test::Wall wall;
    test::Stand stand;
    bool clear = true;
    bool touched = false;
    for (int frame = 0; frame <= 60; ++frame)
    {
        // Спиной к стене: персонаж смещается к +X со скоростью шага, пока не упрётся в неё.
        const double x = std::min(1.4 * step * double(frame), wall.x - 0.05);
        const osg::Matrixd head = test::makePose(x, 1.6, 0.0, 180.0, 0.0, 0.0);
        CameraInput input = test::makeInput(head, step);
        input.cast = test::castOf(wall);

        const test::Step s = stand.step(input);
        const double distance = wall.x - s.output.pose.getTrans()[0];

        // Пока сама точка глаз дальше отступа от стены, камера может этот отступ соблюсти.
        if (wall.x - x > clearance)
            clear = clear && distance >= clearance - 1e-9;

        if (wall.x - x <= config.collision_radius)
        {
            touched = true;
            EXPECT_TRUE(test::sameVector(s.output.pose.getTrans(), head.getTrans()));
        }
    }

    EXPECT_TRUE(clear);
    EXPECT_TRUE(touched);
}

// Без препятствий предел выноса не скован: переходы, на которых вынос растёт, идут ровно по своим отрезкам -
// в первом же кадре после отрезка поза побитово равна конечной и дальше не меняется; дистанция свободной
// камеры отрабатывается без дополнительного запаздывания.   // ТЗ, 5.8
TEST(Collision, NoObstacleLeavesArmUnlimited)
{
    const double step = 1.0 / 60.0;
    const double infinity = std::numeric_limits<double>::infinity();

    // Вынос растёт: от первого вида к третьему, из прицела к бедру, от первого вида с прицелом к первому,
    // из третьего вида в свободную камеру.
    struct Case
    {
        test::ViewState     from;
        test::ViewState     to;
    };

    const Case cases[] = {
        {test::kViews[2], test::kViews[0]},
        {test::kViews[1], test::kViews[0]},
        {test::kViews[3], test::kViews[2]},
        {test::kViews[0], test::kViews[4]},
    };

    for (const Case& item : cases)
    {
        SCOPED_TRACE(std::format("{} -> {}", item.from.name, item.to.name));

        test::Stand stand;
        stand.settle(test::kHead, step, item.from.view, item.from.aim);
        const test::Run run = stand.settle(test::kHead, step, item.to.view, item.to.aim, 2);

        EXPECT_EQ(run.last.state.collision_limit, infinity);

        const osg::Matrixd final_pose = run.last.output.pose;
        for (int frame = 0; frame < 120; ++frame)
        {
            const test::Step s = stand.step(test::kHead, step, item.to.view, item.to.aim);

            ASSERT_PRED_FORMAT2(test::PoseIs, s.output.pose, final_pose);
            EXPECT_EQ(s.state.collision_limit, infinity);
        }
    }

    // Свободная камера: шаг расстояния на 2 м наружу идёт своим отрезком - камера каждый кадр ровно на
    // расстоянии free_distance от точки глаз.
    test::Stand stand;
    stand.settle(test::kHead, step, 2.0, 0.0);

    CameraInput zoom = test::makeInput(test::kHead, step, 2.0, 0.0);
    zoom.free_distance_delta = 2.0;
    stand.step(zoom);                                     // приращение применено в конце кадра

    bool exact = true;
    bool moved = false;
    for (int frame = 0; frame < 60; ++frame)
    {
        const test::Step s = stand.step(test::kHead, step, 2.0, 0.0);

        moved = moved || s.state.free_distance.value > 3.0;
        exact = exact && std::abs((s.output.pose.getTrans() - test::kHead.getTrans()).length() - s.state.free_distance.value) < 1e-12;
        exact = exact && s.state.collision_limit == infinity;
    }

    EXPECT_TRUE(moved);
    EXPECT_TRUE(exact);
}

// Контракт коллизии (ТЗ, 5.8): пустой callback, контакт в 0, контакт в конце отрезка, отрицательный, NaN, Inf
// и больший длины результат. Некорректный результат даёт безопасное положение в точке глаз и диагностическую
// ошибку; ни один выход не содержит NaN или Inf.   // ТЗ, критерий 25
TEST(Collision, CallbackContract)
{
    const double step = 1.0 / 60.0;
    const osg::Vec3d eyes = test::kHead.getTrans();

    test::Stand open;
    open.settle(test::kHead, step);
    const CameraOutput free_output = open.rig().state();
    const double length = (free_output.pose.getTrans() - eyes).length();

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double infinity = std::numeric_limits<double>::infinity();

    struct Cast
    {
        const char*         name;
        CollisionCast       cast;
        bool                error;             // результат некорректен
        bool                at_eyes;           // камера остаётся в точке глаз
    };

    const Cast casts[] = {
        {"empty callback", nullptr, false, false},
        {"contact at 0", [](const osg::Vec3d&, const osg::Vec3d&, double) { return 0.0; }, false, true},
        {"contact at the end of the segment", [length](const osg::Vec3d&, const osg::Vec3d&, double) { return length; }, false, false},
        {"negative", [](const osg::Vec3d&, const osg::Vec3d&, double) { return -0.1; }, true, true},
        {"NaN", [nan](const osg::Vec3d&, const osg::Vec3d&, double) { return nan; }, true, true},
        {"+Inf", [infinity](const osg::Vec3d&, const osg::Vec3d&, double) { return infinity; }, true, true},
        {"-Inf", [infinity](const osg::Vec3d&, const osg::Vec3d&, double) { return -infinity; }, true, true},
        {"beyond the segment", [length](const osg::Vec3d&, const osg::Vec3d&, double) { return length + 1.0; }, true, true},
    };

    for (const Cast& item : casts)
    {
        SCOPED_TRACE(item.name);

        test::Stand stand;
        stand.settle(test::kHead, step);

        CameraInput input = test::makeInput(test::kHead, step);
        if (item.cast)
            input.cast = item.cast;

        bool sane = true;
        for (int frame = 0; frame < 5; ++frame)
        {
            const test::Step s = stand.step(input);

            sane = sane && test::finiteOutput(s.output) && s.output.collision_error == item.error;
            if (item.at_eyes)
                sane = sane && test::sameVector(s.output.pose.getTrans(), eyes);
            else
                sane = sane && test::sameMatrix(s.output.pose, free_output.pose);
        }

        EXPECT_TRUE(sane);

        // Проверка больше не мешает: вынос возвращается к желаемой длине.
        input.cast = nullptr;
        const test::Step s = stand.step(input);
        EXPECT_FALSE(s.output.collision_error);
        for (int frame = 0; frame < 120; ++frame)
            stand.step(input);

        EXPECT_PRED_FORMAT3(test::VecNear, stand.rig().state().pose.getTrans(), free_output.pose.getTrans(), 1e-9);
    }
}
