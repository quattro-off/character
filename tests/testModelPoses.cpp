// Меши положений: стоя без изменений, сидя опущен и согнут, лежа горизонтальна; рамки руки
// и ружья следуют за положением.

#include "character/ModelParts.h"
#include "character/Character.h"

#include <gtest/gtest.h>

#include <algorithm>

#include "testUtils.h"

using namespace character;

namespace
{
    constexpr double    kDt = 1.0 / 60.0;

    // Верхний или нижний край частей по оси: центр +/- половина размера.
    double      edge(const std::vector<Part>& _parts, int _axis, bool _top)
    {
        double e = _top ? -1e9 : 1e9;
        for (const Part& p : _parts)
        {
            const double v = p.center[_axis] + (_top ? p.size[_axis] : -p.size[_axis]) * 0.5;
            e = _top ? std::max(e, v) : std::min(e, v);
        }
        return e;
    }

    // Довести персонажа до положения: шаги с нулевым направлением - скорость гаснет, положение
    // переключается за время перехода.
    void    pose(Character& _character, EUnitMovementStatus _action)
    {
        for (int i = 0; i < 120; ++i)
            _character.update(kDt, osg::Vec3d(), Gait::walk, _action);
        EXPECT_EQ(_character.locomotion.action(), _action);
    }
}

// Стоя: обычная таблица - 15 частей, стопы на полу, макушка на 32 пикселя.
TEST(ModelPoses, Standing)
{
    const std::vector<Part> parts = body_parts();
    EXPECT_EQ(parts.size(), 15u);
    EXPECT_DOUBLE_EQ(edge(parts, 1, false), 0.0);
    EXPECT_DOUBLE_EQ(edge(parts, 1, true), 32.0);
}

// Пригнувшись - стойка на одном колене: верх опущен на shin_height; правая нога классически -
// колено на полу, бедро вертикально, голень согнута назад, стопа за коленом; левая нога - колено
// выдвинуто вперёд (бедро горизонтально), стопа под коленом.
TEST(ModelPoses, Kneeling)
{
    const std::vector<Part> parts = body_parts(EUnitMovementStatus::move_crouch);
    EXPECT_EQ(parts.size(), 16u);   // классическое колено: голень и стопа за коленом отдельными
    EXPECT_DOUBLE_EQ(edge(parts, 1, true), 32.0 - shin_height);
    EXPECT_DOUBLE_EQ(edge(parts, 1, false), 0.0);

    int shoes = 0;
    bool knee_on_floor = false;
    bool thigh_forward = false;
    for (const Part& p : parts)
    {
        shoes = shoes + (p.material == PartMaterial::shoes ? 1 : 0);
        knee_on_floor = knee_on_floor || (p.material == PartMaterial::trousers
                                       && p.center[1] - p.size[1] * 0.5 == 0.0 && p.center[2] > 0.0);
        thigh_forward = thigh_forward || (p.material == PartMaterial::trousers
                                       && p.size[0] == 12.0 && p.center[2] < 0.0);
    }
    EXPECT_EQ(shoes, 2);   // стопа выдвинутой ноги и стопа за коленом
    EXPECT_TRUE(knee_on_floor);
    EXPECT_TRUE(thigh_forward);
}

// Лежа: тело горизонтально вдоль направления взгляда - стопы на дальнем конце, голова на ближнем,
// лицо вверх; ничего ниже пола.
TEST(ModelPoses, Prone)
{
    const std::vector<Part> parts = body_parts(EUnitMovementStatus::move_prone);
    EXPECT_EQ(parts.size(), 15u);
    EXPECT_GE(edge(parts, 1, false), 0.0);
    EXPECT_LE(edge(parts, 1, true), 10.0);          // голова 8 пикселей с волосами сверху
    // Стопы на дальнем конце, глаза вертикальной головы на ближнем - с выступом face_lift.
    EXPECT_NEAR(edge(parts, 0, false), -22.0, 1e-9);
    EXPECT_NEAR(edge(parts, 0, true), 10.0 + face_lift, 1e-9);
}

// Высота глаз камеры следует за позой: колено опускает голову на shin_height, лёжа глаза
// на вертикальной голове (4.5 пикселя вместо 28.5).
TEST(ModelPoses, EyeHeightFollowsPose)
{
    Character standing;
    const double stand_eye = standing.head().getTrans()[1];

    Character kneeling;
    pose(kneeling, EUnitMovementStatus::move_crouch);
    EXPECT_NEAR(kneeling.head().getTrans()[1], stand_eye - shin_height * kneeling.pixel, 1e-9);

    Character lying;
    pose(lying, EUnitMovementStatus::move_prone);
    EXPECT_NEAR(lying.head().getTrans()[1], stand_eye - (28.5 - 4.5) * lying.pixel, 1e-9);
}

// Рамки следуют за положением: сидя плечо опущено, лежа рука и ружьё лежат вдоль тела.
TEST(ModelPoses, FramesFollowPose)
{
    Character standing;
    const osg::Vec3d shoulder_up = standing.right_arm_frame().getTrans();

    Character kneeling;
    pose(kneeling, EUnitMovementStatus::move_crouch);
    // Стойка на колене опускает верх на shin_height: плечо следом.
    EXPECT_PRED_FORMAT3(test::VecNear, kneeling.right_arm_frame().getTrans()
                      , standing.right_arm_frame().getTrans() - osg::Vec3d(0.0, shin_height * standing.pixel, 0.0)
                      , 1e-9);

    Character lying;
    pose(lying, EUnitMovementStatus::move_prone);
    const osg::Vec3d arm_at = lying.right_arm_frame().getTrans();
    EXPECT_NEAR(arm_at[1], 2.0 * lying.pixel, 1e-9);
    EXPECT_NEAR(arm_at[0], -2.0 * lying.pixel, 1e-9);
    // Рука лежит вдоль тела: ось рамки «вверх» смотрит вдоль +X, ширина - вертикально.
    const osg::Matrixd arm = lying.right_arm_frame();
    EXPECT_NEAR(arm(1, 0), 1.0, 1e-9);
    EXPECT_NEAR(arm(0, 1), -1.0, 1e-9);

    const osg::Vec3d rifle_at = lying.rifle_frame().getTrans();
    EXPECT_NEAR(rifle_at[1], 4.5 * lying.pixel, 1e-9);

    // Лежа с ружьём у плеча: рука поднята вертикально вверх от плеча - ось «к кисти» (-Y рамки)
    // смотрит вверх, ширина руки горизонтально поперёк тела.
    Character lying_rifle;
    pose(lying_rifle, EUnitMovementStatus::move_prone);
    lying_rifle.toggle_rifle();
    const osg::Matrixd arm_up = lying_rifle.right_arm_frame();
    EXPECT_NEAR(arm_up(1, 1), -1.0, 1e-9);
    EXPECT_NEAR(arm_up.getTrans()[1], 2.0 * lying.pixel, 1e-9);
}
