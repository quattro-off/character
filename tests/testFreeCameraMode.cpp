// Независимая свободная камера (ТЗ, 1.1, 14.1): режим, отделённый от персонажа.
// Движение WASD/QE линейное и нормализованное, мышь вращает Yaw/Pitch в пределах,
// Roll всегда ноль. Поле зрения фиксировано (free_camera_fov): принимается при входе
// сразу и не меняется до выхода. Выход - поездка к позе и полю зрения связанного режима
// (ТЗ, 5.10), без скачка. Критерии приёмки 14.1 (пункты 1-12), 11, 13, 21, 22.

#include "testUtils.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace
{

// Значения по умолчанию параметров CameraConfig - отправные точки настройки (ТЗ, раздел 8).
// CameraConfig{} не выражение constant expression (содержит osg::Vec3d), поэтому значения
// зафиксированы здесь; сверка с конфигурацией - в тесте NewParametersAreValidated.
constexpr double    kSpeed = 6.0;                                   // м/с
constexpr double    kSensitivity = 0.0025;                          // рад/px
constexpr double    kPitchLimitDeg = 85.0;                          // град
constexpr double    kFov = 60.0;                                    // град, free_camera_fov
constexpr double    kDt = 1.0 / 60.0;

// Голова с взглядом yaw _yaw_deg и наклоном _pitch_deg, глаза на высоте 1.6 м.
inline osg::Matrixd look_head(double _yaw_deg, double _pitch_deg)
{
    return test::makePose(0.0, 1.6, 0.0, _yaw_deg, _pitch_deg, 0.0);
}

// Кадр свободной камеры: режим включён, прямой ввод нулевой. Цель вида - как у
// садящегося стенда: связанный режим рига продолжается фоном, без лишних переходов.
inline CameraInput free_input(const osg::Matrixd& _eyes, double _dt = kDt, double _view = 1.0)
{
    CameraInput input;
    input.eyes = _eyes;
    input.dt = _dt;
    input.view_target = _view;
    input.free_camera = true;
    return input;
}

// Кадр связанного режима: свободная камера выключена, той же головой и целью вида.
inline CameraInput bound_input(const osg::Matrixd& _eyes, double _dt = kDt, double _view = 1.0)
{
    return test::makeInput(_eyes, _dt, _view, 0.0);
}

// Стенд, вошедший в свободную камеру: сначала садит камеру персонажа на голову,
// затем включает режим свободной камеры. entry_pose - фактическая поза на момент входа.
struct FreeStand
{
    test::Stand  stand;
    osg::Matrixd entry_pose;

    explicit FreeStand(const osg::Matrixd& _eyes, double _view = 1.0)
    {
        const test::Run settled = stand.settle(_eyes, kDt, _view);
        entry_pose = settled.last.output.pose;
        stand.step(free_input(_eyes, kDt, _view));    // кадр входа: поза берётся из предыдущего вывода
    }
};

// Ведёт поездку возврата до конца и возвращает число её кадров (включая последний).
// Поездка без пути заканчивается уже в кадре выхода - тогда остаётся ноль кадров.
int rideBack(test::Stand& _stand, const osg::Matrixd& _eyes)
{
    if (_stand.rig().save().panel.active)
        EXPECT_TRUE(_stand.rig().save().panel.returning_to_character);

    int frames = 0;
    for (; frames < 2000 && _stand.rig().save().panel.active; ++frames)
        _stand.step(bound_input(_eyes));

    EXPECT_LT(frames, 2000);
    EXPECT_FALSE(_stand.rig().save().panel.active);
    return frames;
}

}  // namespace

// Пункт 2 (открепление): перемещение и поворот персонажа не влияют на камеру.
// Пункт 1 (неподвижность персонажа) - логика приложения, проверяется визуальным прогоном.
TEST(FreeCameraMode, DetachesFromCharacter)
{
    const osg::Matrixd eyes = look_head(20.0, -10.0);
    FreeStand free(eyes);

    for (int frame = 0; frame < 120; ++frame)
    {
        // Персонаж «ходит» и «поворачивает голову»: глаза меняются каждый кадр.
        const osg::Matrixd moved = test::makePose(double(frame) * 0.1, 1.6, double(frame % 5) * 0.2
                                          , 20.0 + double(frame) * 3.0, -10.0, 0.0);

        const test::Step step = free.stand.step(free_input(moved));
        EXPECT_LE(test::matrixDifference(step.output.pose, free.entry_pose), 1e-12) << "frame " << frame;
    }
}

// Пункт 3: WASD горизонтально - вдоль проекции взгляда на пол и её правой стороны;
// наклон не добавляет вертикальную составляющую и не влияет на направление.
TEST(FreeCameraMode, MovesAlongHorizontalLook)
{
    const double yaw = 30.0;

    for (const double pitch : {-20.0, 0.0, 20.0})
    {
        SCOPED_TRACE(std::format("pitch {} deg", pitch));

        // W - вперёд: вдоль проекции взгляда на пол (cos(yaw), 0, sin(yaw)).
        FreeStand forward(look_head(yaw, pitch), 0.0);
        const osg::Vec3d before = forward.stand.rig().state().pose.getTrans();

        CameraInput move = free_input(look_head(yaw, pitch));
        move.move_forward = 1.0;
        const osg::Vec3d after = forward.stand.step(move).output.pose.getTrans();
        const osg::Vec3d delta = after - before;

        EXPECT_NEAR(delta[1], 0.0, 1e-12);
        EXPECT_NEAR(delta[0], std::cos(yaw * test::kDeg) * kSpeed * kDt, 1e-12);
        EXPECT_NEAR(delta[2], std::sin(yaw * test::kDeg) * kSpeed * kDt, 1e-12);

        // D - вправо: вдоль горизонтальной правой оси (-sin(yaw), 0, cos(yaw)).
        FreeStand rightward(look_head(yaw, pitch), 0.0);
        const osg::Vec3d before_right = rightward.stand.rig().state().pose.getTrans();

        CameraInput move_right = free_input(look_head(yaw, pitch));
        move_right.move_right = 1.0;
        const osg::Vec3d after_right = rightward.stand.step(move_right).output.pose.getTrans();
        const osg::Vec3d delta_right = after_right - before_right;

        EXPECT_NEAR(delta_right[1], 0.0, 1e-12);
        EXPECT_NEAR(delta_right[0], -std::sin(yaw * test::kDeg) * kSpeed * kDt, 1e-12);
        EXPECT_NEAR(delta_right[2], std::cos(yaw * test::kDeg) * kSpeed * kDt, 1e-12);
    }
}

// Пункт 4: E/Q двигают только по мировой оси Y, независимо от Yaw/Pitch.
TEST(FreeCameraMode, MovesVerticallyAlongWorldY)
{
    const osg::Matrixd eyes = look_head(45.0, 15.0);

    // E - вверх.
    FreeStand rise(eyes, 0.0);
    const osg::Vec3d before = rise.stand.rig().state().pose.getTrans();

    CameraInput up = free_input(eyes);
    up.move_up = 1.0;
    const osg::Vec3d after = rise.stand.step(up).output.pose.getTrans();

    EXPECT_NEAR(after[0], before[0], 1e-12);
    EXPECT_NEAR(after[2], before[2], 1e-12);
    EXPECT_NEAR(after[1] - before[1], kSpeed * kDt, 1e-12);

    // Q - вниз.
    FreeStand fall(eyes, 0.0);
    const osg::Vec3d before_down = fall.stand.rig().state().pose.getTrans();

    CameraInput down = free_input(eyes);
    down.move_up = -1.0;
    const osg::Vec3d after_down = fall.stand.step(down).output.pose.getTrans();

    EXPECT_NEAR(after_down[0], before_down[0], 1e-12);
    EXPECT_NEAR(after_down[2], before_down[2], 1e-12);
    EXPECT_NEAR(after_down[1] - before_down[1], -kSpeed * kDt, 1e-12);
}

// Пункты 5 и 11: нормализация - все комбинации WASD/Q/E за кадр проходят ровно
// speed*dt; диагональные и трёхосевые не быстрее. Прямое движение не включает moving.
TEST(FreeCameraMode, NormalizesAllKeyCombinations)
{
    const osg::Matrixd eyes = look_head(0.0, 0.0);

    // Одиночные оси при yaw = 0: взгляд +X, право +Z, вверх +Y - точные базисные направления.
    {
        FreeStand forward(eyes, 0.0);
        const osg::Vec3d start = forward.stand.rig().state().pose.getTrans();

        CameraInput input = free_input(eyes);
        input.move_forward = 1.0;
        const osg::Vec3d after = forward.stand.step(input).output.pose.getTrans();

        EXPECT_NEAR(after[0] - start[0], kSpeed * kDt, 1e-12);
        EXPECT_NEAR(after[1] - start[1], 0.0, 1e-12);
        EXPECT_NEAR(after[2] - start[2], 0.0, 1e-12);
    }
    {
        FreeStand rightward(eyes, 0.0);
        const osg::Vec3d start = rightward.stand.rig().state().pose.getTrans();

        CameraInput input = free_input(eyes);
        input.move_right = 1.0;
        const osg::Vec3d after = rightward.stand.step(input).output.pose.getTrans();

        EXPECT_NEAR(after[0] - start[0], 0.0, 1e-12);
        EXPECT_NEAR(after[1] - start[1], 0.0, 1e-12);
        EXPECT_NEAR(after[2] - start[2], kSpeed * kDt, 1e-12);
    }
    {
        FreeStand upward(eyes, 0.0);
        const osg::Vec3d start = upward.stand.rig().state().pose.getTrans();

        CameraInput input = free_input(eyes);
        input.move_up = 1.0;
        const osg::Vec3d after = upward.stand.step(input).output.pose.getTrans();

        EXPECT_NEAR(after[0] - start[0], 0.0, 1e-12);
        EXPECT_NEAR(after[1] - start[1], kSpeed * kDt, 1e-12);
        EXPECT_NEAR(after[2] - start[2], 0.0, 1e-12);
    }

    // Все 26 комбинаций: путь за кадр ровно speed*dt, moving не включается.
    FreeStand combo(eyes, 0.0);
    for (int forward = -1; forward <= 1; ++forward)
        for (int right = -1; right <= 1; ++right)
            for (int up = -1; up <= 1; ++up)
            {
                if (forward == 0 && right == 0 && up == 0)
                    continue;

                const osg::Vec3d before = combo.stand.rig().state().pose.getTrans();

                CameraInput input = free_input(eyes);
                input.move_forward = double(forward);
                input.move_right = double(right);
                input.move_up = double(up);

                const test::Step step = combo.stand.step(input);
                const osg::Vec3d after = step.output.pose.getTrans();

                EXPECT_FALSE(step.output.moving) << "прямое движение - не переход";
                EXPECT_NEAR((after - before).length(), kSpeed * kDt, 1e-12)
                    << "fwd " << forward << " right " << right << " up " << up;
            }
}

// Пункт 6: независимость от частоты кадров - удержание W одинаковое время на
// 30, 60 и 144 кадрах/с даёт одинаковое смещение.
TEST(FreeCameraMode, MovementIsFrameRateIndependent)
{
    const osg::Matrixd eyes = look_head(0.0, 0.0);
    constexpr double   seconds = 1.0;

    osg::Vec3d starts[3];
    osg::Vec3d ends[3];
    int run = 0;

    for (const int fps : {30, 60, 144})
    {
        const double dt = 1.0 / double(fps);

        test::Stand stand;
        const test::Run settled = stand.settle(eyes, dt, 0.0);
        starts[run] = settled.last.output.pose.getTrans();

        stand.step(free_input(eyes, dt, 0.0));      // вход, без движения

        CameraInput input = free_input(eyes, dt, 0.0);
        input.move_forward = 1.0;
        for (int frame = 0; frame < fps; ++frame)  // fps кадров - это секунда
            stand.step(input);

        ends[run++] = stand.rig().state().pose.getTrans();
    }

    // Каждый прогон совпадает с аналитикой, и прогон совпадает с прогоном.
    const osg::Vec3d analytic(kSpeed * seconds, 0.0, 0.0);   // взгляд вдоль +X
    const osg::Vec3d first_delta = ends[0] - starts[0];

    for (int i = 0; i < 3; ++i)
    {
        const osg::Vec3d delta = ends[i] - starts[i];

        EXPECT_TRUE(test::VecNear("delta", "analytic", "1e-9", delta, analytic, 1e-9)) << "run " << i;
        EXPECT_TRUE(test::VecNear("delta", "first delta", "1e-9", delta, first_delta, 1e-9)) << "run " << i;
    }
}

// Пункт 7: мышь вращает только Yaw/Pitch; без движения взгляд не меняется
// (удержание и отпускание RMB - логика приложения, проверяется визуальным прогоном).
TEST(FreeCameraMode, MouseTurnsOnlyYawAndPitch)
{
    const osg::Matrixd eyes = look_head(0.0, 0.0);
    FreeStand free(eyes, 0.0);

    // Без движения мыши взгляд не меняется.
    const test::Step quiet = free.stand.step(free_input(eyes));
    const osg::Vec3d quiet_angles = test::anglesOf(quiet.output.pose);
    EXPECT_NEAR(quiet_angles.x, 0.0, 1e-9);
    EXPECT_NEAR(quiet_angles.y, 0.0, 1e-9);
    EXPECT_NEAR(quiet_angles.z, 0.0, 1e-12);

    // Вправо - yaw вправо (100 px * чувствительность), мышь вверх - pitch вверх.
    CameraInput input = free_input(eyes);
    input.mouse_delta = osg::Vec3d(100.0, -50.0, 0.0);
    const test::Step turned = free.stand.step(input);
    const osg::Vec3d angles = test::anglesOf(turned.output.pose);

    EXPECT_NEAR(angles.x, 100.0 * kSensitivity * test::kRad, 1e-9);
    EXPECT_NEAR(angles.y, 50.0 * kSensitivity * test::kRad, 1e-9);
    EXPECT_NEAR(angles.z, 0.0, 1e-12);
}

// Пункт 8: Pitch останавливается на пределе (предел строго меньше 90), Roll ноль
// во всех выходных позах.
TEST(FreeCameraMode, PitchStopsAtLimitAndRollIsZero)
{
    const osg::Matrixd eyes = look_head(0.0, 0.0);
    FreeStand free(eyes, 0.0);

    // Огромное движение мыши вверх: pitch встаёт точно на +85 градусов.
    CameraInput up = free_input(eyes);
    up.mouse_delta = osg::Vec3d(0.0, -1e6, 0.0);
    const osg::Vec3d up_angles = test::anglesOf(free.stand.step(up).output.pose);
    EXPECT_NEAR(up_angles.y, kPitchLimitDeg, 1e-9);
    EXPECT_NEAR(up_angles.z, 0.0, 1e-12);

    // Вниз - на -85 градусов; продолжение движения в ту же сторону предел не превышает.
    CameraInput down = free_input(eyes);
    down.mouse_delta = osg::Vec3d(0.0, 1e6, 0.0);
    const osg::Vec3d down_angles = test::anglesOf(free.stand.step(down).output.pose);
    EXPECT_NEAR(down_angles.y, -kPitchLimitDeg, 1e-9);

    CameraInput more = free_input(eyes);
    more.mouse_delta = osg::Vec3d(0.0, -1e6, 0.0);
    const osg::Vec3d more_angles = test::anglesOf(free.stand.step(more).output.pose);
    EXPECT_NEAR(more_angles.y, kPitchLimitDeg, 1e-9);
}

// Пункт 10 (Apply): поездка в позу, заданную GUI; во время поездки Roll ноль, FOV постоянен,
// moving включён. В конце поза побитово равна целевой - двухугловой, без крена. Random - логика приложения.
TEST(FreeCameraMode, ApplyPoseTripsWithoutRoll)
{
    const osg::Matrixd eyes = look_head(20.0, -10.0);
    FreeStand free(eyes, 0.0);                               // вход из первого вида: до входа FOV 70°
    EXPECT_EQ(free.stand.rig().state().fovy, kFov);          // поле зрения фиксировано и принято при входе

    const osg::Matrixd target = test::makePose(5.0, 2.5, -3.0, 90.0, 30.0, 0.0);
    const osg::Matrixd expected = test::levelPose(target, free.stand.rig().save().last_yaw_pitch[0]);
    free.stand.rig().set_panel_target(target);

    bool    saw_moving = false;
    osg::Matrixd final_pose;

    for (int frame = 0; frame < 2000; ++frame)
    {
        const test::Step step = free.stand.step(free_input(eyes, kDt, 0.0));
        final_pose = step.output.pose;
        saw_moving = saw_moving || step.output.moving;

        // Во время поездки нет Roll: ориентация двухугловая.
        EXPECT_NEAR(test::anglesOf(step.output.pose).z, 0.0, 1e-9) << "frame " << frame;
        EXPECT_EQ(step.output.fovy, kFov) << "frame " << frame;

        if (!step.output.moving)
            break;
    }

    EXPECT_TRUE(saw_moving) << "поездка должна была идти";
    ASSERT_PRED_FORMAT2(test::PoseIs, final_pose, expected);
    EXPECT_NEAR(test::anglesOf(final_pose).x, 90.0, 1e-9);
    EXPECT_NEAR(test::anglesOf(final_pose).y, 30.0, 1e-9);
    EXPECT_EQ(free.stand.rig().state().fovy, kFov);          // FOV не изменился
    EXPECT_FALSE(free.stand.rig().save().panel.active);      // поездка усвоена состоянием свободной камеры
    EXPECT_TRUE(free.stand.rig().save().free_camera.active);
}

// ТЗ, 1.1: Apply проходит валидацию и ограничение Pitch - цель поездки в свободной камере не выходит
// за предел наклона свободной камеры, даже если переданная поза наклонена сильнее.
TEST(FreeCameraMode, ApplyPitchStaysWithinFreeCameraLimit)
{
    FreeStand free(look_head(0.0, 0.0), 0.0);

    free.stand.rig().set_panel_target(test::makePose(2.0, 2.0, 1.0, 45.0, 89.0, 0.0));

    const CameraState start = free.stand.rig().save();
    EXPECT_EQ(start.panel.channels[test::channel_pitch].target, kPitchLimitDeg * test::kDeg);
    EXPECT_NEAR(test::anglesOf(start.panel.target_pose).y, kPitchLimitDeg, 1e-9);

    const osg::Matrixd eyes = look_head(0.0, 0.0);
    for (int frame = 0; frame < 2000; ++frame)
    {
        const test::Step step = free.stand.step(free_input(eyes));
        ASSERT_TRUE(step.state.free_camera.active) << "frame " << frame;
        if (!step.output.moving)
            break;
    }

    const CameraState done = free.stand.rig().save();
    EXPECT_EQ(done.free_camera.pitch, kPitchLimitDeg * test::kDeg);
    EXPECT_PRED_FORMAT2(test::PoseIs, free.stand.rig().state().pose, start.panel.target_pose);
}

// Пункт 10 (движение не задерживается): WASD во время поездки - поездка отменяется,
// камера продолжает с достигнутой позы: смещение за кадр ровно speed*dt, без скачка.
TEST(FreeCameraMode, DirectInputCancelsPoseTrip)
{
    const osg::Matrixd eyes = look_head(20.0, -10.0);
    FreeStand free(eyes, 1.0);

    const osg::Matrixd target = test::makePose(5.0, 2.5, -3.0, 90.0, 30.0, 0.0);
    free.stand.rig().set_panel_target(target);

    // Кадры полёта - камера уже на пути.
    test::Step last_flight;
    for (int frame = 0; frame < 20; ++frame)
        last_flight = free.stand.step(free_input(eyes));
    EXPECT_TRUE(last_flight.output.moving);

    // WASD во время поездки: поездка отменяется; смещение за кадр - ровно speed*dt.
    CameraInput input = free_input(eyes);
    input.move_forward = 1.0;
    const test::Step cancelled = free.stand.step(input);

    const osg::Vec3d delta = cancelled.output.pose.getTrans() - last_flight.output.pose.getTrans();
    EXPECT_NEAR(delta.length(), kSpeed * kDt, 1e-12);
    EXPECT_FALSE(cancelled.output.moving);

    // Следующий кадр - то же движение: камера продолжает с достигнутой позы.
    const test::Step after = free.stand.step(input);
    const osg::Vec3d delta_after = after.output.pose.getTrans() - cancelled.output.pose.getTrans();
    EXPECT_NEAR(delta_after.length(), kSpeed * kDt, 1e-12);
}

// Пункт 12: вход сохраняет текущую фактическую позу камеры как начальную. Выход не изменяет состояние
// персонажа: камера возвращается к позе связанного режима поездкой (ТЗ, 5.10), начинается в кадре выхода
// и в конце побитово равна выходу решателя состояний; поле зрения - связанного режима. Движение свободной
// камеры в камеру персонажа не уносится.
TEST(FreeCameraMode, EntryKeepsPoseAndExitRidesBack)
{
    const osg::Matrixd eyes = look_head(20.0, -10.0);

    test::Stand stand;
    const test::Run settled = stand.settle(eyes, kDt, 1.0);
    const osg::Matrixd p1 = settled.last.output.pose;

    // Вход: начальная поза - текущая фактическая поза камеры.
    const test::Step entry = stand.step(free_input(eyes));
    EXPECT_PRED_FORMAT2(test::PoseIs, entry.output.pose, p1);

    // Уводим камеру в свободной камере.
    CameraInput move = free_input(eyes);
    move.move_forward = 1.0;
    for (int frame = 0; frame < 30; ++frame)
        stand.step(move);
    const osg::Matrixd moved = stand.rig().state().pose;
    ASSERT_GT(test::matrixDifference(moved, p1), 0.1);

    // Выход: поездка возврата начинается в этом же кадре - без скачка.
    const test::Step leaving = stand.step(bound_input(eyes));
    EXPECT_TRUE(leaving.state.panel.active);
    EXPECT_TRUE(leaving.state.panel.returning_to_character);
    EXPECT_FALSE(leaving.state.free_camera.active);
    EXPECT_TRUE(leaving.output.moving);
    EXPECT_LE((leaving.output.pose.getTrans() - moved.getTrans()).length(), (kSpeed + 4.0) * kDt);

    const int frames = rideBack(stand, eyes);

    // Кадр выхода - первый кадр поездки; вся поездка не длиннее τ плюс один кадр.
    EXPECT_LE(double(frames + 1) * kDt, leaving.state.panel.segment_duration + kDt + 1e-9);

    const CameraOutput back = stand.rig().state();
    EXPECT_PRED_FORMAT2(test::PoseIs, back.pose, p1);
    EXPECT_EQ(back.fovy, settled.last.output.fovy);
    EXPECT_FALSE(back.moving);
    EXPECT_FALSE(back.hide_body);
}

// ТЗ, 5.10 (выход), Р-17, критерий 13: follow() из свободной камеры - поездка к позе и полю зрения связанного
// режима, без скачка. С начала follow() свободная камера закрыта для ввода: движение и мышь её не двигают -
// выход побитово тот же, что и без них. Поездка заканчивается за τ плюс один кадр; в последнем кадре поза
// побитово равна выходу решателя состояний персонажа, FOV - значению связанного режима.
TEST(FreeCameraMode, FollowRidesBackAndClosesInput)
{
    const osg::Matrixd eyes = look_head(20.0, -10.0);

    // Эталон: камера персонажа в первом виде (FOV 70°).
    test::Stand reference;
    const test::Run settled = reference.settle(eyes, kDt, 0.0, 0.0);
    const CameraOutput first = settled.last.output;
    ASSERT_NE(first.fovy, kFov);

    // Свободная камера уехала и повернулась.
    FreeStand free(eyes, 0.0);
    CameraInput move = free_input(eyes, kDt, 0.0);          // цель вида - первого, как у стенда
    move.move_forward = 1.0;
    move.move_right = -1.0;
    CameraInput turn = move;
    turn.mouse_delta = osg::Vec3d(60.0, 20.0, 0.0);        // один раз повернулась...
    free.stand.step(turn);
    for (int frame = 0; frame < 40; ++frame)
        free.stand.step(move);                             // ...и уехала по прямой
    const test::Step away = free.stand.step(free_input(eyes, kDt, 0.0));
    ASSERT_GT((away.output.pose.getTrans() - first.pose.getTrans()).length(), 1.0);

    free.stand.rig().follow(0.0, 0.0);

    // Свободная камера закрыта: режим выключен, поездка возврата идёт.
    const CameraState start = free.stand.rig().save();
    EXPECT_FALSE(start.free_camera.active);
    EXPECT_TRUE(start.panel.active);
    EXPECT_TRUE(start.panel.returning_to_character);
    const double tau = start.panel.segment_duration;

    // Ввод свободной камеры во время поездки: движение и мышь. Близнец идёт без них.
    CameraInput noise = bound_input(eyes, kDt, 0.0);
    noise.move_forward = 1.0;
    noise.move_right = 1.0;
    noise.move_up = 1.0;
    noise.mouse_delta = osg::Vec3d(300.0, -300.0, 0.0);

    test::Stand twin;
    twin.restore(start);

    int frames = 0;
    test::Step last;
    for (; frames < 2000; ++frames)
    {
        last = free.stand.step(noise);
        const test::Step quiet = twin.step(bound_input(eyes, kDt, 0.0));

        ASSERT_PRED_FORMAT2(test::OutputIs, last.output, quiet.output) << "frame " << frames;
        if (!last.state.panel.active)
            break;
    }

    EXPECT_LT(frames, 2000);
    EXPECT_LE(double(frames + 1) * kDt, tau + kDt + 1e-9);
    EXPECT_GE(double(frames + 1) * kDt, tau - kDt - 1e-9);

    test::note(std::format("free camera exit: ride back {:.4f} s, tau {:.4f} s, FOV {} -> {} -> {} deg",
                           double(frames + 1) * kDt, tau, away.output.fovy, kFov, first.fovy));
    ASSERT_PRED_FORMAT2(test::PoseIs, last.output.pose, first.pose);
    EXPECT_EQ(last.output.fovy, first.fovy);
    EXPECT_FALSE(last.output.moving);
    EXPECT_FALSE(last.state.panel.active);
    EXPECT_FALSE(last.state.free_camera.active);
}

// ТЗ, 5.10 (выход), Р-17: выход к другому виду - одно движение. Связанный режим не замирает на время поездки
// возврата: переходы вида и прицела идут, а цель поездки - поза камеры персонажа, пересчитываемая каждый кадр
// (правило движущейся цели). Камера приходит сразу в позу и поле зрения выбранного вида, а не в позу прежнего
// вида с последующим переходом. Переход вида закончился раньше поездки: её последний кадр - готовая поза
// выбранного вида, без остаточного движения.
TEST(FreeCameraMode, ExitTowardAnotherViewIsOneMotion)
{
    struct Case
    {
        const char* name;
        double      from;               // вид, из которого вошли в свободную камеру
        double      to;                 // вид, к которому выходят
    };

    const Case cases[] = {
        {"first person to third person", 0.0, 1.0},
        {"third person to first person", 1.0, 0.0},
    };

    const osg::Matrixd eyes = look_head(20.0, -10.0);

    for (const Case& item : cases)
    {
        SCOPED_TRACE(item.name);

        // Эталон: камера персонажа в виде, к которому выходят.
        test::Stand reference;
        const test::Run settled = reference.settle(eyes, kDt, item.to, 0.0);
        const CameraOutput goal = settled.last.output;
        ASSERT_FALSE(goal.moving);

        FreeStand free(eyes, item.from);
        CameraInput move = free_input(eyes, kDt, item.from);
        move.move_forward = 1.0;
        move.move_right = -1.0;
        for (int frame = 0; frame < 60; ++frame)
            free.stand.step(move);                  // камера уехала на 6 м от точки глаз

        const test::Step leaving = free.stand.step(bound_input(eyes, kDt, item.to));
        ASSERT_TRUE(leaving.state.panel.active);
        ASSERT_TRUE(leaving.state.panel.returning_to_character);
        EXPECT_EQ(leaving.state.view.value, item.from);       // кадр выхода: вид ещё не тронулся, цель - новая
        EXPECT_EQ(leaving.state.view_goal, item.to);
        const double tau = leaving.state.panel.segment_duration;
        ASSERT_GT(tau, 0.5);

        bool turned = false;
        int frames = 0;
        test::Step last = leaving;
        for (; frames < 2000 && last.state.panel.active; ++frames)
        {
            last = free.stand.step(bound_input(eyes, kDt, item.to));

            // Переход вида идёт на фоне поездки.
            if (last.state.panel.active && last.state.view.value != item.from)
                turned = true;
        }

        EXPECT_TRUE(turned);
        EXPECT_LT(frames, 2000);
        EXPECT_LE(double(frames + 1) * kDt, tau + kDt + 1e-9);
        EXPECT_GE(double(frames + 1) * kDt, tau - kDt - 1e-9);

        // Поездка закончилась в позе и поле зрения выбранного вида.
        EXPECT_EQ(last.state.view.value, item.to);
        EXPECT_FALSE(last.state.view.active);
        EXPECT_FALSE(last.state.panel.active);
        EXPECT_FALSE(last.state.free_camera.active);
        EXPECT_FALSE(last.output.moving);
        EXPECT_LE(test::matrixDifference(last.output.pose, goal.pose), 1e-12);
        EXPECT_EQ(last.output.fovy, goal.fovy);
        EXPECT_EQ(last.output.hide_body, goal.hide_body);

        test::note(std::format("free camera exit {} -> {}: ride {:.4f} s, tau {:.4f} s, FOV at the end {} deg",
                               item.from, item.to, double(frames + 1) * kDt, tau, last.output.fovy));
    }
}

// ТЗ, 5.10 (выход), критерий 13: переход вида длится дольше поездки. Вошли из орбитальной камеры и отъехали
// на 1,4 м (τ = 0,35 с), а выход к первому виду идёт через третий вид двумя отрезками. Поездка заканчивается
// посреди перехода: её последний кадр - побитово выход решателя состояний в том же кадре (эталон - та же камера
// персонажа без свободной камеры), и переход продолжается.
TEST(FreeCameraMode, ExitRideEndsInsideAViewTransition)
{
    const osg::Matrixd eyes = look_head(20.0, -10.0);

    // Эталон - решатель состояний персонажа с той же целью вида в том же кадре.
    test::Stand reference;
    reference.settle(eyes, kDt, 2.0, 0.0);

    FreeStand free(eyes, 2.0);
    CameraInput move = free_input(eyes, kDt, 2.0);
    move.move_forward = 1.0;
    for (int frame = 0; frame < 14; ++frame)
        free.stand.step(move);

    const test::Step leaving = free.stand.step(bound_input(eyes, kDt, 0.0));
    reference.step(test::makeInput(eyes, kDt, 0.0, 0.0));
    ASSERT_TRUE(leaving.state.panel.active);
    const double tau = leaving.state.panel.segment_duration;
    ASSERT_GT(tau, 0.3 + 1e-9);

    int frames = 0;
    test::Step last = leaving;
    osg::Vec3d previous_ride = last.output.pose.getTrans();
    osg::Vec3d previous_solver = reference.rig().state().pose.getTrans();
    for (; frames < 2000 && last.state.panel.active; ++frames)
    {
        previous_ride = last.output.pose.getTrans();
        previous_solver = reference.rig().state().pose.getTrans();

        last = free.stand.step(bound_input(eyes, kDt, 0.0));
        reference.step(test::makeInput(eyes, kDt, 0.0, 0.0));
    }

    EXPECT_LT(frames, 2000);
    EXPECT_LE(double(frames + 1) * kDt, tau + kDt + 1e-9);
    EXPECT_GE(double(frames + 1) * kDt, tau - kDt - 1e-9);

    // Поездка закончилась, а переход вида ещё идёт (уже вторым отрезком - от третьего вида к первому).
    EXPECT_TRUE(last.state.view.active);
    EXPECT_TRUE(last.output.moving);
    EXPECT_GT(last.state.view.value, 0.0);
    EXPECT_LT(last.state.view.value, 2.0);
    EXPECT_EQ(last.state.view.value, reference.rig().save().view.value);
    EXPECT_PRED_FORMAT2(test::PoseIs, last.output.pose, reference.rig().state().pose);
    EXPECT_EQ(last.output.fovy, reference.rig().state().fovy);

    // Скорость камеры в последнем кадре поездки - скорость самой целевой позы (камера догоняет её к концу
    // поездки), так что следующий кадр решателя состояний продолжает то же движение.
    const osg::Vec3d ride_velocity = (last.output.pose.getTrans() - previous_ride) / kDt;
    const osg::Vec3d solver_velocity = (reference.rig().state().pose.getTrans() - previous_solver) / kDt;
    test::note(std::format("free camera exit inside a view transition: ride {:.4f} s, tau {:.4f} s, view {}, ride speed {:.3f} m/s, solver speed {:.3f} m/s",
                           double(frames + 1) * kDt, tau, last.state.view.value, ride_velocity.length(), solver_velocity.length()));
    EXPECT_NEAR(ride_velocity.length(), solver_velocity.length(), 0.1 * solver_velocity.length());

    const test::Step next = free.stand.step(bound_input(eyes, kDt, 0.0));
    reference.step(test::makeInput(eyes, kDt, 0.0, 0.0));
    EXPECT_TRUE(next.output.moving);
    EXPECT_PRED_FORMAT2(test::PoseIs, next.output.pose, reference.rig().state().pose);
}

// ТЗ, критерий 13: выход к движущемуся персонажу не оттягивает конец поездки - она заканчивается за τ плюс
// один кадр, и в последнем кадре поза побитово равна выходу решателя состояний в том же кадре.
TEST(FreeCameraMode, ExitRideEndsWithMovingCharacter)
{
    constexpr double    speed = 5.0;
    const osg::Matrixd start = test::makePose(0.0, 1.6, 0.0, 0.0, 0.0, 0.0);
    const auto head_at = [speed](int _frame)
        {
            return test::makePose(speed * kDt * double(_frame), 1.6, 0.0, 0.0, 0.0, 0.0);
        };

    // Эталон - решатель состояний персонажа с теми же входами.
    test::Stand solver;
    const test::Run settled = solver.settle(start, kDt);
    const CameraState rest = settled.last.state;

    test::Stand ride;
    ride.restore(rest);
    ride.step(free_input(start));                         // вход
    CameraInput away = free_input(start);
    away.move_forward = 1.0;
    away.move_right = -1.0;
    for (int frame = 0; frame < 30; ++frame)
        ride.step(away);                                  // камера отъехала, персонаж неподвижен
    ride.step(free_input(start));

    // Персонаж пошёл - и в том же кадре игрок покинул свободную камеру.
    double tau = 0.0;
    bool ended = false;
    int frames = 0;
    osg::Vec3d previous_ride = ride.rig().state().pose.getTrans();
    osg::Vec3d previous_solver = solver.rig().state().pose.getTrans();
    for (; frames < 2000; ++frames)
    {
        const osg::Matrixd head = head_at(frames);
        const test::Step a = ride.step(bound_input(head));
        const test::Step b = solver.step(head, kDt, 1.0, 0.0);
        if (frames == 0)
        {
            tau = a.state.panel.segment_duration;
            ASSERT_TRUE(tau > 0.0);
        }

        if (a.state.panel.active)
        {
            previous_ride = a.output.pose.getTrans();
            previous_solver = b.output.pose.getTrans();
            continue;
        }

        // Последний кадр поездки: сама целевая поза; скорость камеры - скорость этой позы.
        const osg::Vec3d ride_velocity = (a.output.pose.getTrans() - previous_ride) * (1.0 / kDt);
        const osg::Vec3d solver_velocity = (b.output.pose.getTrans() - previous_solver) * (1.0 / kDt);

        EXPECT_PRED_FORMAT2(test::PoseIs, a.output.pose, b.output.pose);
        EXPECT_EQ(a.output.fovy, b.output.fovy);
        EXPECT_LE((ride_velocity - solver_velocity).length(), 0.1 * solver_velocity.length() + 1e-9);
        ended = true;
        break;
    }

    const double elapsed = double(frames + 1) * kDt;
    test::note(std::format("free camera exit to a character walking {} m/s: ride {:.4f} s, tau {:.4f} s", speed, elapsed, tau));
    EXPECT_TRUE(ended);
    EXPECT_LE(elapsed, tau + kDt + 1e-9);
    EXPECT_GE(elapsed, tau - kDt - 1e-9);
}

// ТЗ, 5.10: при явном переназначении цели отрезки начинаются от текущих значений и скоростей - поездка
// возврата несёт скорость свободной камеры (6 м/с вдоль +X), а не стартует из покоя.
TEST(FreeCameraMode, ExitRideCarriesFreeCameraVelocity)
{
    const osg::Matrixd eyes = look_head(0.0, 0.0);
    FreeStand free(eyes, 0.0);

    CameraInput move = free_input(eyes, kDt, 0.0);          // цель вида - первого, как у стенда
    move.move_forward = 1.0;
    for (int frame = 0; frame < 10; ++frame)
        free.stand.step(move);

    const CameraState moving = free.stand.rig().save();
    osg::Vec3d velocity;
    for (int axis = 0; axis < 3; ++axis)
        velocity[axis] = (moving.last_pose.getTrans() - moving.earlier_pose.getTrans())[axis] / kDt;   // то же деление, что у рига
    ASSERT_NEAR(velocity.length(), kSpeed, 1e-9);

    // Выход: поездка возврата в том же кадре.
    const test::Step leaving = free.stand.step(bound_input(eyes));
    ASSERT_TRUE(leaving.state.panel.returning_to_character);

    for (int axis = 0; axis < 3; ++axis)
        EXPECT_EQ(leaving.state.panel.channels[axis].start_velocity, velocity[axis]) << "axis " << axis;

    // То же через явный follow(): скорость та же.
    FreeStand again(eyes, 0.0);
    for (int frame = 0; frame < 10; ++frame)
        again.stand.step(move);
    const CameraState moving_again = again.stand.rig().save();
    again.stand.rig().follow(1.0, 0.0);

    for (int axis = 0; axis < 3; ++axis)
        EXPECT_EQ(again.stand.rig().save().panel.channels[axis].start_velocity,
                  (moving_again.last_pose.getTrans() - moving_again.earlier_pose.getTrans())[axis] / kDt) << "axis " << axis;
}

// ТЗ, 7 (контракт teleport): на поездку позы телепорт не действует только внутри свободной камеры. Поездка
// возврата идёт уже вне её: телепорт отменяет поездку, как любую другую, - камера сразу в новой позе персонажа.
TEST(FreeCameraMode, TeleportDuringReturnRideCancelsIt)
{
    const osg::Matrixd eyes = look_head(20.0, -10.0);
    const osg::Matrixd elsewhere = test::makePose(6.0, 1.6, -4.0, 140.0, 25.0, 0.0);
    FreeStand free(eyes);

    CameraInput move = free_input(eyes);
    move.move_forward = 1.0;
    for (int frame = 0; frame < 20; ++frame)
        free.stand.step(move);

    ASSERT_TRUE(free.stand.step(bound_input(eyes)).state.panel.active);

    free.stand.watch(false);
    free.stand.rig().teleport(elsewhere);
    const CameraState state = free.stand.rig().save();

    EXPECT_FALSE(state.panel.active);
    EXPECT_FALSE(state.free_camera.active);

    // Следующий вывод - третий вид в новой точке глаз (тот же, что выдал телепорт), без остаточного движения.
    const test::Step s = free.stand.step(bound_input(elsewhere));
    EXPECT_PRED_FORMAT2(test::PoseIs, s.output.pose, state.last_pose);
    EXPECT_FALSE(s.output.moving);
    EXPECT_FALSE(s.state.panel.active);
}

// ТЗ, 1.1 (разделение орбитальных и свободных каналов): приращения каналов
// орбитальной камеры не действуют в свободной камере.
TEST(FreeCameraMode, OrbitChannelsDoNotActInFreeCamera)
{
    const osg::Matrixd eyes = look_head(0.0, 0.0);
    FreeStand free(eyes, 0.0);

    const osg::Matrixd pose0 = free.stand.rig().state().pose;

    CameraInput input = free_input(eyes);
    input.free_yaw_delta = 1.0;
    input.free_pitch_delta = 0.5;
    input.free_distance_delta = 2.0;

    for (int frame = 0; frame < 60; ++frame)
    {
        const test::Step step = free.stand.step(input);
        EXPECT_LE(test::matrixDifference(step.output.pose, pose0), 1e-12) << "frame " << frame;
    }
}

// ТЗ, 1.1, Р-9, критерий 11: поле зрения свободной камеры фиксировано - free_camera_fov. Оно принимается
// при входе сразу, без перехода, из любого связанного состояния (в том числе из прицела с другим полем
// зрения) и остаётся неизменным при перемещении, вращении и поездке позы.
TEST(FreeCameraMode, FieldOfViewIsFixed)
{
    const osg::Matrixd eyes = look_head(0.0, 0.0);

    // Вход из каждого состояния: FOV сразу free_camera_fov.
    for (const test::ViewState& view : test::kViews)
    {
        SCOPED_TRACE(view.name);

        test::Stand stand;
        stand.settle(eyes, kDt, view.view, view.aim);

        const test::Step entry = stand.step(free_input(eyes, kDt, view.view));
        EXPECT_EQ(entry.output.fovy, kFov);
        EXPECT_EQ(entry.state.free_camera.fovy, kFov);
    }

    // Движение и вращение FOV не меняют.
    FreeStand free(eyes, 0.0);          // первый вид: до входа FOV 70°
    CameraInput input = free_input(eyes, kDt, 0.0);          // цель вида - первого, как у стенда
    input.move_forward = 1.0;
    input.mouse_delta = osg::Vec3d(100.0, -50.0, 0.0);
    EXPECT_EQ(free.stand.step(input).output.fovy, kFov);

    // Поездка позы: целевой FOV - тот же фиксированный, поэтому FOV постоянен на всём пути.
    free.stand.rig().set_panel_target(test::makePose(3.0, 2.0, 0.0, 45.0, 10.0, 0.0));
    EXPECT_EQ(free.stand.rig().save().panel.channels[test::channel_tan].active, false);   // каналу tan(fov/2) идти некуда

    for (int frame = 0; frame < 2000; ++frame)
    {
        const test::Step step = free.stand.step(free_input(eyes, kDt, 0.0));
        EXPECT_EQ(step.output.fovy, kFov) << "frame " << frame;
        if (!step.output.moving)
            break;
    }
}

// ТЗ, 1.1: изменение конфигурационного free_camera_fov применяется только при следующем входе в режим -
// в активном режиме поле зрения остаётся прежним.
TEST(FreeCameraMode, FieldOfViewChangeAppliesAtNextEntry)
{
    const osg::Matrixd eyes = look_head(0.0, 0.0);
    FreeStand free(eyes);

    CameraConfig config;
    config.free_camera_fov = 75.0;
    ASSERT_TRUE(free.stand.rig().set_config(config).has_value());

    EXPECT_EQ(free.stand.step(free_input(eyes)).output.fovy, kFov);

    // Выход и повторный вход: новое значение.
    free.stand.step(bound_input(eyes));
    rideBack(free.stand, eyes);
    ASSERT_FALSE(free.stand.rig().save().free_camera.active);

    EXPECT_EQ(free.stand.step(free_input(eyes)).output.fovy, 75.0);
}

// Вход до первого вывода камеры: поза берётся из точки глаз, FOV - свободной камеры.
TEST(FreeCameraMode, EntryBeforeFirstOutputTakesEyePose)
{
    const osg::Matrixd eyes = test::kLevelHead;      // взгляд вдоль +X, глаза на 1,6 м
    CameraRig rig = test::makeRig();                 // третий вид, кадров ещё не было

    CameraInput input;
    input.eyes = eyes;
    input.dt = kDt;
    input.free_camera = true;

    const CameraOutput out = rig.update(input);

    EXPECT_NEAR(out.pose.getTrans()[1], 1.6, 1e-12);
    EXPECT_PRED_FORMAT2(test::PoseIs, out.pose, test::levelPose(eyes));
    EXPECT_NEAR(out.fovy, kFov, 1e-12);
    EXPECT_FALSE(out.hide_body);
}

// ТЗ, 7 (контракт teleport): телепорт персонажа не влияет на независимую свободную
// камеру; персонаж при этом всегда показан.
TEST(FreeCameraMode, TeleportKeepsFreeCamera)
{
    const osg::Matrixd eyes = look_head(20.0, -10.0);
    FreeStand free(eyes, 0.0);       // первый вид

    const osg::Matrixd pose0 = free.stand.rig().state().pose;

    // Телепорт персонажа в противоположную точку сцены.
    free.stand.rig().teleport(look_head(90.0, 0.0));
    const test::Step after = free.stand.step(free_input(look_head(90.0, 0.0)));

    EXPECT_LE(test::matrixDifference(after.output.pose, pose0), 1e-12);
    EXPECT_FALSE(after.output.hide_body);
}

// ТЗ, 1.1 и 7 (контракт teleport): телепорт персонажа посреди поездки позы свободной камеры не отменяет
// поездку и не двигает камеру - она отделена от персонажа. Отмена поездки отбрасывала камеру к позе
// до её начала (около 2 м). Поездка заканчивается точно в цели.   // ТЗ, критерий 14.1.2
TEST(FreeCameraMode, TeleportDuringPoseRideKeepsTheRide)
{
    const osg::Matrixd eyes = look_head(20.0, -10.0);
    const osg::Matrixd elsewhere = test::makePose(6.0, 1.6, -4.0, 140.0, 25.0, 0.0);
    const osg::Matrixd target = test::makePose(5.0, 2.5, -3.0, 90.0, 30.0, 0.0);
    FreeStand free(eyes, 1.0);

    free.stand.rig().set_panel_target(target);

    test::Step before;
    for (int frame = 0; frame < 20; ++frame)
        before = free.stand.step(free_input(eyes));
    ASSERT_TRUE(before.output.moving);

    // Персонаж телепортирован в другой конец сцены: вывод тот же, поездка активна.
    free.stand.rig().teleport(elsewhere);

    const CameraOutput right_after = free.stand.rig().state();
    EXPECT_LE(test::matrixDifference(right_after.pose, before.output.pose), 1e-12);
    EXPECT_TRUE(free.stand.rig().save().panel.active);
    EXPECT_TRUE(free.stand.rig().save().free_camera.active);

    // Поездка идёт дальше без скачка и заканчивается точно в цели.
    osg::Vec3d previous = right_after.pose.getTrans();
    bool moving = false;
    osg::Matrixd final_pose;
    for (int frame = 0; frame < 2000; ++frame)
    {
        const test::Step step = free.stand.step(free_input(elsewhere));
        EXPECT_LE((step.output.pose.getTrans() - previous).length(), 0.2) << "frame " << frame;

        previous = step.output.pose.getTrans();
        final_pose = step.output.pose;
        if (!step.output.moving)
            break;

        moving = true;
        EXPECT_TRUE(step.state.panel.active) << "frame " << frame;
    }

    EXPECT_TRUE(moving);
    EXPECT_LE(test::matrixDifference(final_pose, target), 1e-9);
}

// ТЗ, критерий 22: снимок, сделанный посреди свободной камеры (движение и поездка
// позы), восстанавливается и продолжает вывод побитово так же.
TEST(FreeCameraMode, SnapshotMidFreeCameraContinuesIdentically)
{
    const osg::Matrixd eyes = look_head(20.0, -10.0);
    const osg::Matrixd target = test::makePose(5.0, 2.5, -3.0, 90.0, 30.0, 0.0);

    CameraInput move = free_input(eyes);
    move.move_forward = 1.0;
    move.mouse_delta = osg::Vec3d(10.0, -5.0, 0.0);

    const auto prefix = [&eyes, &target, &move](test::Stand& _stand)
        {
            const test::Run settled = _stand.settle(eyes, kDt, 0.0);
            _stand.step(free_input(eyes));                    // вход
            for (int frame = 0; frame < 10; ++frame)
                _stand.step(move);                            // движение и вращение
            _stand.rig().set_panel_target(target);
            for (int frame = 0; frame < 30; ++frame)
                _stand.step(free_input(eyes));                // середина поездки
        };

    test::Stand a;
    prefix(a);
    const CameraState state_a = a.rig().save();

    test::Stand b;
    prefix(b);
    EXPECT_PRED_FORMAT2(test::StateIs, b.rig().save(), state_a) << "prefixes must agree";

    b.restore(a.rig().save());
    EXPECT_PRED_FORMAT2(test::StateIs, b.rig().save(), state_a) << "restore must be exact";

    const test::Step last_a = a.step(move);               // отмена поездки движением
    const test::Step last_b = b.step(move);

    EXPECT_PRED_FORMAT2(test::OutputIs, last_b.output, last_a.output);

    // Дальнейшие кадры тоже совпадают побитово.
    for (int frame = 0; frame < 60; ++frame)
    {
        const test::Step sa = a.step(free_input(eyes));
        const test::Step sb = b.step(free_input(eyes));
        EXPECT_PRED_FORMAT2(test::OutputIs, sb.output, sa.output) << "frame " << frame;
    }
}

// ТЗ, критерий 22: снимок посреди поездки возврата из свободной камеры восстанавливается и продолжает
// вывод побитово так же.
TEST(FreeCameraMode, SnapshotMidReturnRideContinuesIdentically)
{
    const osg::Matrixd eyes = look_head(20.0, -10.0);

    test::Stand continuous;

    const auto prefix = [&eyes](test::Stand& _stand)
        {
            _stand.settle(eyes, kDt);
            _stand.step(free_input(eyes));
            CameraInput move = free_input(eyes);
            move.move_forward = 1.0;
            move.mouse_delta = osg::Vec3d(40.0, 10.0, 0.0);
            for (int frame = 0; frame < 15; ++frame)
                _stand.step(move);
            _stand.step(bound_input(eyes));                  // выход: поездка возврата
            for (int frame = 0; frame < 8; ++frame)
                _stand.step(bound_input(eyes));              // середина поездки возврата
        };

    prefix(continuous);
    const CameraState snapshot = continuous.rig().save();
    ASSERT_TRUE(snapshot.panel.active);
    ASSERT_TRUE(snapshot.panel.returning_to_character);

    test::Stand resumed;
    resumed.restore(snapshot);

    for (int frame = 0; frame < 300; ++frame)
    {
        const test::Step a = continuous.step(bound_input(eyes));
        const test::Step b = resumed.step(bound_input(eyes));

        ASSERT_PRED_FORMAT2(test::OutputIs, b.output, a.output) << "frame " << frame;
        ASSERT_PRED_FORMAT2(test::StateIs, b.state, a.state) << "frame " << frame;
    }
}

// ТЗ, 14.2, 8: новые параметры валидируются; невалидная конфигурация отклоняется.
TEST(FreeCameraConfig, NewParametersAreValidated)
{
    // Значения по умолчанию проходят проверку; зафиксированные вверху файла константы
    // совпадают с конфигурацией.
    const CameraConfig defaults;
    EXPECT_DOUBLE_EQ(defaults.free_camera_move_speed, kSpeed);
    EXPECT_DOUBLE_EQ(defaults.free_camera_mouse_sensitivity, kSensitivity);
    EXPECT_DOUBLE_EQ(defaults.free_camera_pitch_limit, kPitchLimitDeg);
    EXPECT_DOUBLE_EQ(defaults.free_camera_fov, kFov);

    EXPECT_TRUE(CameraRig::create(defaults).has_value());

    const auto rejected = [](const CameraConfig& _config, const char* _field)
        {
            const std::expected<CameraRig, ConfigError> created = CameraRig::create(_config);
            EXPECT_FALSE(created.has_value());
            if (created.has_value())
                return;
            EXPECT_STREQ(created.error().field, _field);
        };

    // Предел наклона: строго меньше 90 градусов, положителен, конечен.
    {
        CameraConfig config;
        config.free_camera_pitch_limit = 90.0;
        rejected(config, "free_camera_pitch_limit");
    }
    {
        CameraConfig config;
        config.free_camera_pitch_limit = 0.0;
        rejected(config, "free_camera_pitch_limit");
    }
    {
        CameraConfig config;
        config.free_camera_pitch_limit = std::nan("");
        rejected(config, "free_camera_pitch_limit");
    }

    // Скорость движения: строго положительна, конечна.
    {
        CameraConfig config;
        config.free_camera_move_speed = 0.0;
        rejected(config, "free_camera_move_speed");
    }
    {
        CameraConfig config;
        config.free_camera_move_speed = -1.0;
        rejected(config, "free_camera_move_speed");
    }

    // Чувствительность мыши: конечна, неотрицательна (ноль - вращение отключено).
    {
        CameraConfig config;
        config.free_camera_mouse_sensitivity = -0.1;
        rejected(config, "free_camera_mouse_sensitivity");
    }
    {
        CameraConfig config;
        config.free_camera_mouse_sensitivity = std::nan("");
        rejected(config, "free_camera_mouse_sensitivity");
    }

    // Поле зрения свободной камеры: строго между 0 и 180 градусами, конечное.
    for (const double bad : {0.0, 180.0, -10.0, 190.0, std::numeric_limits<double>::quiet_NaN(),
                             std::numeric_limits<double>::infinity()})
    {
        CameraConfig config;
        config.free_camera_fov = bad;
        rejected(config, "free_camera_fov");
    }

    // Граничные допустимые значения принимаются.
    {
        CameraConfig config;
        config.free_camera_pitch_limit = 89.999;
        config.free_camera_mouse_sensitivity = 0.0;
        config.free_camera_fov = 179.0;
        EXPECT_TRUE(CameraRig::create(config).has_value());
    }
}
