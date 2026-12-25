// Скалярный решатель (ТЗ, 5.4.1): аналитические значения и производные, переназначение цели, торможение,
// границы диапазона с пересечением внутри кадра.

#include "testUtils.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace
{
    constexpr double    kCap = 10.0;        // предел начальной скорости в большинстве тестов

    // Базисные функции отрезка и их производные (ТЗ, раздел 6).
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

    // Значение и скорость на отрезке: из значения _from со скоростью _speed к цели _target за время _tau,
    // доля пути _s.
    double valueAt(double _from, double _speed, double _target, double _tau, double _s)
    {
        return _from + (_target - _from) * h(_s) + _tau * _speed * g(_s);
    }

    double speedAt(double _from, double _speed, double _target, double _tau, double _s)
    {
        return ((_target - _from) * h_derivative(_s) + _tau * _speed * g_derivative(_s)) / _tau;
    }
}

// Переход из покоя - в точности кривая h(s); на концах скорость нулевая, конец точный.
TEST(ScalarTransition, RestTransitionFollowsCurve)
{
    ScalarTransitionState state;

    EXPECT_EQ(ScalarTransition::set_target(state, 1.0, 0.3, kCap), ScalarTransitionResult::advanced);
    EXPECT_TRUE(state.active);
    EXPECT_EQ(state.start_velocity, 0.0);

    // Шесть кадров по 0,05 с: доли пути 1/6 ... 1.
    for (int frame = 1; frame <= 6; ++frame)
    {
        SCOPED_TRACE(frame);

        const double s = double(frame) / 6.0;
        const ScalarTransitionResult result = ScalarTransition::update(state, 0.05);

        EXPECT_NEAR(state.value, h(s), 1e-15);
        EXPECT_NEAR(state.velocity, frame == 6 ? 0.0 : h_derivative(s) / 0.3, 1e-12);
        EXPECT_EQ(result, frame == 6 ? ScalarTransitionResult::completed : ScalarTransitionResult::advanced);
    }

    EXPECT_EQ(state.value, 1.0);
    EXPECT_EQ(state.velocity, 0.0);
    EXPECT_FALSE(state.active);
}

// Начальная скорость переносится: значение и скорость лежат на кривой с слагаемым g, с любым знаком скорости.
TEST(ScalarTransition, CarriedVelocityFollowsCurve)
{
    for (const double speed : {3.0, -3.0})
    {
        SCOPED_TRACE(std::format("speed {}", speed));

        ScalarTransitionState state;
        state.value = 0.2;
        state.velocity = speed;

        ASSERT_EQ(ScalarTransition::set_target(state, 1.0, 0.4, kCap), ScalarTransitionResult::advanced);
        EXPECT_EQ(state.start_value, 0.2);
        EXPECT_EQ(state.start_velocity, speed);

        for (int frame = 1; frame <= 8; ++frame)
        {
            SCOPED_TRACE(std::format("frame {}", frame));

            const double s = double(frame) / 8.0;
            ScalarTransition::update(state, 0.05);

            EXPECT_NEAR(state.value, valueAt(0.2, speed, 1.0, 0.4, s), 1e-14);
            EXPECT_NEAR(state.velocity, frame == 8 ? 0.0 : speedAt(0.2, speed, 1.0, 0.4, s), 1e-12);
        }

        EXPECT_EQ(state.value, 1.0);
        EXPECT_EQ(state.velocity, 0.0);
        EXPECT_FALSE(state.active);
    }
}

// Начальная скорость ограничивается перед записью в отрезок.
TEST(ScalarTransition, InitialSpeedIsCapped)
{
    ScalarTransitionState state;
    state.velocity = 100.0;

    ScalarTransition::set_target(state, 1.0, 0.3, 8.0);
    EXPECT_EQ(state.start_velocity, 8.0);

    state.velocity = -100.0;
    ScalarTransition::set_target(state, 0.5, 0.3, 8.0);
    EXPECT_EQ(state.start_velocity, -8.0);

    // Предел не меньше скорости - она переносится целиком.
    state = ScalarTransitionState{};
    state.velocity = 3.0;
    ScalarTransition::set_target(state, 1.0, 0.3, 8.0);
    EXPECT_EQ(state.start_velocity, 3.0);
}

// Новая цель, равная уже установленной, отрезок не перезапускает.
TEST(ScalarTransition, SameTargetDoesNotRestart)
{
    ScalarTransitionState state;
    ScalarTransition::set_target(state, 1.0, 0.3, kCap);
    ScalarTransition::update(state, 0.1);

    EXPECT_EQ(ScalarTransition::set_target(state, 1.0, 0.9, kCap), ScalarTransitionResult::unchanged);
    EXPECT_NEAR(state.elapsed, 0.1, 1e-15);
    EXPECT_EQ(state.duration, 0.3);
}

// Переназначение цели: новый отрезок начинается от текущих значения и скорости, а не от начала прежнего.
TEST(ScalarTransition, RetargetStartsFromCurrentState)
{
    ScalarTransitionState state;
    ScalarTransition::set_target(state, 1.0, 0.3, kCap);
    ScalarTransition::update(state, 0.1);

    const ScalarTransitionState before = state;

    ASSERT_EQ(ScalarTransition::set_target(state, 0.25, 0.2, kCap), ScalarTransitionResult::advanced);
    EXPECT_EQ(state.start_value, before.value);
    EXPECT_EQ(state.start_velocity, before.velocity);
    EXPECT_EQ(state.elapsed, 0.0);
    EXPECT_EQ(state.duration, 0.2);

    for (int frame = 1; frame <= 4; ++frame)
    {
        SCOPED_TRACE(frame);

        const double s = double(frame) / 4.0;
        ScalarTransition::update(state, 0.05);

        EXPECT_NEAR(state.value, valueAt(before.value, before.velocity, 0.25, 0.2, s), 1e-14);
        EXPECT_NEAR(state.velocity, frame == 4 ? 0.0 : speedAt(before.value, before.velocity, 0.25, 0.2, s), 1e-12);
    }

    EXPECT_EQ(state.value, 0.25);
    EXPECT_EQ(state.velocity, 0.0);
    EXPECT_FALSE(state.active);
}

// Цель, равная значению, при ненулевой скорости: тормозной отрезок той же формулой, длительность
// фиксирована; вылет за цель не больше 4/27·v0·tau.
TEST(ScalarTransition, ZeroRemainingPathBrakes)
{
    ScalarTransitionState state;
    state.value = 0.5;
    state.velocity = 4.0;

    ASSERT_EQ(ScalarTransition::set_target(state, 0.5, 0.22, kCap), ScalarTransitionResult::advanced);
    EXPECT_EQ(state.start_value, 0.5);
    EXPECT_EQ(state.start_velocity, 4.0);
    EXPECT_EQ(state.duration, 0.22);

    double extreme = 0.5;
    for (int frame = 1; frame <= 10; ++frame)
    {
        SCOPED_TRACE(frame);

        const double s = double(frame) / 10.0;
        ScalarTransition::update(state, 0.022);

        EXPECT_NEAR(state.value, 0.5 + 0.22 * 4.0 * g(s), 1e-14);
        extreme = std::max(extreme, state.value);
    }

    EXPECT_LE(extreme - 0.5, 4.0 / 27.0 * 4.0 * 0.22 + 1e-12);
    EXPECT_EQ(state.value, 0.5);
    EXPECT_EQ(state.velocity, 0.0);
    EXPECT_FALSE(state.active);
}

// То же при нулевой скорости: канал завершается сразу.
TEST(ScalarTransition, ZeroRemainingPathAtRestCompletes)
{
    ScalarTransitionState state;
    state.value = 0.5;
    state.target = 0.9;

    EXPECT_EQ(ScalarTransition::set_target(state, 0.5, 0.22, kCap), ScalarTransitionResult::completed);
    EXPECT_EQ(state.value, 0.5);
    EXPECT_EQ(state.target, 0.5);
    EXPECT_EQ(state.velocity, 0.0);
    EXPECT_FALSE(state.active);
}

// Шаг больше остатка отрезка: канал заканчивает отрезок точно; остаток времени никуда не переносится,
// канал без отрезка шаг не меняет.
TEST(ScalarTransition, OversizedStepCompletesExactly)
{
    ScalarTransitionState state;
    state.velocity = 3.0;
    ScalarTransition::set_target(state, 1.0, 0.3, kCap);

    EXPECT_EQ(ScalarTransition::update(state, 10.0), ScalarTransitionResult::completed);
    EXPECT_EQ(state.value, 1.0);
    EXPECT_EQ(state.velocity, 0.0);
    EXPECT_EQ(state.elapsed, 0.3);
    EXPECT_FALSE(state.active);

    const ScalarTransitionState before = state;
    EXPECT_EQ(ScalarTransition::update(state, 10.0), ScalarTransitionResult::unchanged);
    EXPECT_TRUE(test::sameChannel(state, before));
}

// Скорость на концах отрезка нулевая: вблизи концов она мала пропорционально расстоянию до них.
TEST(ScalarTransition, ZeroVelocityAtBothEnds)
{
    ScalarTransitionState state;
    ScalarTransition::set_target(state, 1.0, 0.3, kCap);

    const double dt = 0.3 / 10000.0;
    ScalarTransition::update(state, dt);
    EXPECT_NEAR(state.velocity, h_derivative(dt / 0.3) / 0.3, 1e-12);
    EXPECT_LT(state.velocity, 1e-2);

    ScalarTransition::update(state, 0.3 - 2.0 * dt);
    EXPECT_LT(state.velocity, 1e-2);

    ScalarTransition::update(state, dt);
    EXPECT_EQ(state.velocity, 0.0);
}

// Некорректный вход отвергается и не меняет состояние: отрицательный, NaN и бесконечный шаг, диапазон
// с переставленными границами, не конечное состояние, нулевая длительность.
TEST(ScalarTransition, InvalidInputLeavesState)
{
    ScalarTransitionState state;
    ScalarTransition::set_target(state, 1.0, 0.3, kCap);
    ScalarTransition::update(state, 0.05);
    const ScalarTransitionState before = state;

    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (const double dt : {-0.01, nan, std::numeric_limits<double>::infinity()})
    {
        SCOPED_TRACE(dt);

        EXPECT_EQ(ScalarTransition::update(state, dt), ScalarTransitionResult::invalid_input);
        EXPECT_TRUE(test::sameChannel(state, before));
    }

    // Нулевой шаг ничего не меняет.
    EXPECT_EQ(ScalarTransition::update(state, 0.0), ScalarTransitionResult::unchanged);
    EXPECT_TRUE(test::sameChannel(state, before));

    EXPECT_EQ(ScalarTransition::update(state, 0.05, ScalarBounds{1.0, 0.0}), ScalarTransitionResult::invalid_input);
    EXPECT_TRUE(test::sameChannel(state, before));

    EXPECT_EQ(ScalarTransition::set_target(state, nan, 0.3, kCap), ScalarTransitionResult::invalid_input);
    EXPECT_EQ(ScalarTransition::set_target(state, 0.5, 0.0, kCap), ScalarTransitionResult::invalid_input);
    EXPECT_EQ(ScalarTransition::set_target(state, 0.5, 0.3, -1.0), ScalarTransitionResult::invalid_input);
    EXPECT_EQ(ScalarTransition::set_target(state, 0.5, nan, kCap), ScalarTransitionResult::invalid_input);
    EXPECT_TRUE(test::sameChannel(state, before));

    // Не конечное состояние не распространяется: NaN не разносится по формулам.
    ScalarTransitionState broken = state;
    broken.value = nan;
    EXPECT_EQ(ScalarTransition::update(broken, 0.05), ScalarTransitionResult::invalid_input);
    EXPECT_TRUE(std::isnan(broken.value));
}

// Граница достигается внутри кадра: значение останавливается точно на ней, скорость обнуляется,
// остаток шага отбрасывается.
TEST(ScalarTransition, BoundHitInsideFrame)
{
    const ScalarBounds bounds {0.0, 1.0};

    // Из 0,9 со скоростью 6 к цели 0,5 за 0,3 с: траектория выходит за 1 и возвращается.
    ScalarTransitionState state;
    state.value = 0.9;
    state.velocity = 6.0;
    ScalarTransition::set_target(state, 0.5, 0.3, 100.0);

    // Первый кадр - 1/18 отрезка: траектория ещё внутри.
    EXPECT_EQ(ScalarTransition::update(state, 0.3 / 18.0, bounds), ScalarTransitionResult::advanced);
    EXPECT_LT(state.value, 1.0);

    // Второй кадр покрывает пересечение.
    EXPECT_EQ(ScalarTransition::update(state, 0.3 / 18.0, bounds), ScalarTransitionResult::boundary_hit);
    EXPECT_EQ(state.value, 1.0);
    EXPECT_EQ(state.velocity, 0.0);
    EXPECT_FALSE(state.active);
    EXPECT_NEAR(state.elapsed, 0.3 * test::firstCrossing(0.9, 0.5, 0.3 * 6.0, 1.0, true), 1e-12);
}

// Выход за границу и возврат в диапазон за один кадр тоже обнаруживается: отрезок кончается внутри
// диапазона, но посередине выходит за границу.
TEST(ScalarTransition, BoundHitWhenExitingAndReturningWithinFrame)
{
    const ScalarBounds bounds {0.0, 1.0};

    ScalarTransitionState state;
    state.value = 0.9;
    state.velocity = 6.0;
    ScalarTransition::set_target(state, 0.5, 0.3, 100.0);

    EXPECT_EQ(ScalarTransition::update(state, 0.3, bounds), ScalarTransitionResult::boundary_hit);
    EXPECT_EQ(state.value, 1.0);
    EXPECT_EQ(state.velocity, 0.0);
    EXPECT_FALSE(state.active);
}

// Цель вне диапазона ограничивается диапазоном.
TEST(ScalarTransition, TargetOutsideBoundsIsClamped)
{
    ScalarTransitionState state;
    ScalarTransition::set_target(state, 1.5, 0.3, kCap);

    EXPECT_EQ(ScalarTransition::update(state, 0.3, ScalarBounds{0.0, 1.0}), ScalarTransitionResult::completed);
    EXPECT_EQ(state.value, 1.0);
    EXPECT_EQ(state.target, 1.0);
    EXPECT_EQ(state.velocity, 0.0);
}

// Значение, оказавшееся за границей в начале шага, сразу останавливается на ней.
TEST(ScalarTransition, ValueOutsideBoundsIsPulledToBound)
{
    ScalarTransitionState state;
    state.value = 1.4;
    state.velocity = 2.0;
    ScalarTransition::set_target(state, 0.5, 0.3, 100.0);

    EXPECT_EQ(ScalarTransition::update(state, 0.01, ScalarBounds{0.0, 1.0}), ScalarTransitionResult::boundary_hit);
    EXPECT_EQ(state.value, 1.0);
    EXPECT_EQ(state.velocity, 0.0);
}

// Состояние - обычная структура: копия посреди отрезка продолжается так же, как оригинал.
TEST(ScalarTransition, CopyMidSegmentContinuesIdentically)
{
    ScalarTransitionState original;
    original.velocity = 2.0;
    ScalarTransition::set_target(original, 1.0, 0.4, kCap);
    ScalarTransition::update(original, 0.1);

    ScalarTransitionState copy = original;
    for (const double dt : {0.05, 0.07, 0.2})
    {
        SCOPED_TRACE(dt);

        const ScalarTransitionResult a = ScalarTransition::update(original, dt);
        const ScalarTransitionResult b = ScalarTransition::update(copy, dt);

        EXPECT_EQ(a, b);
        EXPECT_TRUE(test::sameChannel(original, copy));
    }
}
