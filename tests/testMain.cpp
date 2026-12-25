#include "testUtils.h"

#include <gtest/gtest.h>

#include <iostream>

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    const int result = RUN_ALL_TESTS();

    // gtest перехватывает вывод тестов и показывает его только у провалившихся, поэтому измеренные
    // величины и сводка непрерывности (ТЗ, критерий 3) печатаются здесь, после прогона.
    std::cout << "\nMeasured values:\n";
    for (const std::string& line : test::notes())
        std::cout << "  " << line << '\n';

    std::cout << "\nContinuity (criterion 3): " << test::Stand::watchedFrames() << " frames watched, view changes at most "
              << test::Stand::worstViewRate() << ", aim at most " << test::Stand::worstAimRate()
              << " units per second, limit " << test::kSpeedLimit << '\n';

    return result;
}
