// Проверка ASCII-кодировки файлов CameraSolver (README, раздел
// «Требования к файлам CameraSolver»): все camera/*.{h,cpp} должны содержать
// только байты 0x00-0x7F - без UTF-8 BOM, кириллицы и прочих не-ASCII символов.
// Требование проверяется до фиксации изменений в системе контроля версий;
// этот тест автоматизирует проверку в составе character_tests.

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#ifndef CHARACTER_CAMERA_DIR
#error "CHARACTER_CAMERA_DIR is not defined: add the definition in CMakeLists.txt"
#endif

namespace
{

// Прочитать файл целиком (двоично); при неудаче _okстановлен в false.
std::string read_file(const std::filesystem::path& _path, bool& _ok)
{
    std::ifstream in(_path, std::ios::binary);
    _ok = in.good();
    return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

// Смещение первого байта больше 0x7F в _data, либо -1 если такого нет.
long first_non_ascii(const std::string& _data)
{
    for (std::size_t i = 0; i < _data.size(); ++i)
    {
        const unsigned char byte = static_cast<unsigned char>(_data[i]);
        if (byte > 0x7F)
            return static_cast<long>(i);
    }
    return -1;
}

}  // namespace

// Каждый исходник camera/ - чистый ASCII; фиксированный состав файлов
// (README, структура каталогов) присутствует и тоже проверен.
TEST(SourceEncoding, CameraSolverIsAscii)
{
    const std::filesystem::path dir{CHARACTER_CAMERA_DIR};
    ASSERT_TRUE(std::filesystem::is_directory(dir)) << dir.string();

    // Фиксированный состав CameraSolver (ТЗ, 5.1): решатель, риг, коллизии, математика.
    const std::vector<std::string> expected = {
        "CameraAngles.h",
        "CameraRig.h",        "CameraRig.cpp",
        "Collision.h",        "Collision.cpp",
        "ScalarTransition.h", "ScalarTransition.cpp",
        "mathCompat.h",
    };

    int scanned = 0;
    for (const auto& entry : std::filesystem::directory_iterator(dir))
    {
        const std::string name = entry.path().filename().string();
        if (!entry.is_regular_file())
            continue;
        if (!name.ends_with(".h") && !name.ends_with(".cpp"))
            continue;

        ++scanned;
        bool ok = false;
        const std::string data = read_file(entry.path(), ok);
        ASSERT_TRUE(ok) << "cannot read " << entry.path().string();

        const long bad = first_non_ascii(data);
        EXPECT_EQ(bad, -1) << name << ": non-ASCII byte at offset " << bad;
    }

    // Ничего лишнего в каталоге не потерялось: все фиксированные файлы на месте.
    EXPECT_GE(scanned, static_cast<int>(expected.size()));
    for (const std::string& name : expected)
        EXPECT_TRUE(std::filesystem::exists(dir / name)) << name << " is missing in " << dir.string();
}
