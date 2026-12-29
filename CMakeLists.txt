cmake_minimum_required(VERSION 3.20)

project(character LANGUAGES CXX)

# --- Опции ---------------------------------------------------------------------
# ON  - строить цель character_tests (Google Test) и регистрировать её в CTest.
# OFF - только библиотека.
option(CHARACTER_BUILD_TESTS "Build the character_tests console target" ON)

# --- osgMath -------------------------------------------------------------------
# Математика (osg::Vec3d, osg::Quatd, osg::Matrixd) - цель osgMath проекта-хозяина:
# библиотека подключается сабмодулем, и хозяин добавляет её раньше (add_subdirectory(osgMath)).
# Отдельная сборка репозитория берёт osgMath из соседнего каталога.
if(NOT TARGET osgMath)
    set(CHARACTER_OSGMATH_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../osgMath" CACHE PATH
        "Directory of osgMath (CMakeLists.txt inside) for the standalone build")
    add_subdirectory("${CHARACTER_OSGMATH_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/osgMath")
endif()

# Заголовки osgMath рассчитаны на /W3: безымянные объединения (C4201) и скрытие членов класса (C4458)
# в них штатны. Предупреждения подавляются только в единицах трансляции, подключающих <osg/...>,
# код модуля остаётся под полным /W4.
if(MSVC)
    set(OSGMATH_WARNING_FLAGS /wd4201 /wd4458)
endif()

# --- Библиотека ---------------------------------------------------------------
# Ядро персонажа и камеры без графической библиотеки и без ввода: математика позы, скалярный
# решатель, риг камеры, проверка препятствий, персонаж с ружьём, фасад Player и модель как данные.
# Оси: X - вперёд, Y - вверх, Z - вправо; углы - в градусах там, где сказано, иначе в радианах.
add_library(character_core STATIC
    camera/ScalarTransition.cpp
    camera/CameraRig.cpp
    camera/Collision.cpp
    src/Locomotion.cpp
    src/Character.cpp
    src/WeaponModel.cpp
    src/ModelParts.cpp
    src/Player.cpp
)

target_compile_features(character_core PUBLIC cxx_std_23)

# camera/ - заголовки решателя (CameraRig.h, Collision.h) и StdAfx.h. Дополнения к математике -
# <osg/mathCompat.h> из osgMath проекта-хозяина.
target_include_directories(character_core PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/camera"
)

target_link_libraries(character_core PUBLIC osgMath)

if(MSVC)
    target_compile_options(character_core PRIVATE /W4 /permissive- /utf-8 ${OSGMATH_WARNING_FLAGS})
endif()

# --- Тесты ---------------------------------------------------------------------
if(CHARACTER_BUILD_TESTS)
    enable_testing()

    # Google Test: релиз v1.18.0 скачивается при первой конфигурации и кэшируется в _deps.
    include(FetchContent)
    if(POLICY CMP0135)
        cmake_policy(SET CMP0135 NEW)
    endif()
    set(gtest_force_shared_crt ON CACHE INTERNAL "" FORCE)   # тот же рантайм, что у модуля (/MDd, /MD)
    set(BUILD_GMOCK OFF CACHE INTERNAL "" FORCE)
    set(INSTALL_GTEST OFF CACHE INTERNAL "" FORCE)
    FetchContent_Declare(googletest
        URL https://github.com/google/googletest/archive/refs/tags/v1.18.0.zip
    )
    FetchContent_MakeAvailable(googletest)

    add_executable(character_tests
        tests/testMain.cpp
        tests/testScalarTransition.cpp
        tests/testPoseMath.cpp
        tests/testCameraAngles.cpp
        tests/testCameraRig.cpp
        tests/testArcSide.cpp
        tests/testFreeCamera.cpp
        tests/testFreeCameraMode.cpp
        tests/testPanel.cpp
        tests/testCollision.cpp
        tests/testObstacles.cpp
        tests/testFloorHeight.cpp
        tests/testSourceEncoding.cpp
        tests/testRifle.cpp
        tests/testModelPoses.cpp
        tests/testWeaponModel.cpp
        tests/testPlayer.cpp
        tests/testLocomotion.cpp
    )

    target_link_libraries(character_tests PRIVATE character_core GTest::gtest)
    # Каталог решателя камеры для теста ASCII-кодировки (testSourceEncoding.cpp).
    target_compile_definitions(character_tests PRIVATE
        CHARACTER_CAMERA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/camera")

    if(MSVC)
        target_compile_options(character_tests PRIVATE /W4 /permissive- /utf-8 ${OSGMATH_WARNING_FLAGS})
    endif()

    add_test(NAME character_tests COMMAND character_tests)
endif()
