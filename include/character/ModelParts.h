#ifndef MODEL_PARTS__H_
#define MODEL_PARTS__H_

#include <array>
#include <vector>

#include <osg/Vec3d>

#include "character/Character.h"

namespace character
{
    // Материал части модели. Цвет - material_rgb(); цвета тела близкие к классическому скину Стива,
    // ружья - орех ложи, сталь и тёмная сталь.
    enum class PartMaterial
    {
        skin,
        skin_shadow,   // нос
        mouth,
        hair,
        eye_white,
        eye_iris,
        shirt,
        trousers,
        shoes,
        wood,          // ложа: приклад, шейка, цевьё
        steel,         // ствольная коробка и ствол
        steel_dark     // прицельные приспособления, накладка приклада, спусковая скоба
    };

    // Материал части ружья - общим перечислением.
    PartMaterial                      part_material(RifleMaterial _material);

    // Цвет материала, RGB 0..255.
    std::array<unsigned char, 3>      material_rgb(PartMaterial _material);

    // Часть модели: параллелепипед. Центр и размеры (глубина, высота, ширина) - в пикселях скина
    // (сторона - Character::pixel), в осях рамки части: X - вперёд, Y - вверх, Z - вправо.
    // Матрица части в осях мира - её рамка, умноженная на рамку владельца (ModelParts.cpp).
    struct Part
    {
        osg::Vec3d         center;
        osg::Vec3d         size;
        PartMaterial       material;
    };

    // Насколько глаза, нос и рот выступают над лицом: на одной глубине с лицом они спорили бы
    // за пиксели экрана (z-fighting). Пиксель.
    constexpr double                   face_lift = 0.25;


    // Высота голени в пикселях: стойка на колене опускает верх тела на неё - голень правой ноги
    // согнута под колено и не держит высоту.
    constexpr double                   shin_height = 4.0;      // пиксель

    // Тело без правой руки - в осях персонажа (Character::frame()). Положение: стоя (по умолчанию),
    // пригнувшись - стойка на одном колене: колено правой ноги на полу, колено левой выдвинуто
    // вперёд, верх опущен на shin_height; и лежа - тело лицом вниз горизонтально вдоль направления взгляда,
    // голова развёрнута вертикально и смотрит вперёд. Частей во всех положениях 15.
    std::vector<Part>                  body_parts(EUnitMovementStatus _action = EUnitMovementStatus::move_stand);

    // Правая рука 4x12x4 - в осях своей рамки (Character::right_arm_frame()). Начало рамки - плечевой
    // сустав на 2 пикселя ниже верха опущенной руки, поэтому центр руки на 4 пикселя ниже начала.
    Part                               right_arm_part();

    // Правая рука 4x12x4 оружия от первого лица - в осях WeaponModel::arm_frame(): кисть - верхний
    // конец руки, локоть - нижний.
    Part                               weapon_arm_part();

}   // namespace character

#endif
