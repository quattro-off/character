#include "character/ModelParts.h"


namespace character
{
    namespace
    {

    const std::vector<Part>      stand
    {{
        // Голова: волосы сверху и на затылке, лицо смотрит вдоль +X.
        {{  0.0, 31.0,  0.0}, { 8.0,  2.0, 8.0}, PartMaterial::hair},
        {{ -3.5, 27.0,  0.0}, { 1.0,  6.0, 8.0}, PartMaterial::hair},
        {{  0.5, 27.0,  0.0}, { 7.0,  6.0, 8.0}, PartMaterial::skin},

        // Глаза (у носа синие, снаружи белые), нос и рот.
        {{  4.0 + face_lift * 0.5, 28.5, -2.5}, {face_lift, 1.0, 1.0}, PartMaterial::eye_white},
        {{  4.0 + face_lift * 0.5, 28.5, -1.5}, {face_lift, 1.0, 1.0}, PartMaterial::eye_iris},
        {{  4.0 + face_lift * 0.5, 28.5,  1.5}, {face_lift, 1.0, 1.0}, PartMaterial::eye_iris},
        {{  4.0 + face_lift * 0.5, 28.5,  2.5}, {face_lift, 1.0, 1.0}, PartMaterial::eye_white},
        {{  4.0 + face_lift * 0.5, 27.5,  0.0}, {face_lift, 1.0, 2.0}, PartMaterial::skin_shadow},
        {{  4.0 + face_lift * 0.5, 26.5,  0.0}, {face_lift, 1.0, 2.0}, PartMaterial::mouth},

        // Туловище и левая рука.
        {{  0.0, 18.0,  0.0}, { 4.0, 12.0, 8.0}, PartMaterial::shirt},
        {{  0.0, 18.0, -6.0}, { 4.0, 12.0, 4.0}, PartMaterial::skin},

        // Ноги: брюки и ботинки.
        {{  0.0,  7.0, -2.0}, { 4.0, 10.0, 4.0}, PartMaterial::trousers},
        {{  0.0,  7.0,  2.0}, { 4.0, 10.0, 4.0}, PartMaterial::trousers},
        {{  0.0,  1.0, -2.0}, { 4.0,  2.0, 4.0}, PartMaterial::shoes},
        {{  0.0,  1.0,  2.0}, { 4.0,  2.0, 4.0}, PartMaterial::shoes},
    }};

    // Пригнувшись - стойка на одном колене: верх опущен на shin_height. Правая нога - колено на
    // полу (бедро вертикально от бёдер к колену, голень согнута под ним и не видна); левая нога -
    // колено выдвинуто вперёд: бедро горизонтально вперёд, голень вертикально вниз к стопе.
    const std::vector<Part>      crouch
    {{
        // Верх опущен на shin_height: волосы, лицо, глаза, нос и рот.
        {{  0.0, 31.0 - shin_height,  0.0}, { 8.0,  2.0, 8.0}, PartMaterial::hair},
        {{  0.5, 27.0 - shin_height,  0.0}, { 7.0,  6.0, 8.0}, PartMaterial::skin},
        {{  4.0 + face_lift * 0.5, 28.5 - shin_height, -2.5}, {face_lift, 1.0, 1.0}, PartMaterial::eye_white},
        {{  4.0 + face_lift * 0.5, 28.5 - shin_height, -1.5}, {face_lift, 1.0, 1.0}, PartMaterial::eye_iris},
        {{  4.0 + face_lift * 0.5, 28.5 - shin_height,  1.5}, {face_lift, 1.0, 1.0}, PartMaterial::eye_iris},
        {{  4.0 + face_lift * 0.5, 28.5 - shin_height,  2.5}, {face_lift, 1.0, 1.0}, PartMaterial::eye_white},
        {{  4.0 + face_lift * 0.5, 27.5 - shin_height,  0.0}, {face_lift, 1.0, 2.0}, PartMaterial::skin_shadow},
        {{  4.0 + face_lift * 0.5, 26.5 - shin_height,  0.0}, {face_lift, 1.0, 2.0}, PartMaterial::mouth},
        // Туловище и левая рука на опущенных бёдрах.
        {{  0.0, 18.0 - shin_height,  0.0}, { 4.0, 12.0, 8.0}, PartMaterial::shirt},
        {{  0.0, 18.0 - shin_height, -6.0}, { 4.0, 12.0, 4.0}, PartMaterial::skin},
        // Правая нога - классическое колено: бедро вертикально от колена на полу к бёдрам,
        // голень согнута горизонтально назад под коленом, стопа за коленом.
        {{  0.0,  4.0,  2.0}, { 4.0,  8.0, 4.0}, PartMaterial::trousers},
        {{ -6.0,  2.0,  2.0}, { 8.0,  4.0, 4.0}, PartMaterial::trousers},
        {{-12.0,  1.0,  2.0}, { 4.0,  2.0, 4.0}, PartMaterial::shoes},
        // Левая нога: колено выдвинуто вперёд - бедро горизонтально, голень вертикально вниз,
        // стопа на полу под коленом.
        {{  4.0,  6.0, -2.0}, {12.0,  4.0, 4.0}, PartMaterial::trousers},
        {{ 10.0,  5.0, -2.0}, { 4.0,  6.0, 4.0}, PartMaterial::trousers},
        {{ 10.0,  1.0, -2.0}, { 4.0,  2.0, 4.0}, PartMaterial::shoes},
    }};

    // Лежание: тело лицом вниз горизонтально вдоль направления взгляда - стопы на дальнем конце,
    // туловище и рука на полу; голова развёрнута вертикально на ближнем конце и смотрит вперёд:
    // лицо и черты - на лбу вертикальной головы, волосы сверху.
    const std::vector<Part>      prone
    {{
        {{  6.0,  9.0,  0.0}, { 8.0,  2.0, 8.0}, PartMaterial::hair},
        {{  1.5,  4.0,  0.0}, { 1.0,  6.0, 8.0}, PartMaterial::hair},
        {{  6.0,  4.0,  0.0}, { 8.0,  8.0, 8.0}, PartMaterial::skin},
        {{ 10.0 + face_lift * 0.5,  4.5, -2.5}, {face_lift, 1.0, 1.0}, PartMaterial::eye_white},
        {{ 10.0 + face_lift * 0.5,  4.5, -1.5}, {face_lift, 1.0, 1.0}, PartMaterial::eye_iris},
        {{ 10.0 + face_lift * 0.5,  4.5,  1.5}, {face_lift, 1.0, 1.0}, PartMaterial::eye_iris},
        {{ 10.0 + face_lift * 0.5,  4.5,  2.5}, {face_lift, 1.0, 1.0}, PartMaterial::eye_white},
        {{ 10.0 + face_lift * 0.5,  3.5,  0.0}, {face_lift, 1.0, 2.0}, PartMaterial::skin_shadow},
        {{ 10.0 + face_lift * 0.5,  2.5,  0.0}, {face_lift, 1.0, 2.0}, PartMaterial::mouth},
        {{ -4.0,  2.0,  0.0}, {12.0,  4.0, 8.0}, PartMaterial::shirt},
        {{ -4.0,  2.0, -6.0}, {12.0,  4.0, 4.0}, PartMaterial::skin},
        {{-15.0,  2.0, -2.0}, {10.0,  4.0, 4.0}, PartMaterial::trousers},
        {{-15.0,  2.0,  2.0}, {10.0,  4.0, 4.0}, PartMaterial::trousers},
        {{-21.0,  2.0, -2.0}, { 2.0,  4.0, 4.0}, PartMaterial::shoes},
        {{-21.0,  2.0,  2.0}, { 2.0,  4.0, 4.0}, PartMaterial::shoes},
    }};

    const std::array<std::array<unsigned char, 3>, 12>      colors
    {{
        {169, 125, 100},     // skin
        {128,  93,  75},     // skin_shadow
        { 95,  69,  55},     // mouth
        { 49,  48,  43},     // hair
        {255, 255, 255},     // eye_white
        { 82,  61, 137},     // eye_iris
        { 14, 174, 174},     // shirt
        { 73,  70, 151},     // trousers
        {107, 107, 107},     // shoes
        {139,  94,  60},     // wood
        {138, 143, 150},     // steel
        { 52,  55,  59},     // steel_dark
    }};

    }

PartMaterial  part_material(RifleMaterial _material)
{
    switch (_material)
    {
    case RifleMaterial::wood:       return PartMaterial::wood;
    case RifleMaterial::steel:      return PartMaterial::steel;
    case RifleMaterial::steel_dark: return PartMaterial::steel_dark;
    }
    return PartMaterial::wood;
}

std::array<unsigned char, 3>  material_rgb(PartMaterial _material)
{
    return colors[static_cast<std::size_t>(_material)];
}

std::vector<Part>  body_parts(EUnitMovementStatus _action)
{
    switch (_action)
    {
    case EUnitMovementStatus::move_crouch: return crouch;
    case EUnitMovementStatus::move_prone:  return prone;
    default:             return stand;
    }
}

Part  right_arm_part()
{
    return {{0.0, -4.0, 0.0}, {4.0, 12.0, 4.0}, PartMaterial::skin};
}

Part  weapon_arm_part()
{
    return {{0.0, -6.0, 0.0}, {4.0, 12.0, 4.0}, PartMaterial::skin};
}

}   // namespace character
