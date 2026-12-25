#include "character/WeaponModel.h"

#include "character/Character.h"
#include "character/Frame.h"

namespace character
{
    namespace
    {

    // Ружьё наготове: параллельно взгляду, внизу справа, приклад за нижним краем экрана, дуло смотрит
    // в правую часть экрана, а центр остаётся свободным. Начало ружья (задний торец приклада на оси ствола)
    // в пикселях скина, в осях взгляда персонажа. От прицела камеры поза не зависит (ТЗ, Ф-5): ружьё
    // держат на месте, к его прицелу приходит камера.
    const osg::Vec3d      ready_origin {5.0, -2.6, 3.4};

    // Глаз на прицельной линии, в пикселях, в осях ружья: на высоте прицела (1,05 пикселя над осью ствола,
    // где верхушки целика и мушки) и в 8,7 пикселя за целиком - целик стоит в 8,9 пикселя от торца приклада.
    const osg::Vec3d      eye_on_sight {-0.2, 1.05, 0.0};

    // Правая рука в осях ружья, пиксель: кисть на рукояти, чуть правее её, локоть - вниз
    // и назад, к телу.
    const osg::Vec3d      hand {6.8, -2.0, 1.1};
    const osg::Vec3d      to_elbow {-0.45, -0.85, 0.25};

    }


    osg::Matrixd WeaponModel::rifle_frame() const
    {
        return make_frame({1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, ready_origin * Character::pixel);
    }

    osg::Vec3d WeaponModel::sight_offset() const
    {
        // Глаз в осях ружья - в осях взгляда: то же смещение от точки глаз, что у ружья, плюс отступ глаза.
        return (ready_origin + eye_on_sight) * Character::pixel;
    }

    osg::Matrixd WeaponModel::rifle_frame(const osg::Matrixd& _camera, const osg::Matrixd& _head) const
    {
        // Ружьё - в осях взгляда, взгляд - в мире, мир - в осях камеры: произведение по порядку строк.
        return rifle_frame() * _head * osg::Matrixd::inverse(_camera);
    }

    osg::Matrixd WeaponModel::arm_frame() const
    {
        // Ось Y рамки (вверх) ведёт от кисти к локтю, ось X - к дулу, насколько это возможно
        // перпендикулярно руке: кисть держит рукоять ладонью влево, как рука персонажа.
        const osg::Vec3d along = to_elbow * (-1.0 / to_elbow.length());
        const osg::Vec3d to_muzzle(1.0, 0.0, 0.0);

        osg::Vec3d forward = to_muzzle - along * (to_muzzle * along);
        forward.normalize();

        return make_frame(forward, along, forward ^ along, hand * Character::pixel);
    }

}   // namespace character
