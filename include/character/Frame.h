#ifndef FRAME__H_
#define FRAME__H_

#include <osg/Matrixd>
#include <osg/Vec3d>

namespace character
{
    // Матрица рамки: в строках поворота - оси рамки (_x - вперёд, _y - вверх, _z - вправо) в осях,
    // где рамка задана, в переносе - её начало. Точка рамки p переходит в p.x * _x + p.y * _y + p.z * _z + _origin.
    inline osg::Matrixd  make_frame(const osg::Vec3d& _x, const osg::Vec3d& _y, const osg::Vec3d& _z, const osg::Vec3d& _origin)
    {
        osg::Matrixd frame;

        for (int column = 0; column < 3; ++column)
        {
            frame(0, column) = _x[column];
            frame(1, column) = _y[column];
            frame(2, column) = _z[column];
        }

        frame.setTrans(_origin);

        return frame;
    }

}   // namespace character


#endif
