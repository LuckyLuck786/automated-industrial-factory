#ifndef FACTORY_TRANSFORMATIONS_H
#define FACTORY_TRANSFORMATIONS_H

/*
 * 3D geometric transformations as 4x4 homogeneous matrices:
 * translation, rotation about X/Y/Z or any axis, scaling, and composites.
 */

#include "matrix.h"

Mat4 transform_translation(float tx, float ty, float tz);
Mat4 transform_translation_v(Vec3 t);
Mat4 transform_rotation_x(float radians);
Mat4 transform_rotation_y(float radians);
Mat4 transform_rotation_z(float radians);
Mat4 transform_rotation_axis(Vec3 axis, float radians); /* Rodrigues' formula */
Mat4 transform_scaling(float sx, float sy, float sz);
Mat4 transform_from_quaternion(float qx, float qy, float qz, float qw);

/* T * R * S: scale first, then rotate, then translate. */
Mat4 transform_trs(Vec3 translation, Mat4 rotation, Vec3 scale);

/* M = mats[0] * mats[1] * ... * mats[count - 1] (the last one applies first). */
Mat4 transform_composite(const Mat4 *mats, int count);

/* Rotation about an axis through an arbitrary pivot: T(p) * R * T(-p). */
Mat4 transform_rotate_about_point(Vec3 axis, float radians, Vec3 pivot);

/* Matrix whose columns are the given basis vectors and origin. */
Mat4 transform_from_basis(Vec3 x_axis, Vec3 y_axis, Vec3 z_axis, Vec3 origin);

/* Heading (rotation about +Y) that turns +X into the horizontal direction d. */
float transform_yaw_from_direction(Vec3 d);

#endif
