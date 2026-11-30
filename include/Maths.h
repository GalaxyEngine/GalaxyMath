#pragma once
// Optional defines:
//   GALAXY_MATH_USING_NAMESPACE
//   MATH_GLM_EXTENSION
//   IMGUI_IMPLEMENTATION
#include "Vec.h"
#include "Mat.h"
#include "Quat.h"
#include "Mat.inl"
#include "Quat.inl"
#include "Hash.h"

#ifdef IMGUI_IMPLEMENTATION
#include "MathsImGui.h"
#endif

namespace GALAXY::Math
{
    static_assert(
        sizeof(Vec2f) == 2 * sizeof(float) && std::is_trivially_copyable_v<Vec2f> && std::is_standard_layout_v<Vec2f>);
    static_assert(
        sizeof(Vec2i) == 2 * sizeof(int) && std::is_trivially_copyable_v<Vec2i> && std::is_standard_layout_v<Vec2i>);
    static_assert(
        sizeof(Vec2u) == 2 * sizeof(unsigned int) && std::is_trivially_copyable_v<Vec2u> && std::is_standard_layout_v<
            Vec2u>);
    static_assert(
        sizeof(Vec2d) == 2 * sizeof(double) && std::is_trivially_copyable_v<Vec2d> && std::is_standard_layout_v<Vec2d>);
    static_assert(
        sizeof(Vec3f) == 3 * sizeof(float) && std::is_trivially_copyable_v<Vec3f> && std::is_standard_layout_v<Vec3f>);
    static_assert(
        sizeof(Vec3i) == 3 * sizeof(int) && std::is_trivially_copyable_v<Vec3i> && std::is_standard_layout_v<Vec3i>);
    static_assert(
        sizeof(Vec3u) == 3 * sizeof(unsigned int) && std::is_trivially_copyable_v<Vec3u> && std::is_standard_layout_v<
            Vec3u>);
    static_assert(
        sizeof(Vec3d) == 3 * sizeof(double) && std::is_trivially_copyable_v<Vec3d> && std::is_standard_layout_v<Vec3d>);
    static_assert(
        sizeof(Vec4f) == 4 * sizeof(float) && std::is_trivially_copyable_v<Vec4f> && std::is_standard_layout_v<Vec4f>);
    static_assert(
        sizeof(Vec4i) == 4 * sizeof(int) && std::is_trivially_copyable_v<Vec4i> && std::is_standard_layout_v<Vec4i>);
    static_assert(
        sizeof(Vec4u) == 4 * sizeof(unsigned int) && std::is_trivially_copyable_v<Vec4u> && std::is_standard_layout_v<
            Vec4u>);
    static_assert(
        sizeof(Vec4d) == 4 * sizeof(double) && std::is_trivially_copyable_v<Vec4d> && std::is_standard_layout_v<Vec4d>);
    static_assert(
        sizeof(Quat) == 4 * sizeof(float) && std::is_trivially_copyable_v<Quat> && std::is_standard_layout_v<Quat>);
    static_assert(
        sizeof(Mat3) == 9 * sizeof(float) && std::is_trivially_copyable_v<Mat3> && std::is_standard_layout_v<Mat3>);
    static_assert(
        sizeof(Mat4) == 16 * sizeof(float) && std::is_trivially_copyable_v<Mat4> && std::is_standard_layout_v<Mat4>);
}

#ifdef GALAXY_MATH_USING_NAMESPACE
using namespace GALAXY::Math;
#endif
