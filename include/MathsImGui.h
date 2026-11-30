#pragma once
#include "Vec.h"

// include before imgui.h
#define IM_VEC2_CLASS_EXTRA                                                                 \
        constexpr ImVec2(const GALAXY::Math::Vec2f& f) : x(f.x), y(f.y) {}                  \
        operator GALAXY::Math::Vec2f() const { return GALAXY::Math::Vec2f(x, y); }

#define IM_VEC4_CLASS_EXTRA                                                                 \
        constexpr ImVec4(const GALAXY::Math::Vec4f& f) : x(f.x), y(f.y), z(f.z), w(f.w) {}  \
        operator GALAXY::Math::Vec4f() const { return GALAXY::Math::Vec4f(x, y, z, w); }
