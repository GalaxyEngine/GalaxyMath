#pragma once
#include <cmath>
#include <type_traits>

#ifdef MATH_GLM_EXTENSION
#define GLM_ENABLE_EXPERIMENTAL
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <glm/gtx/norm.hpp>
#include <glm/gtx/euler_angles.hpp>
#endif

namespace GALAXY::Math
{
    inline constexpr float PI = 3.14159265358979323846264f;
    inline constexpr float DegToRad = PI / 180.f;
    inline constexpr float RadToDeg = 180.f / PI;

    template<typename T>
    class Vec2;

    template<typename T>
    class Vec3;

    template<typename T>
    class Vec4;
    class Mat3;
    class Mat4;
    class Quat;

    namespace Detail
    {
        template<typename T>
        using Arithmetic = std::enable_if_t<std::is_arithmetic_v<T>>;

        template<typename T>
        using Real = std::conditional_t<std::is_same_v<T, double>, double, float>;

        template<typename T, typename U>
        constexpr bool Equal(T a, U b)
        {
            using Common = std::common_type_t<T, U>;
            return static_cast<Common>(a) == static_cast<Common>(b);
        }
    }

    // absolute below 1, relative above
    template<typename T, typename = Detail::Arithmetic<T>>
    constexpr bool AlmostEqual(T a, T b, float epsilon = 1e-5f)
    {
        if constexpr (std::is_integral_v<T>)
            return a == b;
        else
        {
            const T difference = a < b ? b - a : a - b;
            const T absA = a < 0 ? -a : a;
            const T absB = b < 0 ? -b : b;
            const T largest = absA < absB ? absB : absA;
            return a == b || difference <= static_cast<T>(epsilon) * (largest < 1 ? T(1) : largest);
        }
    }

    constexpr float Lerp(float a, float b, float t)
    {
        return a + (b - a) * t;
    }

    constexpr float InverseLerp(float a, float b, float value)
    {
        return a != b ? (value - a) / (b - a) : 0.f;
    }

    constexpr float Remap(float value, float fromMin, float fromMax, float toMin, float toMax)
    {
        return Lerp(toMin, toMax, InverseLerp(fromMin, fromMax, value));
    }

    constexpr float SmoothStep(float edge0, float edge1, float value)
    {
        float t = InverseLerp(edge0, edge1, value);
        t = t < 0.f ? 0.f : t > 1.f ? 1.f : t;
        return t * t * (3.f - 2.f * t);
    }

    // [-180, 180]
    inline float WrapAngle(float degrees)
    {
        return std::remainder(degrees, 360.f);
    }
}
